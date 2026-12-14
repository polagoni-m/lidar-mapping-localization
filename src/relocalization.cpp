#include "lml/relocalization.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <utility>
#include <vector>

#include "lml/voxel_map.hpp"

namespace lml {

Relocalizer::Relocalizer(std::vector<MapKeyframe> map, const RelocParams& params)
    : map_(std::move(map)), params_(params) {
  sc_.reserve(map_.size());
  keys_.reserve(map_.size());
  for (const auto& kf : map_) {
    sc_.push_back(make_scan_context(kf.cloud, params_.sc));
    keys_.push_back(ring_key(sc_.back()));
  }
}

RelocResult Relocalizer::localize(const Cloud& scan) const {
  const auto t0 = std::chrono::steady_clock::now();
  RelocResult best;
  Cloud filtered;
  filtered.reserve(scan.size());
  for (const Vec3& p : scan) {
    const double r = p.norm();
    if (r >= params_.min_range && r <= params_.max_range) {
      filtered.push_back(p);
    }
  }
  const Cloud frame = voxel_downsample(filtered, params_.query_voxel);
  const ScanContext sc = make_scan_context(frame, params_.sc);
  const Eigen::VectorXd key = ring_key(sc);

  // Candidate retrieval: ring key k-NN, then the shift-searched Scan Context distance.
  std::vector<std::pair<double, int>> by_key;
  for (std::size_t k = 0; k < map_.size(); ++k) {
    by_key.emplace_back((keys_[k] - key).norm(), static_cast<int>(k));
  }
  const auto n_key = std::min<std::size_t>(by_key.size(),
                                           static_cast<std::size_t>(params_.ring_key_candidates));
  std::partial_sort(by_key.begin(), by_key.begin() + static_cast<std::ptrdiff_t>(n_key),
                    by_key.end());
  struct Cand {
    double d;
    int k;
    int shift;
  };
  std::vector<Cand> cands;
  for (std::size_t i = 0; i < n_key; ++i) {
    const auto [d, shift] = scan_context_distance(sc, sc_[static_cast<std::size_t>(by_key[i].second)]);
    cands.push_back({d, by_key[i].second, shift});
  }
  std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.d < b.d; });
  if (static_cast<int>(cands.size()) > params_.verify_top) {
    cands.resize(static_cast<std::size_t>(params_.verify_top));
  }

  const Cloud source = voxel_downsample(frame, 1.0);
  std::vector<Mat3> covs;
  if (params_.reg.method == RegistrationMethod::kGicp) {
    covs = estimate_covariances(source, 2.0, 10);
  }
  const int n = static_cast<int>(map_.size());
  for (const Cand& c : cands) {
    VoxelMap submap(1.0, 20);
    for (int k = std::max(0, c.k - params_.submap_half_window);
         k <= std::min(n - 1, c.k + params_.submap_half_window); ++k) {
      const auto& kf = map_[static_cast<std::size_t>(k)];
      submap.add(transform_cloud(kf.pose, kf.cloud));
    }
    const SE3 init = map_[static_cast<std::size_t>(c.k)].pose *
                     SE3(SO3::rotZ(shift_to_yaw(c.shift, params_.sc.sectors)), Vec3::Zero());
    const RegistrationResult r1 =
        register_coarse_to_fine(source, covs.empty() ? nullptr : &covs, submap, init, params_.reg);
    best.verified++;
    const bool ok = r1.fitness >= params_.min_fitness && r1.rmse <= params_.max_rmse;
    if (ok && (!best.accepted || r1.fitness > best.fitness)) {
      best.accepted = true;
      best.T_map_query = r1.T;
      best.match = c.k;
      best.sc_distance = c.d;
      best.fitness = r1.fitness;
      best.rmse = r1.rmse;
    } else if (!best.accepted && r1.fitness > best.fitness) {
      best.match = c.k;  // keep the best rejected hypothesis for diagnostics
      best.sc_distance = c.d;
      best.fitness = r1.fitness;
      best.rmse = r1.rmse;
      best.T_map_query = r1.T;
    }
  }
  best.ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return best;
}

}  // namespace lml
