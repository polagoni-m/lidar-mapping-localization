#include "lml/loop_closure.hpp"

#include <algorithm>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "lml/voxel_map.hpp"

namespace lml {

LoopDetector::LoopDetector(const LoopParams& params) : params_(params) {}

void LoopDetector::add(Keyframe kf) {
  kf.sc = make_scan_context(kf.cloud, params_.sc);
  kf.key = ring_key(kf.sc);
  keyframes_.push_back(std::move(kf));
}

std::optional<LoopCandidate> LoopDetector::verify(int query, int match,
                                                  const SE3& init_match_query,
                                                  const std::vector<SE3>& poses) const {
  const auto& kq = keyframes_.at(static_cast<std::size_t>(query));
  const int n = static_cast<int>(keyframes_.size());
  VoxelMap submap(1.0, 20);
  const SE3 T_match_inv = poses.at(static_cast<std::size_t>(match)).inverse();
  for (int k = std::max(0, match - params_.submap_half_window);
       k <= std::min(n - 1, match + params_.submap_half_window); ++k) {
    if (k == query) {
      continue;
    }
    const auto ks = static_cast<std::size_t>(k);
    submap.add(transform_cloud(T_match_inv * poses[ks], keyframes_[ks].cloud));
  }
  const Cloud source = voxel_downsample(kq.cloud, 1.0);
  std::vector<Mat3> covs;
  if (params_.reg.method == RegistrationMethod::kGicp) {
    covs = estimate_covariances(source, 2.0, 10);
  }
  // Coarse-to-fine correspondence gates: Scan Context only gives yaw, so the first pass must
  // tolerate translation errors of a few metres.
  RegistrationParams coarse = params_.reg;
  coarse.max_correspondence_distance = 4.0;
  coarse.huber_delta = 1.0;
  coarse.max_iterations = 20;
  const RegistrationResult r0 = register_scan_to_map(source, covs.empty() ? nullptr : &covs,
                                                     submap, init_match_query, coarse);
  const RegistrationResult r1 = register_scan_to_map(source, covs.empty() ? nullptr : &covs,
                                                     submap, r0.T, params_.reg);
  if (r1.fitness < params_.min_fitness || r1.rmse > params_.max_rmse) {
    return std::nullopt;
  }
  LoopCandidate c;
  c.query = query;
  c.match = match;
  c.T_match_query = r1.T;
  c.fitness = r1.fitness;
  c.rmse = r1.rmse;
  return c;
}

std::optional<LoopCandidate> LoopDetector::detect_latest(const std::vector<SE3>& poses) const {
  if (keyframes_.size() < 2) {
    return std::nullopt;
  }
  const int q = static_cast<int>(keyframes_.size()) - 1;
  const Keyframe& kq = keyframes_.back();

  // 1) Scan Context: ring-key k-NN among keyframes old enough, then the full distance.
  std::vector<std::pair<double, int>> by_key;
  for (int k = 0; k < q; ++k) {
    const auto& kk = keyframes_[static_cast<std::size_t>(k)];
    if (kq.stamp - kk.stamp < params_.min_time_gap) {
      continue;
    }
    by_key.emplace_back((kk.key - kq.key).norm(), k);
  }
  std::sort(by_key.begin(), by_key.end());
  if (static_cast<int>(by_key.size()) > params_.num_candidates) {
    by_key.resize(static_cast<std::size_t>(params_.num_candidates));
  }
  double best_d = 1e9;
  int best_k = -1;
  int best_shift = 0;
  for (const auto& kv : by_key) {
    const auto [d, shift] =
        scan_context_distance(kq.sc, keyframes_[static_cast<std::size_t>(kv.second)].sc);
    if (d < best_d) {
      best_d = d;
      best_k = kv.second;
      best_shift = shift;
    }
  }
  if (best_k >= 0 && best_d < params_.sc_threshold) {
    const SE3 init(SO3::rotZ(shift_to_yaw(best_shift, params_.sc.sectors)), Vec3::Zero());
    if (auto c = verify(q, best_k, init, poses)) {
      c->sc_distance = best_d;
      c->source = "scan_context";
      return c;
    }
  }

  // 2) Radius search around the current estimate (catches revisits Scan Context misses).
  if (params_.radius_search > 0.0) {
    const Vec3 pq = poses[static_cast<std::size_t>(q)].translation();
    int nearest = -1;
    double nearest_d = params_.radius_search;
    for (int k = 0; k < q; ++k) {
      if (kq.stamp - keyframes_[static_cast<std::size_t>(k)].stamp < params_.min_time_gap) {
        continue;
      }
      const double d = (poses[static_cast<std::size_t>(k)].translation() - pq).norm();
      if (d < nearest_d) {
        nearest_d = d;
        nearest = k;
      }
    }
    if (nearest >= 0) {
      const SE3 init = poses[static_cast<std::size_t>(nearest)].inverse() *
                       poses[static_cast<std::size_t>(q)];
      if (auto c = verify(q, nearest, init, poses)) {
        c->sc_distance = scan_context_distance(
                             kq.sc, keyframes_[static_cast<std::size_t>(nearest)].sc)
                             .first;
        c->source = "radius";
        return c;
      }
    }
  }
  return std::nullopt;
}

}  // namespace lml
