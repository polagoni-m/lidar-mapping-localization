#include "lml/voxel_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include <Eigen/Eigenvalues>

namespace lml {

VoxelKey voxel_of(const Vec3& p, double voxel_size) {
  return VoxelKey{static_cast<int32_t>(std::floor(p.x() / voxel_size)),
                  static_cast<int32_t>(std::floor(p.y() / voxel_size)),
                  static_cast<int32_t>(std::floor(p.z() / voxel_size))};
}

Cloud voxel_downsample(const Cloud& cloud, double voxel_size) {
  std::unordered_map<VoxelKey, std::size_t, VoxelKeyHash> seen;
  seen.reserve(cloud.size());
  Cloud out;
  out.reserve(cloud.size());
  for (const Vec3& p : cloud) {
    if (seen.emplace(voxel_of(p, voxel_size), out.size()).second) {
      out.push_back(p);
    }
  }
  return out;
}

VoxelMap::VoxelMap(double voxel_size, int max_points_per_voxel)
    : voxel_size_(voxel_size), max_points_(max_points_per_voxel) {}

void VoxelMap::add(const Cloud& points) {
  for (const Vec3& p : points) {
    auto& cell = grid_[voxel_of(p, voxel_size_)];
    if (static_cast<int>(cell.size()) < max_points_) {
      cell.push_back(p);
    }
  }
}

void VoxelMap::remove_far(const Vec3& center, double radius) {
  const double r2 = radius * radius;
  for (auto it = grid_.begin(); it != grid_.end();) {
    if (it->second.empty() || (it->second.front() - center).squaredNorm() > r2) {
      it = grid_.erase(it);
    } else {
      ++it;
    }
  }
}

int VoxelMap::knn(const Vec3& q, int k, double max_dist, std::vector<Vec3>* out) const {
  out->clear();
  const VoxelKey c = voxel_of(q, voxel_size_);
  const double r2 = max_dist * max_dist;
  std::vector<std::pair<double, const Vec3*>> cand;
  cand.reserve(64);
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        const auto it = grid_.find(VoxelKey{c.x + dx, c.y + dy, c.z + dz});
        if (it == grid_.end()) {
          continue;
        }
        for (const Vec3& p : it->second) {
          const double d2 = (p - q).squaredNorm();
          if (d2 <= r2) {
            cand.emplace_back(d2, &p);
          }
        }
      }
    }
  }
  const std::size_t n = std::min<std::size_t>(cand.size(), static_cast<std::size_t>(k));
  std::partial_sort(cand.begin(), cand.begin() + static_cast<std::ptrdiff_t>(n), cand.end(),
                    [](const auto& a, const auto& b) { return a.first < b.first; });
  out->reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    out->push_back(*cand[i].second);
  }
  return static_cast<int>(n);
}

double VoxelMap::nearest_distance(const Vec3& q) const {
  std::vector<Vec3> nn;
  if (knn(q, 1, std::numeric_limits<double>::max(), &nn) == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return (nn.front() - q).norm();
}

std::size_t VoxelMap::num_points() const {
  std::size_t n = 0;
  for (const auto& kv : grid_) {
    n += kv.second.size();
  }
  return n;
}

Cloud VoxelMap::points() const {
  Cloud out;
  out.reserve(num_points());
  for (const auto& kv : grid_) {
    out.insert(out.end(), kv.second.begin(), kv.second.end());
  }
  return out;
}

LocalGeometry fit_local_geometry(const std::vector<Vec3>& pts) {
  LocalGeometry g;
  if (pts.size() < 3) {
    return g;
  }
  for (const Vec3& p : pts) {
    g.mean += p;
  }
  g.mean /= static_cast<double>(pts.size());
  for (const Vec3& p : pts) {
    const Vec3 d = p - g.mean;
    g.cov += d * d.transpose();
  }
  g.cov /= static_cast<double>(pts.size());
  Eigen::SelfAdjointEigenSolver<Mat3> es(g.cov);
  const Vec3 ev = es.eigenvalues();  // ascending
  if (ev(2) <= 1e-12) {
    return g;
  }
  g.normal = es.eigenvectors().col(0);
  g.planarity = (ev(1) - ev(0)) / ev(2);
  g.valid = true;
  return g;
}

Mat3 regularize_covariance(const Mat3& cov, double eps) {
  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
  const Mat3 U = es.eigenvectors();
  const Vec3 d(eps, 1.0, 1.0);
  return U * d.asDiagonal() * U.transpose();
}

std::vector<Mat3> estimate_covariances(const Cloud& cloud, double voxel_size, int k) {
  VoxelMap index(voxel_size, 1000000);
  index.add(cloud);
  std::vector<Mat3> covs(cloud.size());
#pragma omp parallel
  {
    std::vector<Vec3> nn;
#pragma omp for schedule(static)
    for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(cloud.size()); ++i) {
      index.knn(cloud[static_cast<std::size_t>(i)], k, voxel_size, &nn);
      const LocalGeometry g = fit_local_geometry(nn);
      covs[static_cast<std::size_t>(i)] =
          g.valid ? regularize_covariance(g.cov) : Mat3::Identity().eval();
    }
  }
  return covs;
}

}  // namespace lml
