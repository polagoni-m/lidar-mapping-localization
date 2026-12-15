#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

#include "lml/types.hpp"

namespace lml {

struct VoxelKey {
  int32_t x = 0;
  int32_t y = 0;
  int32_t z = 0;
  bool operator==(const VoxelKey& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& k) const {
    // Teschner et al. spatial hash.
    return static_cast<std::size_t>((static_cast<uint64_t>(k.x) * 73856093ULL) ^
                                    (static_cast<uint64_t>(k.y) * 19349669ULL) ^
                                    (static_cast<uint64_t>(k.z) * 83492791ULL));
  }
};

VoxelKey voxel_of(const Vec3& p, double voxel_size);

/// Keeps the first point that falls in each voxel (keeps real measured points, no averaging).
Cloud voxel_downsample(const Cloud& cloud, double voxel_size);

/// Hashed voxel grid used as the local map. Each voxel stores up to max_points points in the
/// map frame. Nearest neighbour queries search the 3x3x3 block of voxels around the query.
class VoxelMap {
 public:
  VoxelMap(double voxel_size, int max_points_per_voxel);

  void clear() { grid_.clear(); }
  bool empty() const { return grid_.empty(); }
  double voxel_size() const { return voxel_size_; }

  /// Inserts points (already in the map frame).
  void add(const Cloud& points);

  /// Drops voxels whose first point is further than radius from center.
  void remove_far(const Vec3& center, double radius);

  /// k nearest neighbours of q within max_dist, searching only the 27 neighbouring voxels.
  /// Points within one voxel size are always found; a max_dist larger than that is only partly
  /// effective (reach is between 1 and ~1.7 voxel sizes depending on where q sits in its voxel).
  /// Returns the number found; out is sorted by distance.
  int knn(const Vec3& q, int k, double max_dist, std::vector<Vec3>* out) const;

  /// Nearest neighbour distance (infinity if none within the 27 voxels).
  double nearest_distance(const Vec3& q) const;

  std::size_t num_voxels() const { return grid_.size(); }
  std::size_t num_points() const;
  Cloud points() const;

 private:
  double voxel_size_;
  int max_points_;
  std::unordered_map<VoxelKey, std::vector<Vec3>, VoxelKeyHash> grid_;
};

/// Mean, covariance and plane normal of a small neighbourhood.
struct LocalGeometry {
  Vec3 mean = Vec3::Zero();
  Mat3 cov = Mat3::Zero();
  Vec3 normal = Vec3::UnitZ();
  /// (lambda1 - lambda0) / lambda2 style planarity in [0, 1]; 1 is a perfect plane.
  double planarity = 0.0;
  bool valid = false;
};

LocalGeometry fit_local_geometry(const std::vector<Vec3>& pts);

/// GICP plane-to-plane regularisation: keep the eigenvectors of cov but replace its eigenvalues
/// by (eps, 1, 1) so every local covariance describes a thin disc.
Mat3 regularize_covariance(const Mat3& cov, double eps = 1e-3);

/// Per-point covariances of a cloud from its own k nearest neighbours.
std::vector<Mat3> estimate_covariances(const Cloud& cloud, double voxel_size, int k);

}  // namespace lml
