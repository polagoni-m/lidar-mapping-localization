#pragma once

#include <vector>

#include "lml/registration.hpp"
#include "lml/types.hpp"
#include "lml/voxel_map.hpp"

namespace lml {

struct OdometryParams {
  double min_range = 3.0;  ///< removes the ego vehicle
  double max_range = 80.0;
  double frame_voxel = 0.5;   ///< scan downsampling for map insertion and keyframes
  double source_voxel = 1.0;  ///< scan downsampling for registration
  double map_voxel = 1.0;
  int max_points_per_voxel = 20;
  double local_map_radius = 100.0;  ///< voxels further than this from the pose are dropped
  double keyframe_distance = 2.0;   ///< metres
  double keyframe_angle_deg = 10.0;
  int covariance_knn = 10;  ///< GICP source covariance neighbours
  /// Ablation: register against the last keyframe only (scan-to-scan) instead of the local map.
  bool scan_to_scan = false;
  /// Motion compensation: each point is moved with the constant-velocity motion according to its
  /// azimuth-derived time within the sweep.
  bool deskew = true;
  double scan_period = 0.1;  ///< seconds per sweep (HDL-64E at 10 Hz)
  double deskew_sign = 1.0;  ///< sweep direction convention (+1 for KITTI)
  /// Time-aware constant velocity (off by default, which keeps the published numbers): the last
  /// relative motion is rescaled by (current gap / gap it was measured over) for the prediction,
  /// and the deskew uses the gap the motion was measured over. Matters only when scan gaps vary
  /// (subsampling changes, dropouts); with a fixed scan rate both settings nearly coincide.
  bool time_scaled_velocity = false;
  /// Use coarse-to-fine registration for the second scan, where no motion estimate exists yet
  /// and the identity prediction can be metres off (low scan rates). Off by default.
  bool coarse_to_fine_start = false;
  RegistrationParams reg;
};

/// Relative time in [0, 1] of a point within a sweep, from its azimuth.
double sweep_time(const Vec3& p);

/// Moves every point to the sweep middle using the motion `xi_per_sweep` (se(3) of one sweep).
Cloud deskew_cloud(const Cloud& cloud, const Vec6& xi_per_sweep, double sign = 1.0);

struct OdometryFrame {
  SE3 pose;  ///< map <- scan
  bool is_keyframe = false;
  int iterations = 0;
  double fitness = 0.0;
  double rmse = 0.0;
  double register_ms = 0.0;
  double total_ms = 0.0;
  Cloud keyframe_cloud;  ///< downsampled scan in the sensor frame (keyframes only)
};

/// LOAM-style scan-to-map LiDAR odometry: a constant-velocity prediction, Gauss-Newton
/// registration of the downsampled scan against a voxel local map, and map updates at keyframes.
class LidarOdometry {
 public:
  explicit LidarOdometry(const OdometryParams& params);

  /// Processes one scan (points in the sensor frame) taken at `stamp` seconds.
  OdometryFrame process(const Cloud& scan, double stamp);

  const SE3& pose() const { return pose_; }
  const VoxelMap& local_map() const { return map_; }
  const OdometryParams& params() const { return params_; }

 private:
  OdometryParams params_;
  VoxelMap map_;
  SE3 pose_;
  SE3 velocity_;  ///< last relative motion prev <- current
  SE3 last_keyframe_pose_;
  double last_stamp_ = 0.0;
  double velocity_dt_ = 0.0;  ///< time span of velocity_ (time_scaled_velocity only)
  bool initialized_ = false;
};

}  // namespace lml
