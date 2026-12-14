#pragma once

#include <vector>

#include "lml/registration.hpp"
#include "lml/types.hpp"
#include "lml/voxel_map.hpp"

namespace lml {

struct OdometryParams {
  double min_range = 3.0;          ///< removes the ego vehicle
  double max_range = 80.0;
  double frame_voxel = 0.5;        ///< scan downsampling for map insertion and keyframes
  double source_voxel = 1.0;       ///< scan downsampling for registration
  double map_voxel = 1.0;
  int max_points_per_voxel = 20;
  double local_map_radius = 100.0; ///< voxels further than this from the pose are dropped
  double keyframe_distance = 2.0;  ///< metres
  double keyframe_angle_deg = 10.0;
  int covariance_knn = 10;         ///< GICP source covariance neighbours
  RegistrationParams reg;
};

struct OdometryFrame {
  SE3 pose;              ///< map <- scan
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

  /// Processes one scan (points in the sensor frame, already range filtered or not).
  OdometryFrame process(const Cloud& scan);

  const SE3& pose() const { return pose_; }
  const VoxelMap& local_map() const { return map_; }
  const OdometryParams& params() const { return params_; }

 private:
  OdometryParams params_;
  VoxelMap map_;
  SE3 pose_;
  SE3 velocity_;  ///< last relative motion prev <- current
  SE3 last_keyframe_pose_;
  bool initialized_ = false;
};

}  // namespace lml
