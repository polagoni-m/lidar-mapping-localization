#pragma once

#include <vector>

#include "lml/imu.hpp"
#include "lml/pose_graph.hpp"
#include "lml/types.hpp"

namespace lml {

struct LioParams {
  double gravity = 9.81;
  double acc_noise = 0.05;    ///< m/s^2/sqrt(Hz)
  double gyro_noise = 0.005;  ///< rad/s/sqrt(Hz)
  double acc_bias_rw = 1e-3;
  double gyro_bias_rw = 1e-4;
  double integration_cov = 1e-6;
  PoseSigmas lidar{0.005, 0.05};  ///< LiDAR odometry between-factor sigmas (rad, m)
  double time_offset = 0.0;       ///< IMU time = LiDAR time + time_offset
  bool use_imu = true;            ///< false: LiDAR factors only (sanity baseline)
};

struct LioResult {
  std::vector<SE3> lidar_poses;  ///< T_velo0_veloi, same convention as the odometry input
  int imu_factors = 0;
  double initial_error = 0.0;
  double final_error = 0.0;
  Vec3 gyro_bias = Vec3::Zero();  ///< estimated at the last node
  Vec3 acc_bias = Vec3::Zero();
  double ms = 0.0;
};

/// Batch LiDAR-inertial smoothing: one node (pose, velocity, bias) per LiDAR scan, GTSAM
/// CombinedImuFactors from preintegrated IMU samples between scans, and BetweenFactors from the
/// LiDAR odometry. The navigation frame is z-up with the first IMU attitude R_nav_imu0
/// (roll/pitch only); gravity is (0, 0, -g).
LioResult lidar_inertial_smoothing(const std::vector<SE3>& odom_velo,
                                   const std::vector<double>& lidar_t,
                                   const std::vector<ImuSample>& imu, const SE3& T_velo_imu,
                                   const SO3& R_nav_imu0, const LioParams& params);

/// IMU-only dead reckoning from the first scan (my preintegrator, zero bias), starting with the
/// LiDAR-derived initial velocity. Returns T_velo0_veloi at every LiDAR time.
std::vector<SE3> imu_dead_reckoning(const std::vector<SE3>& odom_velo,
                                    const std::vector<double>& lidar_t,
                                    const std::vector<ImuSample>& imu, const SE3& T_velo_imu,
                                    const SO3& R_nav_imu0, double gravity, double time_offset);

}  // namespace lml
