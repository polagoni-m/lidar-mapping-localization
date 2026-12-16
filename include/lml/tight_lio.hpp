#pragma once

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "lml/imu.hpp"
#include "lml/imu_deskew.hpp"
#include "lml/odometry.hpp"
#include "lml/types.hpp"

namespace lml {

enum class DeskewMode { kImu, kConstantVelocity, kNone };
const char* to_string(DeskewMode m);
DeskewMode deskew_mode_from_string(const std::string& s);

struct TightLioParams {
  /// Range filter, voxel sizes, keyframe rule, local map and data association settings are
  /// shared with the LiDAR-only odometry (odom.reg: knn, planarity, gate, Huber delta).
  OdometryParams odom;
  double gravity = 9.81;
  // IMU noise (continuous-time densities) and bias random walks, as in GTSAM's
  // PreintegrationCombinedParams. See results/tight_lio/noise for where the values come from.
  double acc_noise = 0.05;     ///< m/s^2/sqrt(Hz)
  double gyro_noise = 0.005;   ///< rad/s/sqrt(Hz)
  double acc_bias_rw = 1e-3;   ///< m/s^3/sqrt(Hz)
  double gyro_bias_rw = 1e-4;  ///< rad/s^2/sqrt(Hz)
  double integration_cov = 1e-8;
  double acc_bias_prior = 0.1;    ///< sigma of the bias prior at the first state
  double gyro_bias_prior = 0.01;  ///< rad/s
  double velocity_prior = 0.5;    ///< m/s, around the inertial initialisation
  double lidar_sigma = 0.05;      ///< m, per point-to-plane residual (before Huber weights)
  int max_iterations = 6;         ///< re-association rounds per scan
  int isam_steps = 2;             ///< iSAM2 updates per round
  double converge_rot = 2e-4;     ///< rad, stop re-associating below this pose change
  double converge_trans = 2e-3;   ///< m
  int init_scans = 8;             ///< LiDAR-only scans used by the inertial initialisation
  int min_correspondences = 100;  ///< fewer: the scan adds no LiDAR factor (IMU-only update)
  DeskewMode deskew = DeskewMode::kImu;
  int deskew_bins = 101;     ///< 1 ms resolution over a 0.1 s sweep
  double time_offset = 0.0;  ///< IMU time = LiDAR time + time_offset
  double relinearize_threshold = 0.01;
};

/// Per-scan output of the estimator (causal: the estimate right after the scan was processed).
struct TightLioFrame {
  double t = 0.0;     ///< LiDAR time
  SE3 pose_velo;      ///< T_velo0_velok (first LiDAR frame of the drive at the identity)
  Vec3 velocity_nav;  ///< IMU velocity, navigation frame
  Vec3 gyro_bias;
  Vec3 acc_bias;
  int iterations = 0;       ///< re-association rounds used
  int correspondences = 0;  ///< in the final LiDAR factor (0: IMU-only update)
  bool keyframe = false;
  double ms = 0.0;         ///< wall time of this scan (deskew + association + iSAM2)
  double prior_gap_s = 0;  ///< time since the previous processed scan
};

/// Tightly coupled LiDAR-inertial odometry on an iSAM2 smoother.
///
/// State per scan k: X_k = T_nav_imu (Pose3), V_k (nav velocity), B_k (accelerometer and gyro
/// bias). Factors: a CombinedImuFactor between consecutive scans (preintegrated 100 Hz IMU,
/// bias random walk included) and one PointToPlaneFactor per scan holding that scan's raw
/// point-to-plane residuals against the local map. For every new scan the estimator
///   1. preintegrates the IMU from the previous scan and predicts the state;
///   2. deskews the scan with the IMU propagated from the current state estimate;
///   3. associates points to planes at the current pose, adds (or replaces) the scan's
///      PointToPlaneFactor and runs iSAM2 on the joint IMU + LiDAR problem;
///   4. repeats 2-3 until the pose stops moving, then inserts keyframes into the map.
/// The first `init_scans` scans are also run through the LiDAR-only odometry to estimate the
/// gravity direction and the initial velocity (inertial_init); the estimator then starts from
/// scan 0 with that state.
class TightLio {
 public:
  TightLio(const TightLioParams& params, std::vector<ImuSample> imu, const SE3& T_velo_imu);
  ~TightLio();
  TightLio(const TightLio&) = delete;
  TightLio& operator=(const TightLio&) = delete;

  /// Adds one scan (LiDAR frame, raw points) taken at LiDAR time t. Returns the frames finished
  /// by this call: nothing during the initialisation window, then all buffered scans at once.
  std::vector<TightLioFrame> process(const Cloud& scan, double t);
  /// Processes the scans still buffered (a drive shorter than the initialisation window).
  std::vector<TightLioFrame> finish();

  /// Smoothed estimate of every processed scan (T_velo0_velok), from the final iSAM2 solution.
  std::vector<SE3> smoothed_poses() const;
  /// Smoothed biases (gyro, acc) of every processed scan.
  std::vector<std::pair<Vec3, Vec3>> smoothed_biases() const;
  const InertialInit& inertial_initialisation() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lml
