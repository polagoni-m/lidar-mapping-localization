#pragma once

#include <vector>

#include "lml/imu.hpp"
#include "lml/types.hpp"

namespace lml {

/// One pair of simultaneous relative motions for hand-eye calibration A X = X B:
/// A in the LiDAR frame (from LiDAR odometry), B in the IMU frame, and X = T_velo_imu.
struct MotionPair {
  SE3 A;
  SE3 B;
};

struct HandEyeResult {
  SO3 R;                  ///< rotation of X = T_velo_imu
  Vec3 t = Vec3::Zero();  ///< translation of X (minimum-norm along unobservable directions)
  Vec3 rot_singular_values = Vec3::Zero();    ///< of sum alpha beta^T: small = weak axis
  Vec3 trans_singular_values = Vec3::Zero();  ///< of the stacked (R_A - I): ~0 = unobservable
  Vec3 trans_weak_direction = Vec3::Zero();   ///< right singular vector of the smallest one
  int pairs = 0;
  double rot_residual_rms_deg = 0.0;
};

/// Rotation: log(R_A) = R_X log(R_B) for every pair, solved in closed form (Kabsch / Park and
/// Martin). Translation: (R_A - I) t_X = R_X t_B - t_A stacked and solved by SVD; directions
/// with singular value below `min_sv` (relative to the largest) are left at zero.
HandEyeResult solve_hand_eye(const std::vector<MotionPair>& pairs, double min_sv = 0.05);

/// Rotation-only hand-eye from rotation pairs (no translation needed).
HandEyeResult solve_hand_eye_rotation(const std::vector<SO3>& A, const std::vector<SO3>& B);

/// Time offset between LiDAR and IMU clocks: the tau that best explains the LiDAR rotation
/// angle of each interval [t_{k-1}, t_k] by the gyro rotation over [t_{k-1}+tau, t_k+tau].
/// The rotation angle is frame independent, so no extrinsic is needed.
struct TimeOffsetResult {
  double tau = 0.0;   ///< seconds; IMU time = LiDAR time + tau
  double cost = 0.0;  ///< mean squared angle error (deg^2) at tau
  double cost_at_zero = 0.0;
  int intervals = 0;
};

TimeOffsetResult estimate_time_offset(const std::vector<double>& lidar_t,
                                      const std::vector<SO3>& lidar_R,
                                      const std::vector<ImuSample>& imu, double search_s = 0.3,
                                      double step_s = 0.002);

}  // namespace lml
