#pragma once

#include <vector>

#include "lml/imu.hpp"
#include "lml/types.hpp"

namespace lml {

/// Navigation state of the IMU body: attitude R = R_nav_imu, position and velocity of the IMU
/// origin in the navigation frame (z up, gravity (0, 0, -g)).
struct ImuState {
  SO3 R;
  Vec3 p = Vec3::Zero();
  Vec3 v = Vec3::Zero();
};

/// Strapdown propagation of `s` (the state at IMU time t0) to IMU time t1 through the
/// piecewise-constant IMU signal, with bias-corrected measurements. Each piece of length dt does
///   a = R (f - b_a) + g,  p <- p + v dt + a dt^2 / 2,  v <- v + a dt,  R <- R Exp((w - b_g) dt).
/// For t1 < t0 the exact inverse of every step is applied in reverse order, so propagating
/// forward and then back returns the starting state up to rounding.
ImuState propagate_imu(const ImuState& s, const std::vector<ImuSample>& imu, double t0, double t1,
                       const Vec3& gyro_bias, const Vec3& acc_bias, const Vec3& gravity);

/// IMU motion over one LiDAR sweep: the pose of the IMU at `bins` evenly spaced times
/// t_ref + o, o in [-half_window, +half_window], relative to the IMU at t_ref
/// (T_ref^-1 T(t), in the IMU body frame at t_ref).
struct SweepMotion {
  double half_window = 0.05;  ///< seconds
  std::vector<SE3> T_ref_t;   ///< bin b is at offset -half + 2 half b / (bins - 1)

  /// Relative pose at offset o (seconds from t_ref): nearest bin, clamped to the window.
  const SE3& at(double o) const;
};

/// Propagates `s_ref` (the state at IMU time t_ref) forwards and backwards with propagate_imu.
/// The relative poses depend on the attitude (through gravity), the velocity and the biases of
/// the state, so a better state estimate gives a better deskew; this is what distinguishes it
/// from a constant-velocity model.
SweepMotion imu_sweep_motion(const ImuState& s_ref, const std::vector<ImuSample>& imu, double t_ref,
                             double half_window, int bins, const Vec3& gyro_bias,
                             const Vec3& acc_bias, const Vec3& gravity);

/// Moves every point of a LiDAR scan (LiDAR frame) to the sweep reference time. A point's time
/// offset is sign * (sweep_time(p) - 0.5) * period (KITTI: the reference is the forward-facing
/// direction, which is when the scan timestamp is taken), and
///   p' = T_velo_imu * T_ref_t(offset) * T_velo_imu^-1 * p.
Cloud deskew_cloud_imu(const Cloud& cloud, const SweepMotion& motion, const SE3& T_velo_imu,
                       double period, double sign = 1.0);

/// Result of the LiDAR-inertial initialisation.
struct InertialInit {
  bool ok = false;
  Vec3 gravity_imu0 = Vec3::Zero();   ///< gravity in the first IMU frame, |g| fixed
  double gravity_norm_free = 0.0;     ///< |g| of the unconstrained solution (sanity check)
  std::vector<Vec3> velocities_imu0;  ///< IMU velocity at every input pose, first IMU frame
  SO3 R_nav_imu0;                     ///< rotates gravity_imu0 onto (0, 0, -|g|)
  double residual_rms = 0.0;          ///< RMS equation residual of the constrained solution
  double tilt_from_free_deg = 0.0;    ///< angle between the free and the constrained g
};

/// Gravity and velocity initialisation from LiDAR poses (in the spirit of VINS-Mono's
/// visual-inertial alignment, but the LiDAR gives metric scale so there is no scale unknown).
/// With T_k = T_imu0_imuk (LiDAR odometry mapped through the extrinsic) and zero-bias
/// preintegration (dR, dv, dp) over [t_k, t_k+1] (IMU times), every interval gives
///   v_k dt + g dt^2 / 2 = p_k+1 - p_k - R_k dp,      v_k+1 - v_k - g dt = R_k dv
/// in the unknowns v_0..v_n and g (first IMU frame). They are solved by least squares, g is
/// rescaled to |g| = gravity_norm and the velocities are solved again with g fixed.
InertialInit inertial_init(const std::vector<SE3>& T_imu0_imuk, const std::vector<double>& t_imu,
                           const std::vector<ImuSample>& imu, double gravity_norm = 9.81);

}  // namespace lml
