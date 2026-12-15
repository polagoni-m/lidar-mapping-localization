#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "lml/types.hpp"

namespace lml {

using Mat9 = Eigen::Matrix<double, 9, 9>;

/// One IMU sample: specific force (m/s^2, includes the reaction to gravity, so a level IMU at
/// rest reads +9.81 on z) and angular rate (rad/s), both in the IMU body frame.
struct ImuSample {
  double t = 0.0;  ///< seconds (absolute, same clock as the LiDAR timestamps)
  Vec3 acc = Vec3::Zero();
  Vec3 gyro = Vec3::Zero();
};

/// Reads KITTI OXTS packets as IMU samples: ax, ay, az (fields 12-14) and wx, wy, wz (18-20),
/// both in the OXTS body frame (x forward, y left, z up).
/// `concat_file` has "<index> <30 values>" rows (scripts/fetch_kitti_raw.py --concat);
/// `timestamps` is the matching oxts/timestamps.txt. Rows with unparsable times are skipped.
std::vector<ImuSample> read_oxts_imu_concat(const std::string& concat_file,
                                            const std::string& timestamps);
/// Same for a KITTI oxts/ folder (data/*.txt + timestamps.txt), e.g. the 10 Hz *_sync OXTS.
std::vector<ImuSample> read_oxts_imu_dir(const std::string& oxts_dir);

/// Right Jacobian of SO(3): Exp(phi + d) ~ Exp(phi) Exp(Jr(phi) d).
Mat3 so3_right_jacobian(const Vec3& phi);

/// On-manifold IMU preintegration (Forster, Carlone, Dellaert, Scaramuzza, T-RO 2017).
/// Integrates dR, dv, dp between two keyframes at a fixed bias estimate, propagates the 9x9
/// covariance of (dphi, dv, dp) and the Jacobians of the deltas w.r.t. the gyro / accel biases
/// so that a bias update can be applied to first order without re-integration.
class ImuPreintegrator {
 public:
  ImuPreintegrator(const Vec3& gyro_bias, const Vec3& acc_bias, double gyro_noise_density,
                   double acc_noise_density);

  /// Adds one measurement held constant over dt seconds.
  void integrate(const Vec3& acc, const Vec3& gyro, double dt);

  const SO3& delta_R() const { return dR_; }
  const Vec3& delta_v() const { return dv_; }
  const Vec3& delta_p() const { return dp_; }
  double delta_t() const { return dt_; }
  const Mat9& covariance() const { return cov_; }
  const Mat3& dR_dbg() const { return dR_dbg_; }
  const Mat3& dv_dbg() const { return dv_dbg_; }
  const Mat3& dv_dba() const { return dv_dba_; }
  const Mat3& dp_dbg() const { return dp_dbg_; }
  const Mat3& dp_dba() const { return dp_dba_; }

  /// Deltas for a new bias (b + d), to first order.
  SO3 corrected_delta_R(const Vec3& new_gyro_bias) const;
  Vec3 corrected_delta_v(const Vec3& new_gyro_bias, const Vec3& new_acc_bias) const;
  Vec3 corrected_delta_p(const Vec3& new_gyro_bias, const Vec3& new_acc_bias) const;

  /// Predicts the state at the end of the interval from the state at its start.
  /// gravity is the navigation-frame gravity vector, e.g. (0, 0, -9.81) for z-up.
  void predict(const SO3& R_i, const Vec3& v_i, const Vec3& p_i, const Vec3& gravity, SO3* R_j,
               Vec3* v_j, Vec3* p_j) const;

 private:
  Vec3 bg_;
  Vec3 ba_;
  double gyro_var_;
  double acc_var_;
  SO3 dR_;
  Vec3 dv_ = Vec3::Zero();
  Vec3 dp_ = Vec3::Zero();
  double dt_ = 0.0;
  Mat9 cov_ = Mat9::Zero();
  Mat3 dR_dbg_ = Mat3::Zero();
  Mat3 dv_dbg_ = Mat3::Zero();
  Mat3 dv_dba_ = Mat3::Zero();
  Mat3 dp_dbg_ = Mat3::Zero();
  Mat3 dp_dba_ = Mat3::Zero();
};

/// Calls f(acc, gyro, dt) for the piecewise-constant IMU signal over [t0, t1]: each sample
/// holds until the next one, and the first / last pieces are clipped to the interval.
template <typename F>
void for_each_imu_piece(const std::vector<ImuSample>& imu, double t0, double t1, F&& f);

/// Rotation of the IMU frame over [t0, t1] from the gyro alone (bias-free preintegration).
SO3 integrate_gyro(const std::vector<ImuSample>& imu, double t0, double t1);

/// Preintegration over [t0, t1] with the given biases and noise densities.
ImuPreintegrator preintegrate(const std::vector<ImuSample>& imu, double t0, double t1,
                              const Vec3& gyro_bias = Vec3::Zero(),
                              const Vec3& acc_bias = Vec3::Zero(), double gyro_noise = 0.005,
                              double acc_noise = 0.05);

// ---- template implementation ----
template <typename F>
void for_each_imu_piece(const std::vector<ImuSample>& imu, double t0, double t1, F&& f) {
  if (imu.empty() || t1 <= t0) {
    return;
  }
  // Index of the last sample at or before t0 (or the first sample if t0 precedes all).
  std::size_t lo = 0;
  std::size_t hi = imu.size();
  while (hi - lo > 1) {
    const std::size_t mid = (lo + hi) / 2;
    if (imu[mid].t <= t0) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  double t = t0;
  for (std::size_t k = lo; k < imu.size() && t < t1; ++k) {
    const double next = (k + 1 < imu.size()) ? imu[k + 1].t : t1;
    const double end = next < t1 ? next : t1;
    if (end > t) {
      f(imu[k].acc, imu[k].gyro, end - t);
      t = end;
    }
  }
}

}  // namespace lml
