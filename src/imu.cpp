#include "lml/imu.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "lml/kitti_io.hpp"

namespace lml {

namespace {

ImuSample sample_from_values(const std::vector<double>& v, double t) {
  if (v.size() < 20) {
    throw std::runtime_error("OXTS packet with fewer than 20 values");
  }
  ImuSample s;
  s.t = t;
  s.acc = Vec3(v[11], v[12], v[13]);
  s.gyro = Vec3(v[17], v[18], v[19]);
  return s;
}

std::vector<double> parse_values(const std::string& line) {
  std::istringstream ss(line);
  std::vector<double> v;
  double x = 0.0;
  while (ss >> x) {
    v.push_back(x);
  }
  return v;
}

}  // namespace

std::vector<ImuSample> read_oxts_imu_concat(const std::string& concat_file,
                                            const std::string& timestamps) {
  const std::vector<double> ts = read_timestamps_abs(timestamps);
  std::ifstream in(concat_file);
  if (!in) {
    throw std::runtime_error("cannot open " + concat_file);
  }
  std::vector<ImuSample> out;
  std::string line;
  while (std::getline(in, line)) {
    std::vector<double> v = parse_values(line);
    if (v.size() < 21) {
      continue;
    }
    const auto idx = static_cast<std::size_t>(v.front());
    v.erase(v.begin());
    if (idx < ts.size() && std::isfinite(ts[idx])) {
      out.push_back(sample_from_values(v, ts[idx]));
    }
  }
  std::sort(out.begin(), out.end(),
            [](const ImuSample& a, const ImuSample& b) { return a.t < b.t; });
  return out;
}

std::vector<ImuSample> read_oxts_imu_dir(const std::string& oxts_dir) {
  const std::vector<double> ts = read_timestamps_abs(oxts_dir + "/timestamps.txt");
  std::vector<ImuSample> out;
  for (std::size_t i = 0; i < ts.size(); ++i) {
    std::ifstream in(oxts_dir + "/data/" + frame_stem(static_cast<int>(i)) + ".txt");
    std::string line;
    if (!in || !std::getline(in, line) || !std::isfinite(ts[i])) {
      continue;
    }
    out.push_back(sample_from_values(parse_values(line), ts[i]));
  }
  return out;
}

Mat3 so3_right_jacobian(const Vec3& phi) {
  const double th = phi.norm();
  const Mat3 W = SO3::hat(phi);
  if (th < 1e-8) {
    return Mat3::Identity() - 0.5 * W;
  }
  return Mat3::Identity() - (1.0 - std::cos(th)) / (th * th) * W +
         (th - std::sin(th)) / (th * th * th) * W * W;
}

ImuPreintegrator::ImuPreintegrator(const Vec3& gyro_bias, const Vec3& acc_bias,
                                   double gyro_noise_density, double acc_noise_density)
    : bg_(gyro_bias),
      ba_(acc_bias),
      gyro_var_(gyro_noise_density * gyro_noise_density),
      acc_var_(acc_noise_density * acc_noise_density) {}

void ImuPreintegrator::integrate(const Vec3& acc, const Vec3& gyro, double dt) {
  if (dt <= 0.0) {
    return;
  }
  const Vec3 a = acc - ba_;
  const Vec3 w = gyro - bg_;
  const Mat3 R = dR_.matrix();
  const Mat3 a_hat = SO3::hat(a);
  const SO3 inc = SO3::exp(w * dt);
  const Mat3 Jr = so3_right_jacobian(w * dt);

  // Covariance of (dphi, dv, dp): Sigma <- A Sigma A^T + B Qg B^T + C Qa C^T.
  Mat9 A = Mat9::Identity();
  A.block<3, 3>(0, 0) = inc.matrix().transpose();
  A.block<3, 3>(3, 0) = -R * a_hat * dt;
  A.block<3, 3>(6, 0) = -0.5 * R * a_hat * dt * dt;
  A.block<3, 3>(6, 3) = Mat3::Identity() * dt;
  Eigen::Matrix<double, 9, 3> B = Eigen::Matrix<double, 9, 3>::Zero();
  B.block<3, 3>(0, 0) = Jr * dt;
  Eigen::Matrix<double, 9, 3> C = Eigen::Matrix<double, 9, 3>::Zero();
  C.block<3, 3>(3, 0) = R * dt;
  C.block<3, 3>(6, 0) = 0.5 * R * dt * dt;
  // Discrete-time noise from continuous densities: var / dt.
  cov_ = A * cov_ * A.transpose() + (gyro_var_ / dt) * B * B.transpose() +
         (acc_var_ / dt) * C * C.transpose();

  // Bias Jacobians (Forster et al., appendix B), updated with the pre-update dR.
  dp_dba_ += dv_dba_ * dt - 0.5 * R * dt * dt;
  dp_dbg_ += dv_dbg_ * dt - 0.5 * R * a_hat * dR_dbg_ * dt * dt;
  dv_dba_ += -R * dt;
  dv_dbg_ += -R * a_hat * dR_dbg_ * dt;
  dR_dbg_ = inc.matrix().transpose() * dR_dbg_ - Jr * dt;

  dp_ += dv_ * dt + 0.5 * R * a * dt * dt;
  dv_ += R * a * dt;
  dR_ = dR_ * inc;
  dt_ += dt;
}

SO3 ImuPreintegrator::corrected_delta_R(const Vec3& new_gyro_bias) const {
  return dR_ * SO3::exp(dR_dbg_ * (new_gyro_bias - bg_));
}

Vec3 ImuPreintegrator::corrected_delta_v(const Vec3& new_gyro_bias,
                                         const Vec3& new_acc_bias) const {
  return dv_ + dv_dbg_ * (new_gyro_bias - bg_) + dv_dba_ * (new_acc_bias - ba_);
}

Vec3 ImuPreintegrator::corrected_delta_p(const Vec3& new_gyro_bias,
                                         const Vec3& new_acc_bias) const {
  return dp_ + dp_dbg_ * (new_gyro_bias - bg_) + dp_dba_ * (new_acc_bias - ba_);
}

void ImuPreintegrator::predict(const SO3& R_i, const Vec3& v_i, const Vec3& p_i,
                               const Vec3& gravity, SO3* R_j, Vec3* v_j, Vec3* p_j) const {
  *R_j = R_i * dR_;
  *v_j = v_i + gravity * dt_ + R_i * dv_;
  *p_j = p_i + v_i * dt_ + 0.5 * gravity * dt_ * dt_ + R_i * dp_;
}

SO3 integrate_gyro(const std::vector<ImuSample>& imu, double t0, double t1) {
  SO3 R;
  for_each_imu_piece(imu, t0, t1,
                     [&](const Vec3&, const Vec3& w, double dt) { R = R * SO3::exp(w * dt); });
  return R;
}

ImuPreintegrator preintegrate(const std::vector<ImuSample>& imu, double t0, double t1,
                              const Vec3& gyro_bias, const Vec3& acc_bias, double gyro_noise,
                              double acc_noise) {
  ImuPreintegrator pi(gyro_bias, acc_bias, gyro_noise, acc_noise);
  for_each_imu_piece(imu, t0, t1,
                     [&](const Vec3& a, const Vec3& w, double dt) { pi.integrate(a, w, dt); });
  return pi;
}

}  // namespace lml
