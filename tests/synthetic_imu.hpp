#pragma once

#include <cmath>
#include <vector>

#include "lml/imu.hpp"

namespace lml::test {

/// A smooth synthetic vehicle-like motion in a z-up navigation frame.
struct SyntheticMotion {
  static Vec3 p(double t) {
    return Vec3(8.0 * t + std::sin(0.7 * t), 3.0 * std::sin(0.5 * t), 0.2 * std::sin(0.3 * t));
  }
  static Vec3 acc_world(double t) {
    return Vec3(-0.49 * std::sin(0.7 * t), -0.75 * std::sin(0.5 * t), -0.018 * std::sin(0.3 * t));
  }
  static SO3 R(double t) {
    return SO3::exp(Vec3(0.05 * std::sin(t), 0.03 * std::cos(0.7 * t), 0.4 * std::sin(0.2 * t)));
  }
  static Vec3 v(double t) {
    return Vec3(8.0 + 0.7 * std::cos(0.7 * t), 1.5 * std::cos(0.5 * t), 0.06 * std::cos(0.3 * t));
  }
  /// Body angular rate from a central difference of R(t).
  static Vec3 omega_body(double t) {
    const double h = 1e-5;
    return (R(t - h).inverse() * R(t + h)).log() / (2.0 * h);
  }
};

/// IMU samples at `rate` Hz on [0, T], evaluated at the middle of each hold interval so the
/// zero-order hold used by the integrators is second-order accurate.
inline std::vector<ImuSample> synthetic_imu(double rate, double T, double g = 9.81,
                                            const Vec3& gyro_bias = Vec3::Zero(),
                                            const Vec3& acc_bias = Vec3::Zero()) {
  std::vector<ImuSample> out;
  const double dt = 1.0 / rate;
  const Vec3 grav(0.0, 0.0, -g);
  for (double t = 0.0; t < T + 0.5 * dt; t += dt) {
    const double tm = t + 0.5 * dt;
    ImuSample s;
    s.t = t;
    s.gyro = SyntheticMotion::omega_body(tm) + gyro_bias;
    s.acc = SyntheticMotion::R(tm).inverse() * (SyntheticMotion::acc_world(tm) - grav) + acc_bias;
    out.push_back(s);
  }
  return out;
}

}  // namespace lml::test
