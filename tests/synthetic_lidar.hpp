#pragma once

#include <cmath>
#include <vector>

#include "lml/imu.hpp"
#include "lml/odometry.hpp"
#include "lml/types.hpp"

namespace lml::test {

/// A slow, curving drive through the synthetic town (IMU body in a z-up navigation frame):
/// about 3 m/s along x with lateral and yaw oscillations, so that every scan stays inside the
/// scene of make_town() for t in [0, 4] s. Velocity and acceleration are analytic.
struct SlowDrive {
  static Vec3 p(double t) {
    return Vec3(-6.0 + 3.0 * t + 0.3 * std::sin(1.5 * t), 0.8 * std::sin(0.8 * t),
                0.05 * std::sin(t));
  }
  static Vec3 v(double t) {
    return Vec3(3.0 + 0.45 * std::cos(1.5 * t), 0.64 * std::cos(0.8 * t), 0.05 * std::cos(t));
  }
  static Vec3 a(double t) {
    return Vec3(-0.675 * std::sin(1.5 * t), -0.512 * std::sin(0.8 * t), -0.05 * std::sin(t));
  }
  static SO3 R(double t) {
    return SO3::exp(
        Vec3(0.02 * std::sin(2.0 * t), 0.02 * std::cos(1.3 * t), 0.3 * std::sin(0.6 * t)));
  }
  static Vec3 omega_body(double t) {
    const double h = 1e-5;
    return (R(t - h).inverse() * R(t + h)).log() / (2.0 * h);
  }
  static SE3 T(double t) { return SE3(R(t), p(t)); }
};

/// IMU samples of a motion M at `rate` Hz on [t0, t1], each evaluated at the middle of its hold
/// interval (the integrators use a zero-order hold), with optional constant biases.
template <typename M>
std::vector<ImuSample> imu_of(double rate, double t0, double t1, const Vec3& gyro_bias,
                              const Vec3& acc_bias, double g = 9.81) {
  std::vector<ImuSample> out;
  const double dt = 1.0 / rate;
  const Vec3 grav(0.0, 0.0, -g);
  for (double t = t0; t < t1 + 0.5 * dt; t += dt) {
    const double tm = t + 0.5 * dt;
    ImuSample s;
    s.t = t;
    s.gyro = M::omega_body(tm) + gyro_bias;
    s.acc = M::R(tm).inverse() * (M::a(tm) - grav) + acc_bias;
    out.push_back(s);
  }
  return out;
}

/// A motion-distorted scan of `scene` (world points) as a spinning LiDAR sees it: each point is
/// expressed in the LiDAR frame at the time its azimuth is swept, with the KITTI convention that
/// the scan time `t_ref` is the forward-facing direction (sweep_time 0.5). T_w_lidar(t) gives the
/// LiDAR pose. The point time is found by a short fixed-point iteration on the azimuth.
template <typename PoseFn>
Cloud distorted_scan(const Cloud& scene, PoseFn T_w_lidar, double t_ref, double period,
                     double max_range = 60.0) {
  Cloud out;
  const SE3 T_ref_inv = T_w_lidar(t_ref).inverse();
  for (const Vec3& x : scene) {
    Vec3 p = T_ref_inv * x;
    if (p.norm() < 2.0 || p.norm() > max_range) {
      continue;
    }
    for (int it = 0; it < 4; ++it) {
      const double t = t_ref + (sweep_time(p) - 0.5) * period;
      p = T_w_lidar(t).inverse() * x;
    }
    out.push_back(p);
  }
  return out;
}

}  // namespace lml::test
