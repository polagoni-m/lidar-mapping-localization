#include "lml/imu_deskew.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <tuple>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "lml/odometry.hpp"

namespace lml {

ImuState propagate_imu(const ImuState& s, const std::vector<ImuSample>& imu, double t0, double t1,
                       const Vec3& gyro_bias, const Vec3& acc_bias, const Vec3& gravity) {
  ImuState x = s;
  if (t1 >= t0) {
    for_each_imu_piece(imu, t0, t1, [&](const Vec3& f, const Vec3& w, double dt) {
      const Vec3 a = x.R * (f - acc_bias) + gravity;
      x.p += x.v * dt + 0.5 * a * dt * dt;
      x.v += a * dt;
      x.R = x.R * SO3::exp((w - gyro_bias) * dt);
    });
    return x;
  }
  // Backwards: collect the pieces of [t1, t0] and undo them from the last one.
  std::vector<std::tuple<Vec3, Vec3, double>> pieces;
  for_each_imu_piece(
      imu, t1, t0, [&](const Vec3& f, const Vec3& w, double dt) { pieces.emplace_back(f, w, dt); });
  for (auto it = pieces.rbegin(); it != pieces.rend(); ++it) {
    const auto& [f, w, dt] = *it;
    x.R = x.R * SO3::exp(-(w - gyro_bias) * dt);
    const Vec3 a = x.R * (f - acc_bias) + gravity;
    x.v -= a * dt;
    x.p -= x.v * dt + 0.5 * a * dt * dt;
  }
  return x;
}

const SE3& SweepMotion::at(double o) const {
  const int n = static_cast<int>(T_ref_t.size());
  if (n == 1) {
    return T_ref_t.front();
  }
  const double u = (o + half_window) / (2.0 * half_window) * (n - 1);
  const int b = std::clamp(static_cast<int>(std::lround(u)), 0, n - 1);
  return T_ref_t[static_cast<std::size_t>(b)];
}

SweepMotion imu_sweep_motion(const ImuState& s_ref, const std::vector<ImuSample>& imu, double t_ref,
                             double half_window, int bins, const Vec3& gyro_bias,
                             const Vec3& acc_bias, const Vec3& gravity) {
  SweepMotion m;
  m.half_window = half_window;
  bins = std::max(bins, 1);
  m.T_ref_t.resize(static_cast<std::size_t>(bins));
  const SE3 T_ref_inv = SE3(s_ref.R, s_ref.p).inverse();
  auto offset = [&](int b) {
    return bins == 1 ? 0.0 : -half_window + 2.0 * half_window * b / (bins - 1);
  };
  // Walk outwards from the reference time in both directions, one bin at a time.
  int mid = 0;
  while (mid + 1 < bins && offset(mid + 1) <= 0.0) {
    ++mid;
  }
  ImuState fwd = s_ref;
  double t_fwd = t_ref;
  for (int b = mid; b < bins; ++b) {
    const double t = t_ref + offset(b);
    fwd = propagate_imu(fwd, imu, t_fwd, t, gyro_bias, acc_bias, gravity);
    t_fwd = t;
    m.T_ref_t[static_cast<std::size_t>(b)] = T_ref_inv * SE3(fwd.R, fwd.p);
  }
  ImuState bwd = s_ref;
  double t_bwd = t_ref;
  for (int b = mid - 1; b >= 0; --b) {
    const double t = t_ref + offset(b);
    bwd = propagate_imu(bwd, imu, t_bwd, t, gyro_bias, acc_bias, gravity);
    t_bwd = t;
    m.T_ref_t[static_cast<std::size_t>(b)] = T_ref_inv * SE3(bwd.R, bwd.p);
  }
  return m;
}

Cloud deskew_cloud_imu(const Cloud& cloud, const SweepMotion& motion, const SE3& T_velo_imu,
                       double period, double sign) {
  const SE3 T_imu_velo = T_velo_imu.inverse();
  std::vector<SE3> T_velo(motion.T_ref_t.size());
  for (std::size_t b = 0; b < T_velo.size(); ++b) {
    T_velo[b] = T_velo_imu * motion.T_ref_t[b] * T_imu_velo;
  }
  SweepMotion lidar = motion;
  lidar.T_ref_t = T_velo;
  Cloud out(cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const double o = sign * (sweep_time(cloud[i]) - 0.5) * period;
    out[i] = lidar.at(o) * cloud[i];
  }
  return out;
}

namespace {

struct Interval {
  double dt;
  Vec3 dp_rhs;  ///< p_k+1 - p_k - R_k dp
  Vec3 dv_rhs;  ///< R_k dv
};

std::vector<Interval> make_intervals(const std::vector<SE3>& T, const std::vector<double>& t,
                                     const std::vector<ImuSample>& imu) {
  std::vector<Interval> out;
  for (std::size_t k = 0; k + 1 < T.size(); ++k) {
    const ImuPreintegrator pi = preintegrate(imu, t[k], t[k + 1]);
    const Mat3 Rk = T[k].rotationMatrix();
    out.push_back({t[k + 1] - t[k], T[k + 1].translation() - T[k].translation() - Rk * pi.delta_p(),
                   Rk * pi.delta_v()});
  }
  return out;
}

// Solves for the velocities (and, if g_basis has columns, a gravity correction g0 + B d).
// Unknown order: v_0..v_n (3 each), then d.
Eigen::VectorXd solve_linear(const std::vector<Interval>& iv, const Vec3& g0,
                             const Eigen::MatrixXd& B, double* rms) {
  const int n = static_cast<int>(iv.size()) + 1;
  const int ng = static_cast<int>(B.cols());
  const int cols = 3 * n + ng;
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(6 * (n - 1), cols);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(6 * (n - 1));
  for (int k = 0; k + 1 < n; ++k) {
    const Interval& I = iv[static_cast<std::size_t>(k)];
    const int r = 6 * k;
    // position: v_k dt + (g0 + B d) dt^2 / 2 = dp_rhs
    A.block<3, 3>(r, 3 * k) = Mat3::Identity() * I.dt;
    if (ng > 0) {
      A.block(r, 3 * n, 3, ng) = 0.5 * I.dt * I.dt * B;
    }
    b.segment<3>(r) = I.dp_rhs - 0.5 * I.dt * I.dt * g0;
    // velocity: v_k+1 - v_k - (g0 + B d) dt = dv_rhs
    A.block<3, 3>(r + 3, 3 * (k + 1)) = Mat3::Identity();
    A.block<3, 3>(r + 3, 3 * k) = -Mat3::Identity();
    if (ng > 0) {
      A.block(r + 3, 3 * n, 3, ng) = -I.dt * B;
    }
    b.segment<3>(r + 3) = I.dv_rhs + I.dt * g0;
  }
  const Eigen::VectorXd x = A.colPivHouseholderQr().solve(b);
  if (rms != nullptr) {
    *rms = std::sqrt((A * x - b).squaredNorm() / static_cast<double>(b.size()));
  }
  return x;
}

}  // namespace

InertialInit inertial_init(const std::vector<SE3>& T_imu0_imuk, const std::vector<double>& t_imu,
                           const std::vector<ImuSample>& imu, double gravity_norm) {
  InertialInit out;
  if (T_imu0_imuk.size() < 3 || T_imu0_imuk.size() != t_imu.size()) {
    return out;
  }
  const std::vector<Interval> iv = make_intervals(T_imu0_imuk, t_imu, imu);
  const int n = static_cast<int>(T_imu0_imuk.size());
  // 1. Unconstrained: g is a free 3-vector (B = I, g0 = 0).
  double rms = 0.0;
  const Eigen::VectorXd x_free =
      solve_linear(iv, Vec3::Zero(), Eigen::MatrixXd::Identity(3, 3), &rms);
  const Vec3 g_free = x_free.segment<3>(3 * n);
  out.gravity_norm_free = g_free.norm();
  if (!g_free.allFinite() || g_free.norm() < 1e-6) {
    return out;
  }
  // 2. |g| fixed: g = |g| u, refined on the sphere with a 2D tangent correction (3 rounds).
  Vec3 u = g_free.normalized();
  Eigen::VectorXd x;
  for (int round = 0; round < 3; ++round) {
    const Vec3 a = std::abs(u.x()) < 0.9 ? Vec3::UnitX() : Vec3::UnitY();
    Eigen::MatrixXd B(3, 2);
    B.col(0) = u.cross(a).normalized();
    B.col(1) = u.cross(Vec3(B.col(0)));
    x = solve_linear(iv, gravity_norm * u, B, &rms);
    u = (gravity_norm * u + B * x.tail<2>()).normalized();
  }
  // Final velocities with g fixed exactly on the sphere.
  x = solve_linear(iv, gravity_norm * u, Eigen::MatrixXd(3, 0), &rms);
  out.gravity_imu0 = gravity_norm * u;
  out.residual_rms = rms;
  out.tilt_from_free_deg =
      std::acos(std::clamp(u.dot(g_free.normalized()), -1.0, 1.0)) * 180.0 / M_PI;
  for (int k = 0; k < n; ++k) {
    out.velocities_imu0.push_back(x.segment<3>(3 * k));
  }
  out.R_nav_imu0 =
      SO3(Eigen::Quaterniond::FromTwoVectors(u, -Vec3::UnitZ()).normalized().toRotationMatrix());
  out.ok = x.allFinite();
  return out;
}

}  // namespace lml
