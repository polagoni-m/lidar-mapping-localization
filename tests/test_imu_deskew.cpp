#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "lml/imu_deskew.hpp"
#include "lml/odometry.hpp"
#include "synthetic_imu.hpp"
#include "synthetic_lidar.hpp"
#include "synthetic_scene.hpp"

namespace lml {
namespace {

using test::SlowDrive;
using test::SyntheticMotion;

const Vec3 kG(0.0, 0.0, -9.81);

ImuState truth(double t) {
  return {SyntheticMotion::R(t), SyntheticMotion::p(t), SyntheticMotion::v(t)};
}

// A LiDAR mounted like KITTI's Velodyne relative to the OXTS (lever arm ~1.1 m, small rotation).
SE3 kitti_like_T_velo_imu() {
  return SE3(SO3::exp(Vec3(0.01, -0.015, 0.02)), Vec3(-0.81, 0.32, -0.80));
}

TEST(ImuDeskew, ForwardPropagationMatchesTheKnownMotion) {
  const auto imu = test::synthetic_imu(1000.0, 3.0);
  const double t0 = 1.0;
  for (double t1 : {1.05, 1.2, 1.5}) {
    const ImuState s = propagate_imu(truth(t0), imu, t0, t1, Vec3::Zero(), Vec3::Zero(), kG);
    EXPECT_LT((s.R.inverse() * SyntheticMotion::R(t1)).log().norm(), 1e-5) << t1;
    EXPECT_LT((s.v - SyntheticMotion::v(t1)).norm(), 1e-3) << t1;
    EXPECT_LT((s.p - SyntheticMotion::p(t1)).norm(), 1e-3) << t1;
  }
}

TEST(ImuDeskew, BackwardPropagationMatchesTheKnownMotionAndInvertsForward) {
  const auto imu = test::synthetic_imu(1000.0, 3.0);
  const double t0 = 1.5;
  const ImuState back = propagate_imu(truth(t0), imu, t0, 1.45, Vec3::Zero(), Vec3::Zero(), kG);
  EXPECT_LT((back.R.inverse() * SyntheticMotion::R(1.45)).log().norm(), 1e-5);
  EXPECT_LT((back.v - SyntheticMotion::v(1.45)).norm(), 1e-4);
  EXPECT_LT((back.p - SyntheticMotion::p(1.45)).norm(), 1e-4);
  // Exact inverse step by step, also with biases and at a coarse (100 Hz) rate.
  const auto imu100 = test::synthetic_imu(100.0, 3.0);
  const Vec3 bg(0.01, -0.02, 0.005);
  const Vec3 ba(0.1, 0.05, -0.2);
  const ImuState f = propagate_imu(truth(t0), imu100, t0, 2.137, bg, ba, kG);
  const ImuState r = propagate_imu(f, imu100, 2.137, t0, bg, ba, kG);
  EXPECT_LT((r.R.inverse() * truth(t0).R).log().norm(), 1e-12);
  EXPECT_LT((r.v - truth(t0).v).norm(), 1e-10);
  EXPECT_LT((r.p - truth(t0).p).norm(), 1e-10);
}

TEST(ImuDeskew, BiasIsRemovedFromTheMeasurements) {
  const Vec3 bg(0.02, -0.01, 0.03);
  const Vec3 ba(0.2, -0.1, 0.15);
  const auto biased = test::synthetic_imu(1000.0, 3.0, 9.81, bg, ba);
  const ImuState s = propagate_imu(truth(0.5), biased, 0.5, 1.5, bg, ba, kG);
  EXPECT_LT((s.R.inverse() * SyntheticMotion::R(1.5)).log().norm(), 1e-5);
  EXPECT_LT((s.p - SyntheticMotion::p(1.5)).norm(), 2e-3);
  // Ignoring the accelerometer bias costs about |ba| t^2 / 2 = 0.14 m over 1 s.
  const ImuState wrong = propagate_imu(truth(0.5), biased, 0.5, 1.5, bg, Vec3::Zero(), kG);
  EXPECT_GT((wrong.p - SyntheticMotion::p(1.5)).norm(), 0.08);
}

TEST(ImuDeskew, SweepMotionGivesTheTrueRelativePoses) {
  const auto imu = test::synthetic_imu(100.0, 3.0);
  const double t_ref = 1.234;
  const SweepMotion m =
      imu_sweep_motion(truth(t_ref), imu, t_ref, 0.05, 101, Vec3::Zero(), Vec3::Zero(), kG);
  ASSERT_EQ(m.T_ref_t.size(), 101u);
  const SE3 T_ref(SyntheticMotion::R(t_ref), SyntheticMotion::p(t_ref));
  for (double o : {-0.05, -0.021, 0.0, 0.013, 0.05}) {
    const SE3 expected =
        T_ref.inverse() * SE3(SyntheticMotion::R(t_ref + o), SyntheticMotion::p(t_ref + o));
    const SE3 e = expected.inverse() * m.at(o);
    // 1 ms bins at 8 m/s: the nearest-bin quantisation is at most 0.5 ms (4 mm).
    EXPECT_LT(e.translation().norm(), 5e-3) << o;
    EXPECT_LT(e.so3().log().norm(), 1e-3) << o;
  }
  EXPECT_LT(m.at(0.0).log().norm(), 1e-12);
}

TEST(ImuDeskew, ImuDeskewRemovesTheMotionDistortion) {
  const Cloud scene = test::make_town(0.5, 0.0);
  const SE3 T_velo_imu = kitti_like_T_velo_imu();
  const SE3 T_imu_velo = T_velo_imu.inverse();
  // A fast turn (0.6 rad/s yaw, 8 m/s) so the distortion is large.
  struct Turn {
    static Vec3 p(double t) { return Vec3(8.0 * t, 0.5 * t * t, 0.0); }
    static Vec3 v(double t) { return Vec3(8.0, t, 0.0); }
    static Vec3 a(double) { return Vec3(0.0, 1.0, 0.0); }
    static SO3 R(double t) { return SO3::exp(Vec3(0.0, 0.0, 0.6 * t + 0.2 * t * t)); }
    static Vec3 omega_body(double t) { return Vec3(0.0, 0.0, 0.6 + 0.4 * t); }
  };
  const auto imu = test::imu_of<Turn>(100.0, 0.0, 2.0, Vec3::Zero(), Vec3::Zero());
  const double t_ref = 1.0;
  auto T_w_lidar = [&](double t) {
    return SE3(Turn::R(t), Turn::p(t) - Turn::p(0.0)) * T_imu_velo;
  };
  const Cloud raw = test::distorted_scan(scene, T_w_lidar, t_ref, 0.1);
  ASSERT_GT(raw.size(), 1000u);
  const ImuState s{Turn::R(t_ref), Turn::p(t_ref) - Turn::p(0.0), Turn::v(t_ref)};
  const SweepMotion m = imu_sweep_motion(s, imu, t_ref, 0.05, 101, Vec3::Zero(), Vec3::Zero(), kG);
  const Cloud fixed = deskew_cloud_imu(raw, m, T_velo_imu, 0.1);
  // Ground truth: every point seen from the LiDAR pose at t_ref.
  const SE3 T_ref_inv = T_w_lidar(t_ref).inverse();
  // A raw point was measured at the time of its azimuth; map it to the world and back.
  Cloud truth_pts;
  for (const Vec3& p : raw) {
    const double t = t_ref + (sweep_time(p) - 0.5) * 0.1;
    truth_pts.push_back(T_ref_inv * (T_w_lidar(t) * p));
  }
  double err_raw = 0.0;
  double err_imu = 0.0;
  for (std::size_t i = 0; i < raw.size(); ++i) {
    err_raw = std::max(err_raw, (raw[i] - truth_pts[i]).norm());
    err_imu = std::max(err_imu, (fixed[i] - truth_pts[i]).norm());
  }
  EXPECT_GT(err_raw, 0.3);  // up to 0.4 m of skew at the ends of the sweep
  // Nearest 1 ms bin: up to 0.5 ms of a ~1 rad/s turn at up to ~45 m range, about 2 cm.
  EXPECT_LT(err_imu, 0.03);
  EXPECT_LT(err_imu, 0.1 * err_raw);
}

TEST(ImuDeskew, InertialInitRecoversGravityAndVelocity) {
  // Start from a tilted attitude so that gravity in the first IMU frame is not along -z.
  const double t0 = 0.4;
  const auto imu = test::synthetic_imu(100.0, 4.0);
  std::vector<SE3> T;
  std::vector<double> t;
  const SE3 T0(SyntheticMotion::R(t0), SyntheticMotion::p(t0));
  for (int k = 0; k < 10; ++k) {
    const double tk = t0 + 0.2 * k;
    T.push_back(T0.inverse() * SE3(SyntheticMotion::R(tk), SyntheticMotion::p(tk)));
    t.push_back(tk);
  }
  const InertialInit r = inertial_init(T, t, imu, 9.81);
  ASSERT_TRUE(r.ok);
  const Vec3 g_true = SyntheticMotion::R(t0).inverse() * kG;
  const double ang = std::acos(r.gravity_imu0.normalized().dot(g_true.normalized()));
  EXPECT_LT(ang * 180.0 / M_PI, 0.2);
  EXPECT_NEAR(r.gravity_imu0.norm(), 9.81, 1e-9);
  EXPECT_NEAR(r.gravity_norm_free, 9.81, 0.1);
  ASSERT_EQ(r.velocities_imu0.size(), T.size());
  for (int k = 0; k < 10; ++k) {
    const Vec3 v_true = SyntheticMotion::R(t0).inverse() * SyntheticMotion::v(t0 + 0.2 * k);
    EXPECT_LT((r.velocities_imu0[static_cast<std::size_t>(k)] - v_true).norm(), 0.05) << k;
  }
  // R_nav_imu0 puts gravity on -z.
  EXPECT_LT((r.R_nav_imu0 * r.gravity_imu0 - kG).norm(), 1e-9);
}

TEST(ImuDeskew, InertialInitWorksOnTheSlowDrive) {
  const auto imu = test::imu_of<SlowDrive>(100.0, 0.0, 4.0, Vec3::Zero(), Vec3::Zero());
  std::vector<SE3> T;
  std::vector<double> t;
  for (int k = 0; k < 8; ++k) {
    T.push_back(SlowDrive::T(0.0).inverse() * SlowDrive::T(0.2 * k));
    t.push_back(0.2 * k);
  }
  const InertialInit r = inertial_init(T, t, imu, 9.81);
  ASSERT_TRUE(r.ok);
  const Vec3 g_true = SlowDrive::R(0.0).inverse() * kG;
  EXPECT_LT(std::acos(r.gravity_imu0.normalized().dot(g_true.normalized())) * 180.0 / M_PI, 0.2);
  EXPECT_LT((r.velocities_imu0[0] - SlowDrive::R(0.0).inverse() * SlowDrive::v(0.0)).norm(), 0.05);
}

}  // namespace
}  // namespace lml
