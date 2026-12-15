#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "lml/imu_calib.hpp"
#include "synthetic_imu.hpp"

namespace lml {
namespace {

constexpr double kDeg = M_PI / 180.0;

SE3 extrinsic() { return SE3(SO3::exp(Vec3(0.01, -0.02, 0.03)), Vec3(-0.81, 0.32, -0.80)); }

/// B are IMU-frame motions; A = X B X^-1 are the matching LiDAR-frame motions.
std::vector<MotionPair> make_pairs(int n, bool planar, double noise_deg, double noise_m,
                                   unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  const SE3 X = extrinsic();
  std::vector<MotionPair> pairs;
  for (int i = 0; i < n; ++i) {
    Vec3 w(0.0, 0.0, 0.4 * nd(rng));
    if (!planar) {
      w.x() = 0.15 * nd(rng);
      w.y() = 0.15 * nd(rng);
    }
    const Vec3 t(2.0 + nd(rng), 0.3 * nd(rng), planar ? 0.0 : 0.2 * nd(rng));
    const SE3 B(SO3::exp(w), t);
    SE3 A = X * B * X.inverse();
    const Vec3 rn(nd(rng), nd(rng), nd(rng));
    const Vec3 tn(nd(rng), nd(rng), nd(rng));
    A = SE3(SO3::exp(rn * noise_deg * kDeg), tn * noise_m) * A;
    pairs.push_back({A, B});
  }
  return pairs;
}

double rot_err_deg(const SO3& a, const SO3& b) { return (a.inverse() * b).log().norm() / kDeg; }

TEST(HandEye, RecoversExactExtrinsic) {
  const auto pairs = make_pairs(40, false, 0.0, 0.0, 1);
  const HandEyeResult r = solve_hand_eye(pairs);
  EXPECT_EQ(r.pairs, 40);
  EXPECT_LT(rot_err_deg(r.R, extrinsic().so3()), 1e-6);
  EXPECT_LT((r.t - extrinsic().translation()).norm(), 1e-6);
  EXPECT_LT(r.rot_residual_rms_deg, 1e-6);
}

TEST(HandEye, NoisyPairsStillClose) {
  const auto pairs = make_pairs(200, false, 0.05, 0.01, 2);
  const HandEyeResult r = solve_hand_eye(pairs);
  EXPECT_LT(rot_err_deg(r.R, extrinsic().so3()), 0.1);
  EXPECT_LT((r.t - extrinsic().translation()).norm(), 0.05);
}

TEST(HandEye, RotationOnlySolver) {
  const auto pairs = make_pairs(30, false, 0.0, 0.0, 3);
  std::vector<SO3> A;
  std::vector<SO3> B;
  for (const auto& p : pairs) {
    A.push_back(p.A.so3());
    B.push_back(p.B.so3());
  }
  const HandEyeResult r = solve_hand_eye_rotation(A, B);
  EXPECT_LT(rot_err_deg(r.R, extrinsic().so3()), 1e-6);
}

TEST(HandEye, PlanarYawOnlyMotionIsDegenerate) {
  // A car that only yaws excites one rotation axis: two singular values collapse, the rotation
  // about that axis is undetermined, and the translation along it is unobservable.
  const auto pairs = make_pairs(60, true, 0.0, 0.0, 4);
  const HandEyeResult r = solve_hand_eye(pairs);
  EXPECT_LT(r.rot_singular_values(1), 1e-6 * r.rot_singular_values(0));
  const double smallest = r.trans_singular_values.minCoeff();
  EXPECT_LT(smallest, 1e-6 * r.trans_singular_values.maxCoeff());
  // The weak direction is the yaw axis expressed in the LiDAR frame.
  const Vec3 axis = extrinsic().so3() * Vec3::UnitZ();
  EXPECT_GT(std::abs(r.trans_weak_direction.dot(axis)), 0.999);
  // Only the yaw axis itself is pinned down: R_X maps the IMU z axis onto it, while the
  // rotation about that axis (and with it the in-plane translation) is not determined.
  EXPECT_LT((r.R * Vec3::UnitZ() - axis).norm(), 1e-6);
}

TEST(TimeOffset, RecoversInjectedShift) {
  // Synthetic 100 Hz IMU and 10 Hz "LiDAR" rotations, then the LiDAR clock is shifted.
  const auto imu = test::synthetic_imu(100.0, 40.0);
  for (const double tau_true : {-0.08, -0.03, 0.0, 0.05, 0.1}) {
    std::vector<double> lt;
    std::vector<SO3> lr;
    for (double t = 0.5; t < 39.5; t += 0.1) {
      // The LiDAR at its own time t saw the IMU-time rotation at t + tau_true.
      lt.push_back(t);
      lr.push_back(test::SyntheticMotion::R(t + tau_true));
    }
    const TimeOffsetResult r = estimate_time_offset(lt, lr, imu, 0.3, 0.002);
    EXPECT_NEAR(r.tau, tau_true, 0.004) << "tau_true " << tau_true;
    EXPECT_GT(r.intervals, 300);
  }
}

}  // namespace
}  // namespace lml
