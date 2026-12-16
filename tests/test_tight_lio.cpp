#include <cmath>
#include <cstdint>
#include <iostream>
#include <random>
#include <vector>

#include <gtest/gtest.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/PoseTranslationPrior.h>
#include <gtsam/slam/PriorFactor.h>

#include "lml/imu.hpp"
#include "lml/point_to_plane_factor.hpp"
#include "lml/tight_lio.hpp"
#include "synthetic_imu.hpp"
#include "synthetic_lidar.hpp"
#include "synthetic_scene.hpp"

namespace lml {
namespace {

using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;
using test::SlowDrive;
using test::SyntheticMotion;

gtsam::Pose3 to_gtsam(const SE3& T) {
  return gtsam::Pose3(gtsam::Rot3(T.rotationMatrix()), gtsam::Point3(T.translation()));
}

SE3 kitti_like_T_velo_imu() {
  return SE3(SO3::exp(Vec3(0.01, -0.015, 0.02)), Vec3(-0.81, 0.32, -0.80));
}

boost::shared_ptr<gtsam::PreintegrationCombinedParams> imu_params() {
  auto p = gtsam::PreintegrationCombinedParams::MakeSharedU(9.81);
  p->setAccelerometerCovariance(gtsam::I_3x3 * 1e-4);
  p->setGyroscopeCovariance(gtsam::I_3x3 * 1e-6);
  p->setIntegrationCovariance(gtsam::I_3x3 * 1e-8);
  p->setBiasAccCovariance(gtsam::I_3x3 * 1e-6);
  p->setBiasOmegaCovariance(gtsam::I_3x3 * 1e-8);
  p->setBiasAccOmegaInit(gtsam::I_6x6 * 1e-5);
  return p;
}

TEST(TightLio, PointToPlaneFactorJacobianMatchesNumeric) {
  std::mt19937 rng(3);
  std::normal_distribution<double> nd(0.0, 1.0);
  std::vector<PlaneCorrespondence> corr;
  for (int i = 0; i < 20; ++i) {
    const Vec3 n = Vec3(nd(rng), nd(rng), nd(rng)).normalized();
    corr.push_back({Vec3(10 * nd(rng), 10 * nd(rng), nd(rng)), Vec3(nd(rng), nd(rng), nd(rng)), n,
                    0.3 + 0.7 * std::abs(std::tanh(nd(rng)))});
  }
  const SE3 T_imu_velo = kitti_like_T_velo_imu().inverse();
  const PointToPlaneFactor f(X(0), corr, T_imu_velo, 0.05);
  for (int trial = 0; trial < 20; ++trial) {
    const gtsam::Pose3 P = to_gtsam(SE3::exp(
        (Vec6() << 5 * nd(rng), 5 * nd(rng), nd(rng), nd(rng), nd(rng), nd(rng)).finished()));
    gtsam::Matrix H;
    const gtsam::Vector e = f.evaluateError(P, H);
    const gtsam::Matrix Hn = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose3>(
        [&](const gtsam::Pose3& x) { return f.evaluateError(x); }, P, 1e-6);
    EXPECT_LT((H - Hn).cwiseAbs().maxCoeff(), 1e-4 * (1.0 + Hn.cwiseAbs().maxCoeff()));
    // Residual definition: sqrt(w) / sigma * n^T (X T_imu_velo p - q).
    const SE3 Xs(SO3::fitToSO3(P.rotation().matrix()), Vec3(P.translation()));
    const auto& c = corr[7];
    EXPECT_NEAR(e(7), std::sqrt(c.weight) / 0.05 * c.n.dot(Xs * T_imu_velo * c.p - c.q), 1e-9);
  }
}

TEST(TightLio, GtsamPreintegrationMatchesKnownMotionAndOwnPreintegrator) {
  const auto imu = test::synthetic_imu(1000.0, 3.0);
  const double t0 = 0.5;
  const double t1 = 1.7;
  gtsam::PreintegratedCombinedMeasurements pim(imu_params(), gtsam::imuBias::ConstantBias());
  for_each_imu_piece(imu, t0, t1, [&](const Vec3& a, const Vec3& w, double dt) {
    pim.integrateMeasurement(a, w, dt);
  });
  const gtsam::NavState s0(to_gtsam(SE3(SyntheticMotion::R(t0), SyntheticMotion::p(t0))),
                           SyntheticMotion::v(t0));
  const gtsam::NavState s1 = pim.predict(s0, gtsam::imuBias::ConstantBias());
  EXPECT_LT((SO3::fitToSO3(s1.attitude().matrix()).inverse() * SyntheticMotion::R(t1)).log().norm(),
            1e-5);
  EXPECT_LT((Vec3(s1.position()) - SyntheticMotion::p(t1)).norm(), 2e-3);
  EXPECT_LT((Vec3(s1.velocity()) - SyntheticMotion::v(t1)).norm(), 2e-3);
  // Same deltas as the own (Forster) preintegrator used by the deskew and the initialisation.
  const ImuPreintegrator own = preintegrate(imu, t0, t1);
  EXPECT_LT((own.delta_R().matrix() - pim.deltaRij().matrix()).norm(), 1e-7);
  EXPECT_LT((own.delta_v() - pim.deltaVij()).norm(), 1e-6);
  EXPECT_LT((own.delta_p() - pim.deltaPij()).norm(), 1e-6);
}

// A chain of IMU states every 0.2 s with CombinedImuFactors from biased synthetic IMU data.
struct Chain {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  int n = 0;
};

template <typename M>
Chain make_chain(double T, const Vec3& bg, const Vec3& ba) {
  Chain c;
  const auto imu = test::imu_of<M>(100.0, 0.0, T + 0.1, bg, ba);
  const double dt = 0.2;
  c.n = static_cast<int>(std::round(T / dt)) + 1;
  gtsam::Vector6 bs;
  bs << 0.1, 0.1, 0.1, 0.01, 0.01, 0.01;
  c.graph.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(
      B(0), gtsam::imuBias::ConstantBias(), gtsam::noiseModel::Diagonal::Sigmas(bs));
  for (int k = 0; k < c.n; ++k) {
    const auto key = static_cast<std::uint64_t>(k);
    const double t = k * dt;
    c.values.insert(X(key), to_gtsam(SE3(M::R(t), M::p(t))));
    c.values.insert(V(key), gtsam::Vector3(M::v(t)));
    c.values.insert(B(key), gtsam::imuBias::ConstantBias());
    if (k == 0) {
      continue;
    }
    gtsam::PreintegratedCombinedMeasurements pim(imu_params(), gtsam::imuBias::ConstantBias());
    for_each_imu_piece(imu, t - dt, t, [&](const Vec3& a, const Vec3& w, double h) {
      pim.integrateMeasurement(a, w, h);
    });
    c.graph.emplace_shared<gtsam::CombinedImuFactor>(X(key - 1), V(key - 1), X(key), V(key),
                                                     B(key - 1), B(key), pim);
  }
  return c;
}

TEST(TightLio, BiasesAreRecoveredWhenPosesAreKnown) {
  // What LiDAR gives the IMU in the tightly coupled graph: full poses at every scan. With them,
  // both biases are observable on a curving drive.
  const Vec3 bg(0.01, -0.02, 0.015);
  const Vec3 ba(0.15, -0.1, 0.08);
  Chain c = make_chain<SlowDrive>(4.0, bg, ba);
  for (int k = 0; k < c.n; ++k) {
    const auto key = static_cast<std::uint64_t>(k);
    c.graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        X(key), to_gtsam(SlowDrive::T(0.2 * k)),
        gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector6() << 1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 1e-3).finished()));
  }
  const gtsam::Values r = gtsam::LevenbergMarquardtOptimizer(c.graph, c.values).optimize();
  const auto b = r.at<gtsam::imuBias::ConstantBias>(B(static_cast<std::uint64_t>(c.n / 2)));
  EXPECT_LT((b.gyroscope() - bg).norm(), 1e-3);
  EXPECT_LT((b.accelerometer() - ba).norm(), 0.02);
  // Velocity is estimated too (it was never measured directly).
  const Vec3 v = r.at<gtsam::Vector3>(V(static_cast<std::uint64_t>(c.n / 2)));
  EXPECT_LT((v - SlowDrive::v(0.2 * (c.n / 2))).norm(), 0.02);
}

struct Straight {
  // Constant velocity, constant attitude: the specific force is gravity alone.
  static Vec3 p(double t) { return Vec3(5.0 * t, 0.0, 0.0); }
  static Vec3 v(double) { return Vec3(5.0, 0.0, 0.0); }
  static Vec3 a(double) { return Vec3::Zero(); }
  static SO3 R(double) { return SO3(); }
  static Vec3 omega_body(double) { return Vec3::Zero(); }
};

struct Weaving {
  // Yaw swings by +-1.2 rad and the speed varies, so the body axes sweep through the
  // navigation frame and the specific force changes direction.
  static Vec3 p(double t) {
    return Vec3(5.0 * t + 0.5 * std::sin(0.7 * t), 2.0 * std::sin(0.4 * t), 0);
  }
  static Vec3 v(double t) {
    return Vec3(5.0 + 0.35 * std::cos(0.7 * t), 0.8 * std::cos(0.4 * t), 0);
  }
  static Vec3 a(double t) { return Vec3(-0.245 * std::sin(0.7 * t), -0.32 * std::sin(0.4 * t), 0); }
  static SO3 R(double t) { return SO3::rotZ(1.2 * std::sin(0.6 * t)); }
  static Vec3 omega_body(double t) { return Vec3(0, 0, 0.72 * std::cos(0.6 * t)); }
};

// Marginal sigmas of the accelerometer bias at the last state when only positions are measured
// (as from GNSS) and the first attitude has a loose 3 deg prior.
template <typename M>
Vec3 acc_bias_sigma_position_only() {
  Chain c = make_chain<M>(8.0, Vec3::Zero(), Vec3::Zero());
  const double deg = M_PI / 180.0;
  c.graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      X(0), to_gtsam(SE3(M::R(0.0), M::p(0.0))),
      gtsam::noiseModel::Diagonal::Sigmas(
          (gtsam::Vector6() << 3 * deg, 3 * deg, 3 * deg, 0.01, 0.01, 0.01).finished()));
  for (int k = 1; k < c.n; ++k) {
    const auto key = static_cast<std::uint64_t>(k);
    c.graph.emplace_shared<gtsam::PoseTranslationPrior<gtsam::Pose3>>(
        X(key), gtsam::Point3(M::p(0.2 * k)), gtsam::noiseModel::Isotropic::Sigma(3, 0.01));
  }
  const gtsam::Values r = gtsam::LevenbergMarquardtOptimizer(c.graph, c.values).optimize();
  const gtsam::Matrix cov =
      gtsam::Marginals(c.graph, r).marginalCovariance(B(static_cast<std::uint64_t>(c.n - 1)));
  return cov.diagonal().head<3>().cwiseSqrt();
}

TEST(TightLio, HorizontalAccBiasIsUnobservableWithoutRotation) {
  // Classic INS result: with constant attitude, a roll/pitch error tilts gravity into the
  // horizontal plane exactly like a horizontal accelerometer bias, so position-only data cannot
  // separate them; the vertical bias is observable through gravity's magnitude. Turning makes
  // the horizontal biases observable.
  const Vec3 s_straight = acc_bias_sigma_position_only<Straight>();
  const Vec3 s_turning = acc_bias_sigma_position_only<Weaving>();
  std::cout << "acc bias sigma straight " << s_straight.transpose() << ", weaving "
            << s_turning.transpose() << "\n";
  EXPECT_GT(s_straight.x(), 5.0 * s_straight.z());
  EXPECT_GT(s_straight.y(), 5.0 * s_straight.z());
  EXPECT_LT(s_turning.x(), 0.5 * s_straight.x());
  EXPECT_LT(s_turning.y(), 0.5 * s_straight.y());
}

// ---- end-to-end regression on a short synthetic clip ----

struct ClipResult {
  double max_trans_err = 0.0;
  double max_rot_err_deg = 0.0;
  Vec3 final_gyro_bias;
  Vec3 final_acc_bias;
  int frames = 0;
};

ClipResult run_clip(DeskewMode deskew, const Vec3& bg, const Vec3& ba) {
  const Cloud scene = test::make_town(0.35, 0.005);
  const SE3 T_velo_imu = kitti_like_T_velo_imu();
  const SE3 T_imu_velo = T_velo_imu.inverse();
  const auto imu = test::imu_of<SlowDrive>(100.0, -0.2, 4.2, bg, ba);
  auto T_w_lidar = [&](double t) { return SlowDrive::T(t) * T_imu_velo; };
  TightLioParams p;
  p.deskew = deskew;
  p.init_scans = 6;
  p.odom.max_range = 60.0;
  TightLio lio(p, imu, T_velo_imu);
  std::vector<TightLioFrame> frames;
  std::vector<double> ts;
  for (int k = 0; k <= 20; ++k) {
    const double t = 0.2 * k;
    ts.push_back(t);
    for (auto& f : lio.process(test::distorted_scan(scene, T_w_lidar, t, 0.1), t)) {
      frames.push_back(f);
    }
  }
  ClipResult r;
  r.frames = static_cast<int>(frames.size());
  const SE3 T0_inv = T_w_lidar(0.0).inverse();
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const SE3 truth = T0_inv * T_w_lidar(ts[i]);
    const SE3 e = truth.inverse() * frames[i].pose_velo;
    r.max_trans_err = std::max(r.max_trans_err, e.translation().norm());
    r.max_rot_err_deg = std::max(r.max_rot_err_deg, e.so3().log().norm() * 180.0 / M_PI);
  }
  r.final_gyro_bias = frames.back().gyro_bias;
  r.final_acc_bias = frames.back().acc_bias;
  return r;
}

TEST(TightLio, RegressionOnASyntheticClip) {
  // 21 motion-distorted scans (5 Hz, 4 s) of the synthetic town with a 100 Hz IMU that has
  // constant biases. Thresholds are regression bounds for this exact clip.
  const Vec3 bg(0.004, -0.003, 0.005);
  const Vec3 ba(0.05, -0.04, 0.03);
  const ClipResult r = run_clip(DeskewMode::kImu, bg, ba);
  ASSERT_EQ(r.frames, 21);
  EXPECT_LT(r.max_trans_err, 0.05);
  EXPECT_LT(r.max_rot_err_deg, 0.2);
  // The gyro bias is observable from the LiDAR rotations within 4 s.
  EXPECT_LT((r.final_gyro_bias - bg).norm(), 2e-3);
}

TEST(TightLio, ImuDeskewBeatsNoDeskewOnTheSyntheticClip) {
  const ClipResult imu = run_clip(DeskewMode::kImu, Vec3::Zero(), Vec3::Zero());
  const ClipResult none = run_clip(DeskewMode::kNone, Vec3::Zero(), Vec3::Zero());
  EXPECT_LT(imu.max_trans_err, none.max_trans_err);
}

}  // namespace
}  // namespace lml
