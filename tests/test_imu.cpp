#include <cmath>
#include <vector>

#include <gtest/gtest.h>
#include <gtsam/navigation/ImuFactor.h>

#include "lml/imu.hpp"
#include "synthetic_imu.hpp"

namespace lml {
namespace {

using test::SyntheticMotion;

TEST(Imu, RightJacobianMatchesNumeric) {
  const Vec3 phi(0.3, -0.2, 0.5);
  const Mat3 Jr = so3_right_jacobian(phi);
  const double h = 1e-6;
  for (int i = 0; i < 3; ++i) {
    Vec3 d = Vec3::Zero();
    d(i) = h;
    // Exp(phi + d) = Exp(phi) Exp(Jr d)  =>  Log(Exp(phi)^-1 Exp(phi + d)) / h = Jr e_i
    const Vec3 col = (SO3::exp(phi).inverse() * SO3::exp(phi + d)).log() / h;
    EXPECT_LT((col - Jr.col(i)).norm(), 1e-5);
  }
}

TEST(Imu, PreintegrationMatchesTheTrueMotion) {
  const auto imu = test::synthetic_imu(1000.0, 2.5);
  const double t0 = 0.3;
  const double t1 = 1.8;
  const ImuPreintegrator pi = preintegrate(imu, t0, t1);
  EXPECT_NEAR(pi.delta_t(), t1 - t0, 1e-9);
  SO3 Rj;
  Vec3 vj;
  Vec3 pj;
  pi.predict(SyntheticMotion::R(t0), SyntheticMotion::v(t0), SyntheticMotion::p(t0),
             Vec3(0.0, 0.0, -9.81), &Rj, &vj, &pj);
  EXPECT_LT((Rj.inverse() * SyntheticMotion::R(t1)).log().norm(), 1e-5);
  // Zero-order hold: the error is first order in the sample period (1 ms here).
  EXPECT_LT((vj - SyntheticMotion::v(t1)).norm(), 1e-3);
  EXPECT_LT((pj - SyntheticMotion::p(t1)).norm(), 1e-3);
}

TEST(Imu, LowRateSamplingIsWhatLimitsAccuracy) {
  // Same motion sampled at 10 Hz (KITTI *_sync OXTS) vs 100 Hz (extract): the 10 Hz error is
  // much larger, which is why the experiments use the 100 Hz OXTS packets.
  auto err = [](double rate) {
    const auto imu = test::synthetic_imu(rate, 2.5);
    const ImuPreintegrator pi = preintegrate(imu, 0.0, 2.0);
    SO3 Rj;
    Vec3 vj;
    Vec3 pj;
    pi.predict(SyntheticMotion::R(0.0), SyntheticMotion::v(0.0), SyntheticMotion::p(0.0),
               Vec3(0.0, 0.0, -9.81), &Rj, &vj, &pj);
    return (pj - SyntheticMotion::p(2.0)).norm();
  };
  EXPECT_GT(err(10.0), 3.0 * err(100.0));
}

TEST(Imu, BiasJacobiansPredictReintegration) {
  const Vec3 bg(0.002, -0.001, 0.003);
  const Vec3 ba(0.05, -0.02, 0.03);
  const auto imu = test::synthetic_imu(500.0, 2.0);
  const ImuPreintegrator base = preintegrate(imu, 0.0, 1.5, bg, ba);
  const Vec3 dbg(1e-3, -2e-3, 1.5e-3);
  const Vec3 dba(0.02, 0.01, -0.03);
  const ImuPreintegrator truth = preintegrate(imu, 0.0, 1.5, bg + dbg, ba + dba);
  // First-order correction vs re-integration, compared with the uncorrected difference.
  const double rot_err =
      (base.corrected_delta_R(bg + dbg).inverse() * truth.delta_R()).log().norm();
  const double rot_raw = (base.delta_R().inverse() * truth.delta_R()).log().norm();
  const double v_err = (base.corrected_delta_v(bg + dbg, ba + dba) - truth.delta_v()).norm();
  const double v_raw = (base.delta_v() - truth.delta_v()).norm();
  const double p_err = (base.corrected_delta_p(bg + dbg, ba + dba) - truth.delta_p()).norm();
  const double p_raw = (base.delta_p() - truth.delta_p()).norm();
  EXPECT_LT(rot_err, 0.01 * rot_raw);
  EXPECT_LT(v_err, 0.01 * v_raw);
  EXPECT_LT(p_err, 0.01 * p_raw);
}

TEST(Imu, BiasJacobiansMatchNumericDerivatives) {
  const auto imu = test::synthetic_imu(200.0, 1.2);
  const ImuPreintegrator base = preintegrate(imu, 0.0, 1.0);
  const double h = 1e-6;
  for (int i = 0; i < 3; ++i) {
    Vec3 d = Vec3::Zero();
    d(i) = h;
    const ImuPreintegrator g = preintegrate(imu, 0.0, 1.0, d, Vec3::Zero());
    const ImuPreintegrator a = preintegrate(imu, 0.0, 1.0, Vec3::Zero(), d);
    const Vec3 dR_num = (base.delta_R().inverse() * g.delta_R()).log() / h;
    EXPECT_LT((dR_num - base.dR_dbg().col(i)).norm(), 1e-4);
    EXPECT_LT(((g.delta_v() - base.delta_v()) / h - base.dv_dbg().col(i)).norm(), 1e-4);
    EXPECT_LT(((g.delta_p() - base.delta_p()) / h - base.dp_dbg().col(i)).norm(), 1e-4);
    EXPECT_LT(((a.delta_v() - base.delta_v()) / h - base.dv_dba().col(i)).norm(), 1e-4);
    EXPECT_LT(((a.delta_p() - base.delta_p()) / h - base.dp_dba().col(i)).norm(), 1e-4);
  }
}

TEST(Imu, AgreesWithGtsamPreintegration) {
  const auto imu = test::synthetic_imu(100.0, 1.5);
  const ImuPreintegrator mine = preintegrate(imu, 0.1, 1.3);
  auto params = gtsam::PreintegrationParams::MakeSharedU(9.81);
  params->setAccelerometerCovariance(gtsam::I_3x3 * 0.05 * 0.05);
  params->setGyroscopeCovariance(gtsam::I_3x3 * 0.005 * 0.005);
  params->setIntegrationCovariance(gtsam::I_3x3 * 1e-8);
  gtsam::PreintegratedImuMeasurements pim(params);
  for_each_imu_piece(imu, 0.1, 1.3, [&](const Vec3& a, const Vec3& w, double dt) {
    pim.integrateMeasurement(a, w, dt);
  });
  EXPECT_NEAR(pim.deltaTij(), mine.delta_t(), 1e-12);
  EXPECT_LT((pim.deltaRij().matrix() - mine.delta_R().matrix()).norm(), 1e-6);
  EXPECT_LT((Vec3(pim.deltaVij()) - mine.delta_v()).norm(), 1e-4);
  EXPECT_LT((Vec3(pim.deltaPij()) - mine.delta_p()).norm(), 1e-4);
  // Rotation block of the covariance agrees too (GTSAM orders the state as rot, pos, vel).
  const Mat3 cov_rot_gtsam = pim.preintMeasCov().block<3, 3>(0, 0);
  EXPECT_LT((cov_rot_gtsam - mine.covariance().block<3, 3>(0, 0)).norm(),
            1e-3 * cov_rot_gtsam.norm());
}

TEST(Imu, PiecewiseHoldClipsTheInterval) {
  std::vector<ImuSample> imu(3);
  imu[0].t = 0.0;
  imu[0].gyro = Vec3(0.0, 0.0, 1.0);
  imu[1].t = 0.1;
  imu[1].gyro = Vec3(0.0, 0.0, 2.0);
  imu[2].t = 0.2;
  imu[2].gyro = Vec3(0.0, 0.0, 3.0);
  // [0.05, 0.25]: 0.05 s at 1 rad/s, 0.1 s at 2, 0.05 s at 3 (last sample held) = 0.4 rad.
  EXPECT_NEAR(integrate_gyro(imu, 0.05, 0.25).log().z(), 0.4, 1e-12);
}

}  // namespace
}  // namespace lml
