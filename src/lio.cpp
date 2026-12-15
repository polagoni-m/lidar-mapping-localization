#include "lml/lio.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace lml {

namespace {

using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;

gtsam::Pose3 to_gtsam(const SE3& T) {
  return gtsam::Pose3(gtsam::Rot3(T.rotationMatrix()), gtsam::Point3(T.translation()));
}

SE3 from_gtsam(const gtsam::Pose3& P) {
  return SE3(SO3::fitToSO3(P.rotation().matrix()), Vec3(P.translation()));
}

// IMU poses in the navigation frame from LiDAR odometry poses T_velo0_veloi.
std::vector<SE3> nav_imu_poses(const std::vector<SE3>& odom_velo, const SE3& T_velo_imu,
                               const SO3& R_nav_imu0) {
  const SE3 T_imu_velo = T_velo_imu.inverse();
  const SE3 T_nav_imu0(R_nav_imu0, Vec3::Zero());
  std::vector<SE3> out;
  out.reserve(odom_velo.size());
  for (const SE3& T : odom_velo) {
    out.push_back(T_nav_imu0 * T_imu_velo * T * T_velo_imu);
  }
  return out;
}

std::vector<SE3> back_to_velo(const std::vector<SE3>& nav_imu, const SE3& T_velo_imu,
                              const SO3& R_nav_imu0) {
  const SE3 T_imu_velo = T_velo_imu.inverse();
  const SE3 T_imu0_nav = SE3(R_nav_imu0, Vec3::Zero()).inverse();
  std::vector<SE3> out;
  for (const SE3& T : nav_imu) {
    out.push_back(T_velo_imu * T_imu0_nav * T * T_imu_velo);
  }
  // Express relative to the first LiDAR pose, like the odometry and ground truth.
  const SE3 first_inv = out.front().inverse();
  for (SE3& T : out) {
    T = first_inv * T;
  }
  return out;
}

}  // namespace

LioResult lidar_inertial_smoothing(const std::vector<SE3>& odom_velo,
                                   const std::vector<double>& lidar_t,
                                   const std::vector<ImuSample>& imu, const SE3& T_velo_imu,
                                   const SO3& R_nav_imu0, const LioParams& p) {
  if (odom_velo.size() != lidar_t.size() || odom_velo.size() < 3) {
    throw std::invalid_argument("one LiDAR time per odometry pose, at least 3");
  }
  const auto t_start = std::chrono::steady_clock::now();
  const std::vector<SE3> init = nav_imu_poses(odom_velo, T_velo_imu, R_nav_imu0);
  const std::size_t n = init.size();

  auto params = gtsam::PreintegrationCombinedParams::MakeSharedU(p.gravity);
  params->setAccelerometerCovariance(gtsam::I_3x3 * p.acc_noise * p.acc_noise);
  params->setGyroscopeCovariance(gtsam::I_3x3 * p.gyro_noise * p.gyro_noise);
  params->setIntegrationCovariance(gtsam::I_3x3 * p.integration_cov);
  params->setBiasAccCovariance(gtsam::I_3x3 * p.acc_bias_rw * p.acc_bias_rw);
  params->setBiasOmegaCovariance(gtsam::I_3x3 * p.gyro_bias_rw * p.gyro_bias_rw);
  params->setBiasAccOmegaInit(gtsam::I_6x6 * 1e-5);

  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  int imu_factors = 0;
  gtsam::Vector6 lidar_sig;
  lidar_sig << p.lidar.rot, p.lidar.rot, p.lidar.rot, p.lidar.trans, p.lidar.trans, p.lidar.trans;
  const auto lidar_noise = gtsam::noiseModel::Diagonal::Sigmas(lidar_sig);
  const auto prior_pose = gtsam::noiseModel::Isotropic::Sigma(6, 1e-4);
  const auto prior_vel = gtsam::noiseModel::Isotropic::Sigma(3, 1.0);
  gtsam::Vector6 bias_sig;
  bias_sig << 0.2, 0.2, 0.2, 0.02, 0.02, 0.02;
  const auto prior_bias = gtsam::noiseModel::Diagonal::Sigmas(bias_sig);

  for (std::size_t i = 0; i < n; ++i) {
    const auto k = static_cast<std::uint64_t>(i);
    values.insert(X(k), to_gtsam(init[i]));
    const std::size_t a = i == 0 ? 0 : i - 1;
    const std::size_t b = i == 0 ? 1 : i;
    const Vec3 v0 = (init[b].translation() - init[a].translation()) / (lidar_t[b] - lidar_t[a]);
    values.insert(V(k), gtsam::Vector3(v0));
    values.insert(B(k), gtsam::imuBias::ConstantBias());
    if (i == 0) {
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(0), to_gtsam(init[0]), prior_pose);
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(V(0), gtsam::Vector3(v0), prior_vel);
      graph.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(
          B(0), gtsam::imuBias::ConstantBias(), prior_bias);
      continue;
    }
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        X(k - 1), X(k), to_gtsam(init[i - 1].inverse() * init[i]), lidar_noise);
    gtsam::PreintegratedCombinedMeasurements pim(params, gtsam::imuBias::ConstantBias());
    for_each_imu_piece(
        imu, lidar_t[i - 1] + p.time_offset, lidar_t[i] + p.time_offset,
        [&](const Vec3& acc, const Vec3& w, double dt) { pim.integrateMeasurement(acc, w, dt); });
    if (p.use_imu && pim.deltaTij() > 0.5 * (lidar_t[i] - lidar_t[i - 1])) {
      graph.emplace_shared<gtsam::CombinedImuFactor>(X(k - 1), V(k - 1), X(k), V(k), B(k - 1), B(k),
                                                     pim);
      ++imu_factors;
    } else {
      // Without IMU data the velocity and bias nodes still need constraints.
      graph.emplace_shared<gtsam::BetweenFactor<gtsam::Vector3>>(
          V(k - 1), V(k), gtsam::Vector3::Zero(), gtsam::noiseModel::Isotropic::Sigma(3, 10.0));
      graph.emplace_shared<gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>>(
          B(k - 1), B(k), gtsam::imuBias::ConstantBias(),
          gtsam::noiseModel::Isotropic::Sigma(6, 1e-3));
    }
  }
  LioResult res;
  res.imu_factors = imu_factors;
  res.initial_error = graph.error(values);
  gtsam::LevenbergMarquardtParams lm;
  lm.maxIterations = 100;
  const gtsam::Values out = gtsam::LevenbergMarquardtOptimizer(graph, values, lm).optimize();
  res.final_error = graph.error(out);
  std::vector<SE3> nav;
  for (std::size_t i = 0; i < n; ++i) {
    nav.push_back(from_gtsam(out.at<gtsam::Pose3>(X(static_cast<std::uint64_t>(i)))));
  }
  const auto bias = out.at<gtsam::imuBias::ConstantBias>(B(static_cast<std::uint64_t>(n - 1)));
  res.acc_bias = bias.accelerometer();
  res.gyro_bias = bias.gyroscope();
  res.lidar_poses = back_to_velo(nav, T_velo_imu, R_nav_imu0);
  res.ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  return res;
}

std::vector<SE3> imu_dead_reckoning(const std::vector<SE3>& odom_velo,
                                    const std::vector<double>& lidar_t,
                                    const std::vector<ImuSample>& imu, const SE3& T_velo_imu,
                                    const SO3& R_nav_imu0, double gravity, double time_offset) {
  const std::vector<SE3> init = nav_imu_poses(odom_velo, T_velo_imu, R_nav_imu0);
  SO3 R = init.front().so3();
  Vec3 p = init.front().translation();
  Vec3 v = (init[1].translation() - init[0].translation()) / (lidar_t[1] - lidar_t[0]);
  const Vec3 g(0.0, 0.0, -gravity);
  std::vector<SE3> nav = {init.front()};
  for (std::size_t i = 1; i < init.size(); ++i) {
    const ImuPreintegrator pi =
        preintegrate(imu, lidar_t[i - 1] + time_offset, lidar_t[i] + time_offset);
    SO3 Rj;
    Vec3 vj;
    Vec3 pj;
    pi.predict(R, v, p, g, &Rj, &vj, &pj);
    R = Rj;
    v = vj;
    p = pj;
    nav.emplace_back(R, p);
  }
  return back_to_velo(nav, T_velo_imu, R_nav_imu0);
}

}  // namespace lml
