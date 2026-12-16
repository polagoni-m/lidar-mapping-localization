#include "lml/tight_lio.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include "lml/point_to_plane_factor.hpp"
#include "lml/registration.hpp"
#include "lml/voxel_map.hpp"

namespace lml {

const char* to_string(DeskewMode m) {
  switch (m) {
    case DeskewMode::kImu:
      return "imu";
    case DeskewMode::kConstantVelocity:
      return "constant_velocity";
    case DeskewMode::kNone:
      return "none";
  }
  return "imu";
}

DeskewMode deskew_mode_from_string(const std::string& s) {
  if (s == "imu") {
    return DeskewMode::kImu;
  }
  if (s == "cv" || s == "constant_velocity") {
    return DeskewMode::kConstantVelocity;
  }
  if (s == "none") {
    return DeskewMode::kNone;
  }
  throw std::invalid_argument("unknown deskew mode: " + s);
}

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

double ms_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

Cloud range_filter(const Cloud& in, double rmin, double rmax) {
  Cloud out;
  out.reserve(in.size());
  for (const Vec3& p : in) {
    const double r = p.norm();
    if (r >= rmin && r <= rmax) {
      out.push_back(p);
    }
  }
  return out;
}

}  // namespace

// ---- PointToPlaneFactor ----

PointToPlaneFactor::PointToPlaneFactor(gtsam::Key key, const std::vector<PlaneCorrespondence>& corr,
                                       const SE3& T_imu_velo, double sigma)
    : gtsam::NoiseModelFactor1<gtsam::Pose3>(gtsam::noiseModel::Unit::Create(corr.size()), key) {
  s_.reserve(corr.size());
  for (const PlaneCorrespondence& c : corr) {
    s_.push_back(T_imu_velo * c.p);
    q_.push_back(c.q);
    n_.push_back(c.n);
    scale_.push_back(std::sqrt(c.weight) / sigma);
  }
}

gtsam::Vector PointToPlaneFactor::evaluateError(const gtsam::Pose3& X,
                                                boost::optional<gtsam::Matrix&> H) const {
  const std::size_t n = s_.size();
  gtsam::Vector e(n);
  const Mat3 R = X.rotation().matrix();
  const Vec3 t = X.translation();
  if (H) {
    H->resize(static_cast<Eigen::Index>(n), 6);
  }
  for (std::size_t i = 0; i < n; ++i) {
    const auto row = static_cast<Eigen::Index>(i);
    const Vec3 x = R * s_[i] + t;
    e(row) = scale_[i] * n_[i].dot(x - q_[i]);
    if (H) {
      const Eigen::RowVector3d nR = scale_[i] * n_[i].transpose() * R;
      H->block<1, 3>(row, 0) = -nR * SO3::hat(s_[i]);
      H->block<1, 3>(row, 3) = nR;
    }
  }
  return e;
}

// ---- TightLio ----

struct TightLio::Impl {
  TightLioParams p;
  std::vector<ImuSample> imu;
  SE3 T_velo_imu;
  SE3 T_imu_velo;
  Vec3 g_nav;

  std::vector<std::pair<Cloud, double>> buffer;
  bool initialised = false;
  InertialInit init;

  boost::shared_ptr<gtsam::PreintegrationCombinedParams> pim_params;
  gtsam::ISAM2 isam;
  VoxelMap map;
  SE3 last_kf_nav_velo;
  SE3 T_nav_velo0;
  std::uint64_t k = 0;
  double t_prev = 0.0;
  gtsam::Pose3 X_prev;
  gtsam::Vector3 V_prev;
  gtsam::imuBias::ConstantBias B_prev;

  Impl(const TightLioParams& params, std::vector<ImuSample> samples, const SE3& T_vi)
      : p(params),
        imu(std::move(samples)),
        T_velo_imu(T_vi),
        T_imu_velo(T_vi.inverse()),
        g_nav(0.0, 0.0, -params.gravity),
        isam(make_isam_params(params)),
        map(params.odom.map_voxel, params.odom.max_points_per_voxel) {
    pim_params = gtsam::PreintegrationCombinedParams::MakeSharedU(p.gravity);
    pim_params->setAccelerometerCovariance(gtsam::I_3x3 * p.acc_noise * p.acc_noise);
    pim_params->setGyroscopeCovariance(gtsam::I_3x3 * p.gyro_noise * p.gyro_noise);
    pim_params->setIntegrationCovariance(gtsam::I_3x3 * p.integration_cov);
    pim_params->setBiasAccCovariance(gtsam::I_3x3 * p.acc_bias_rw * p.acc_bias_rw);
    pim_params->setBiasOmegaCovariance(gtsam::I_3x3 * p.gyro_bias_rw * p.gyro_bias_rw);
    pim_params->setBiasAccOmegaInit(gtsam::I_6x6 * 1e-5);
  }

  static gtsam::ISAM2Params make_isam_params(const TightLioParams& p) {
    gtsam::ISAM2Params ip;
    ip.relinearizeThreshold = p.relinearize_threshold;
    ip.relinearizeSkip = 1;
    return ip;
  }

  void initialise() {
    // LiDAR-only odometry over the buffered scans, mapped into the IMU frame.
    OdometryParams op = p.odom;
    op.coarse_to_fine_start = true;
    op.time_scaled_velocity = true;
    LidarOdometry lo(op);
    std::vector<SE3> T_imu;
    std::vector<double> t_imu;
    for (const auto& [scan, t] : buffer) {
      const SE3 T_velo = lo.process(scan, t).pose;
      T_imu.push_back(T_imu_velo * T_velo * T_velo_imu);
      t_imu.push_back(t + p.time_offset);
    }
    init = inertial_init(T_imu, t_imu, imu, p.gravity);
    if (!init.ok) {
      // Fallback: gravity from the mean specific force over the window, zero velocity.
      Vec3 f = Vec3::Zero();
      int n = 0;
      for_each_imu_piece(imu, t_imu.front(), t_imu.back(), [&](const Vec3& a, const Vec3&, double) {
        f += a;
        ++n;
      });
      const Vec3 u = n > 0 ? Vec3(-f / n) : Vec3(-Vec3::UnitZ());
      init.R_nav_imu0 = SO3(Eigen::Quaterniond::FromTwoVectors(u.normalized(), -Vec3::UnitZ())
                                .normalized()
                                .toRotationMatrix());
      init.velocities_imu0.assign(T_imu.size(), Vec3::Zero());
    }
    initialised = true;
  }

  Cloud deskew(const Cloud& frame, const SE3& X, const Vec3& v, const Vec3& bg, const Vec3& ba,
               double t, const SE3* X_prev_velo, double dt) const {
    const double period = p.odom.scan_period;
    switch (p.deskew) {
      case DeskewMode::kNone:
        return frame;
      case DeskewMode::kConstantVelocity: {
        if (X_prev_velo == nullptr || dt <= 1e-3) {
          return frame;
        }
        const SE3 rel = X_prev_velo->inverse() * (X * T_imu_velo);
        return deskew_cloud(frame, rel.log() * (period / dt), p.odom.deskew_sign);
      }
      case DeskewMode::kImu: {
        const ImuState s{X.so3(), X.translation(), v};
        const SweepMotion m =
            imu_sweep_motion(s, imu, t + p.time_offset, 0.5 * period, p.deskew_bins, bg, ba, g_nav);
        return deskew_cloud_imu(frame, m, T_velo_imu, period, p.odom.deskew_sign);
      }
    }
    return frame;
  }

  bool maybe_insert_keyframe(const Cloud& deskewed, const SE3& T_nav_velo, bool force) {
    const SE3 delta = last_kf_nav_velo.inverse() * T_nav_velo;
    const double angle_deg = delta.so3().log().norm() * 180.0 / M_PI;
    if (!force && delta.translation().norm() < p.odom.keyframe_distance &&
        angle_deg < p.odom.keyframe_angle_deg) {
      return false;
    }
    map.add(transform_cloud(T_nav_velo, deskewed));
    map.remove_far(T_nav_velo.translation(), p.odom.local_map_radius);
    last_kf_nav_velo = T_nav_velo;
    return true;
  }

  TightLioFrame step(const Cloud& scan, double t, std::size_t buffer_index) {
    const auto t0 = std::chrono::steady_clock::now();
    TightLioFrame out;
    out.t = t;
    const Cloud frame = voxel_downsample(range_filter(scan, p.odom.min_range, p.odom.max_range),
                                         p.odom.frame_voxel);
    if (k == 0) {
      const Vec3 v0 = init.R_nav_imu0 * init.velocities_imu0.at(buffer_index);
      const SE3 X0(init.R_nav_imu0, Vec3::Zero());
      gtsam::NonlinearFactorGraph graph;
      gtsam::Values values;
      values.insert(X(0), to_gtsam(X0));
      values.insert(V(0), gtsam::Vector3(v0));
      values.insert(B(0), gtsam::imuBias::ConstantBias());
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
          X(0), to_gtsam(X0), gtsam::noiseModel::Isotropic::Sigma(6, 1e-4));
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(
          V(0), gtsam::Vector3(v0), gtsam::noiseModel::Isotropic::Sigma(3, p.velocity_prior));
      gtsam::Vector6 bs;
      bs << p.acc_bias_prior, p.acc_bias_prior, p.acc_bias_prior, p.gyro_bias_prior,
          p.gyro_bias_prior, p.gyro_bias_prior;
      graph.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(
          B(0), gtsam::imuBias::ConstantBias(), gtsam::noiseModel::Diagonal::Sigmas(bs));
      isam.update(graph, values);
      X_prev = to_gtsam(X0);
      V_prev = v0;
      B_prev = gtsam::imuBias::ConstantBias();
      T_nav_velo0 = X0 * T_imu_velo;
      const Cloud deskewed = deskew(frame, X0, v0, Vec3::Zero(), Vec3::Zero(), t, nullptr, 0.0);
      last_kf_nav_velo = T_nav_velo0;
      out.keyframe = maybe_insert_keyframe(deskewed, T_nav_velo0, true);
      out.pose_velo = SE3();
      out.velocity_nav = v0;
      out.gyro_bias = Vec3::Zero();
      out.acc_bias = Vec3::Zero();
      out.ms = ms_since(t0);
      t_prev = t;
      ++k;
      return out;
    }

    // 1. IMU preintegration from the previous scan and state prediction.
    gtsam::PreintegratedCombinedMeasurements pim(pim_params, B_prev);
    for_each_imu_piece(
        imu, t_prev + p.time_offset, t + p.time_offset,
        [&](const Vec3& a, const Vec3& w, double dt) { pim.integrateMeasurement(a, w, dt); });
    const gtsam::NavState pred = pim.predict(gtsam::NavState(X_prev, V_prev), B_prev);
    gtsam::NonlinearFactorGraph imu_graph;
    imu_graph.emplace_shared<gtsam::CombinedImuFactor>(X(k - 1), V(k - 1), X(k), V(k), B(k - 1),
                                                       B(k), pim);
    gtsam::Values new_values;
    new_values.insert(X(k), pred.pose());
    new_values.insert(V(k), pred.v());
    new_values.insert(B(k), B_prev);

    const SE3 X_prev_velo = from_gtsam(X_prev) * T_imu_velo;
    const double dt = t - t_prev;
    SE3 Xc = from_gtsam(pred.pose());
    Vec3 vc = pred.v();
    gtsam::imuBias::ConstantBias bc = B_prev;
    gtsam::FactorIndices to_remove;
    Cloud deskewed;
    int it = 0;
    for (; it < p.max_iterations; ++it) {
      // 2. Deskew with the IMU propagated from the current state estimate.
      deskewed = deskew(frame, Xc, vc, bc.gyroscope(), bc.accelerometer(), t, &X_prev_velo, dt);
      const Cloud source = voxel_downsample(deskewed, p.odom.source_voxel);
      // 3. Data association at the current pose, then the joint IMU + LiDAR update.
      const auto corr = associate_point_to_plane(source, map, Xc * T_imu_velo, p.odom.reg);
      gtsam::NonlinearFactorGraph graph = it == 0 ? imu_graph : gtsam::NonlinearFactorGraph();
      const bool lidar = static_cast<int>(corr.size()) >= p.min_correspondences;
      if (lidar) {
        graph.emplace_shared<PointToPlaneFactor>(X(k), corr, T_imu_velo, p.lidar_sigma);
      }
      // A later round with too few correspondences keeps the previous round's LiDAR factor rather
      // than removing it, so the scan does not silently become an IMU-only update.
      const gtsam::ISAM2Result r = isam.update(graph, it == 0 ? new_values : gtsam::Values(),
                                               lidar ? to_remove : gtsam::FactorIndices());
      if (lidar) {
        to_remove.clear();
        to_remove.push_back(r.newFactorsIndices.back());
      }
      for (int s = 1; s < p.isam_steps; ++s) {
        isam.update();
      }
      const SE3 Xn = from_gtsam(isam.calculateEstimate<gtsam::Pose3>(X(k)));
      vc = isam.calculateEstimate<gtsam::Vector3>(V(k));
      bc = isam.calculateEstimate<gtsam::imuBias::ConstantBias>(B(k));
      const SE3 d = Xc.inverse() * Xn;
      Xc = Xn;
      if (lidar) {
        out.correspondences = static_cast<int>(corr.size());
      }
      if (!lidar ||
          (d.so3().log().norm() < p.converge_rot && d.translation().norm() < p.converge_trans)) {
        ++it;
        break;
      }
    }
    // 4. Map update with the scan deskewed at the final state.
    deskewed = deskew(frame, Xc, vc, bc.gyroscope(), bc.accelerometer(), t, &X_prev_velo, dt);
    const SE3 T_nav_velo = Xc * T_imu_velo;
    out.keyframe = out.correspondences > 0 && maybe_insert_keyframe(deskewed, T_nav_velo, false);
    out.iterations = it;
    out.pose_velo = T_nav_velo0.inverse() * T_nav_velo;
    out.velocity_nav = vc;
    out.gyro_bias = bc.gyroscope();
    out.acc_bias = bc.accelerometer();
    out.prior_gap_s = dt;
    X_prev = to_gtsam(Xc);
    V_prev = vc;
    B_prev = bc;
    t_prev = t;
    ++k;
    out.ms = ms_since(t0);
    return out;
  }

  std::vector<TightLioFrame> flush() {
    if (!initialised) {
      initialise();
    }
    std::vector<TightLioFrame> out;
    for (std::size_t i = 0; i < buffer.size(); ++i) {
      out.push_back(step(buffer[i].first, buffer[i].second, i));
    }
    buffer.clear();
    return out;
  }
};

TightLio::TightLio(const TightLioParams& params, std::vector<ImuSample> imu, const SE3& T_velo_imu)
    : impl_(std::make_unique<Impl>(params, std::move(imu), T_velo_imu)) {}

TightLio::~TightLio() = default;

std::vector<TightLioFrame> TightLio::process(const Cloud& scan, double t) {
  if (impl_->initialised) {
    return {impl_->step(scan, t, 0)};
  }
  impl_->buffer.emplace_back(scan, t);
  if (static_cast<int>(impl_->buffer.size()) < std::max(impl_->p.init_scans, 3)) {
    return {};
  }
  return impl_->flush();
}

std::vector<TightLioFrame> TightLio::finish() {
  if (impl_->buffer.empty()) {
    return {};
  }
  return impl_->flush();
}

std::vector<SE3> TightLio::smoothed_poses() const {
  std::vector<SE3> out;
  if (impl_->k == 0) {
    return out;
  }
  const gtsam::Values est = impl_->isam.calculateEstimate();
  const SE3 T0_inv = (from_gtsam(est.at<gtsam::Pose3>(X(0))) * impl_->T_imu_velo).inverse();
  for (std::uint64_t i = 0; i < impl_->k; ++i) {
    out.push_back(T0_inv * from_gtsam(est.at<gtsam::Pose3>(X(i))) * impl_->T_imu_velo);
  }
  return out;
}

std::vector<std::pair<Vec3, Vec3>> TightLio::smoothed_biases() const {
  std::vector<std::pair<Vec3, Vec3>> out;
  if (impl_->k == 0) {
    return out;
  }
  const gtsam::Values est = impl_->isam.calculateEstimate();
  for (std::uint64_t i = 0; i < impl_->k; ++i) {
    const auto b = est.at<gtsam::imuBias::ConstantBias>(B(i));
    out.emplace_back(b.gyroscope(), b.accelerometer());
  }
  return out;
}

const InertialInit& TightLio::inertial_initialisation() const { return impl_->init; }

}  // namespace lml
