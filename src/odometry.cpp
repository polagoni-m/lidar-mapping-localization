#include "lml/odometry.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <vector>

namespace lml {

namespace {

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

double sweep_time(const Vec3& p) { return 0.5 * (-std::atan2(p.y(), p.x()) / M_PI + 1.0); }

Cloud deskew_cloud(const Cloud& cloud, const Vec6& xi_per_sweep, double sign) {
  Cloud out(cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const double s = sign * (sweep_time(cloud[i]) - 0.5);
    out[i] = SE3::exp(s * xi_per_sweep) * cloud[i];
  }
  return out;
}

LidarOdometry::LidarOdometry(const OdometryParams& params)
    : params_(params), map_(params.map_voxel, params.max_points_per_voxel) {}

OdometryFrame LidarOdometry::process(const Cloud& scan, double stamp) {
  const auto t0 = std::chrono::steady_clock::now();
  OdometryFrame out;
  const Cloud filtered = range_filter(scan, params_.min_range, params_.max_range);
  Cloud frame = voxel_downsample(filtered, params_.frame_voxel);
  const double dt = stamp - last_stamp_;
  last_stamp_ = stamp;
  if (initialized_ && params_.deskew && dt > 1e-3) {
    // velocity_ spans one frame interval dt; a sweep lasts scan_period.
    frame = deskew_cloud(frame, velocity_.log() * (params_.scan_period / dt), params_.deskew_sign);
  }

  if (!initialized_) {
    initialized_ = true;
    pose_ = SE3();
    last_keyframe_pose_ = pose_;
    map_.add(frame);
    out.pose = pose_;
    out.is_keyframe = true;
    out.keyframe_cloud = frame;
    out.total_ms = ms_since(t0);
    return out;
  }

  const Cloud source = voxel_downsample(frame, params_.source_voxel);
  std::vector<Mat3> covs;
  if (params_.reg.method == RegistrationMethod::kGicp) {
    covs = estimate_covariances(source, params_.source_voxel * 2.0, params_.covariance_knn);
  }
  const SE3 prediction = pose_ * velocity_;  // constant velocity model
  const auto t_reg = std::chrono::steady_clock::now();
  const RegistrationResult reg = register_scan_to_map(
      source, covs.empty() ? nullptr : &covs, map_, prediction, params_.reg);
  out.register_ms = ms_since(t_reg);

  velocity_ = pose_.inverse() * reg.T;
  pose_ = reg.T;
  out.pose = pose_;
  out.iterations = reg.iterations;
  out.fitness = reg.fitness;
  out.rmse = reg.rmse;

  const SE3 delta = last_keyframe_pose_.inverse() * pose_;
  const double angle_deg = delta.so3().log().norm() * 180.0 / M_PI;
  if (delta.translation().norm() >= params_.keyframe_distance ||
      angle_deg >= params_.keyframe_angle_deg) {
    out.is_keyframe = true;
    out.keyframe_cloud = frame;
    last_keyframe_pose_ = pose_;
    if (params_.scan_to_scan) {
      map_.clear();
    }
    map_.add(transform_cloud(pose_, frame));
    map_.remove_far(pose_.translation(), params_.local_map_radius);
  }
  out.total_ms = ms_since(t0);
  return out;
}

}  // namespace lml
