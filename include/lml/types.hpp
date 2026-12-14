#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

namespace lml {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using SE3 = Sophus::SE3d;
using SO3 = Sophus::SO3d;

/// A point cloud is a plain vector of 3D points (Eigen::Vector3d needs no special alignment).
using Cloud = std::vector<Vec3>;

/// Raw KITTI Velodyne point: x, y, z in metres (sensor frame) and reflectance.
struct PointXYZI {
  float x;
  float y;
  float z;
  float intensity;
};

/// Applies a rigid transform to every point of a cloud.
Cloud transform_cloud(const SE3& T, const Cloud& cloud);

}  // namespace lml
