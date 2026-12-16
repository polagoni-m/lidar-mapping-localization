#pragma once

#include <vector>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include "lml/registration.hpp"
#include "lml/types.hpp"

namespace lml {

/// All point-to-plane residuals of one LiDAR scan as a single GTSAM factor on the IMU pose
/// X = T_nav_imu of that scan. For correspondence i (source point p_i in the LiDAR frame, plane
/// point q_i and normal n_i in the navigation/map frame, Huber weight w_i):
///
///   e_i(X) = sqrt(w_i) / sigma * n_i^T (X * T_imu_velo * p_i - q_i)
///
/// With GTSAM's right perturbation X Exp([w; v]) and s = T_imu_velo * p_i the Jacobian row is
///   de_i / d[w; v] = sqrt(w_i) / sigma * n_i^T R [ -[s]x   I ].
/// The correspondences and weights are fixed for the lifetime of the factor; the LIO replaces
/// the factor whenever it re-associates (iterated, like an ICP outer loop inside the smoother).
class PointToPlaneFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
 public:
  PointToPlaneFactor(gtsam::Key key, const std::vector<PlaneCorrespondence>& corr,
                     const SE3& T_imu_velo, double sigma);

  gtsam::Vector evaluateError(const gtsam::Pose3& X,
                              boost::optional<gtsam::Matrix&> H = boost::none) const override;

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return boost::make_shared<PointToPlaneFactor>(*this);
  }

  std::size_t size_residuals() const { return s_.size(); }

 private:
  std::vector<Vec3> s_;  ///< T_imu_velo * p_i (IMU frame)
  std::vector<Vec3> q_;
  std::vector<Vec3> n_;
  std::vector<double> scale_;  ///< sqrt(w_i) / sigma
};

}  // namespace lml
