#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "lml/types.hpp"
#include "lml/voxel_map.hpp"

namespace lml {

enum class RegistrationMethod { kPointToPlane, kGicp };

const char* to_string(RegistrationMethod m);
RegistrationMethod method_from_string(const std::string& s);

struct RegistrationParams {
  RegistrationMethod method = RegistrationMethod::kPointToPlane;
  int max_iterations = 30;
  double max_correspondence_distance = 1.5;  ///< metres, nearest-neighbour gate
  int knn = 5;                               ///< neighbours used for the target plane / covariance
  double min_planarity = 0.05;               ///< point-to-plane: reject non-planar neighbourhoods
  double huber_delta = 0.2;                  ///< metres (GICP converts it to Mahalanobis units)
  double gicp_epsilon = 1e-3;                ///< GICP disc thickness
  double convergence_eps = 1e-4;             ///< stop when |delta xi| falls below this
  double inlier_distance = 0.3;              ///< metres, used for fitness / rmse statistics
};

struct RegistrationResult {
  SE3 T;  ///< target <- source
  int iterations = 0;
  bool converged = false;
  int num_correspondences = 0;
  double fitness = 0.0;  ///< fraction of source points with a neighbour within inlier_distance
  double rmse = 0.0;     ///< RMS nearest-neighbour distance of those inliers
  Mat6 hessian = Mat6::Zero();  ///< Gauss-Newton J^T W J at the solution (tangent order: rho, phi)
};

using Jacobian1x6 = Eigen::Matrix<double, 1, 6>;
using Jacobian3x6 = Eigen::Matrix<double, 3, 6>;

/// Point-to-plane residual r = n^T (T p - q).
/// With the left perturbation T <- exp(xi) T, xi = (rho, phi) in Sophus order, the Jacobian is
/// dr/dxi = n^T [ I  -[T p]_x ].
double point_to_plane_residual(const SE3& T, const Vec3& p, const Vec3& q, const Vec3& n,
                               Jacobian1x6* J);

/// GICP residual r = T p - q with Jacobian dr/dxi = [ I  -[T p]_x ] (same left perturbation).
/// The cost is r^T (C_q + R C_p R^T)^-1 r.
Vec3 gicp_residual(const SE3& T, const Vec3& p, const Vec3& q, Jacobian3x6* J);

/// Scan-to-map registration by Gauss-Newton on SE(3).
/// source: points in the scan frame. source_covs: per-point covariances (only for GICP; may be
/// null for point-to-plane). target: voxel map in the map frame. init: initial map <- scan guess.
RegistrationResult register_scan_to_map(const Cloud& source, const std::vector<Mat3>* source_covs,
                                        const VoxelMap& target, const SE3& init,
                                        const RegistrationParams& params);

/// Alignment from a rough guess (metres off): two coarse passes, then a final pass with `params`.
/// The coarse passes set gates of 8 m and 3 m with Huber deltas of 2 m and 1 m, but VoxelMap::knn
/// only searches the 3x3x3 voxel block around a point, so with 1 m voxels a correspondence is at
/// most ~1-2 m away in every pass. Large offsets are closed over iterations, not in one step;
/// in practice the coarse passes differ from the final one mainly by their wider Huber deltas.
RegistrationResult register_coarse_to_fine(const Cloud& source,
                                           const std::vector<Mat3>* source_covs,
                                           const VoxelMap& target, const SE3& init,
                                           const RegistrationParams& params);

/// Fitness and RMSE of a cloud against a map for a given pose (no optimisation).
/// One point-to-plane correspondence: source point p (scan frame), plane point q and unit normal
/// n (map frame), and the robust (Huber) weight evaluated at the association pose.
struct PlaneCorrespondence {
  Vec3 p;
  Vec3 q;
  Vec3 n;
  double weight = 1.0;
};

/// Point-to-plane data association at pose T (map <- scan), with the same neighbour search,
/// plane fit and planarity test as register_scan_to_map. Used by the tightly coupled LIO, which
/// puts these residuals into its factor graph instead of solving them on their own.
std::vector<PlaneCorrespondence> associate_point_to_plane(const Cloud& source,
                                                          const VoxelMap& target, const SE3& T,
                                                          const RegistrationParams& params);

void evaluate_alignment(const Cloud& source, const VoxelMap& target, const SE3& T,
                        double inlier_distance, double* fitness, double* rmse);

}  // namespace lml
