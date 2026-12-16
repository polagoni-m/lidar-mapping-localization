#include "lml/registration.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>

namespace lml {

const char* to_string(RegistrationMethod m) {
  return m == RegistrationMethod::kGicp ? "gicp" : "point_to_plane";
}

RegistrationMethod method_from_string(const std::string& s) {
  if (s == "gicp") {
    return RegistrationMethod::kGicp;
  }
  if (s == "point_to_plane" || s == "p2pl") {
    return RegistrationMethod::kPointToPlane;
  }
  throw std::invalid_argument("unknown registration method: " + s);
}

double point_to_plane_residual(const SE3& T, const Vec3& p, const Vec3& q, const Vec3& n,
                               Jacobian1x6* J) {
  const Vec3 x = T * p;
  if (J != nullptr) {
    J->block<1, 3>(0, 0) = n.transpose();
    J->block<1, 3>(0, 3) = -n.transpose() * SO3::hat(x);
  }
  return n.dot(x - q);
}

Vec3 gicp_residual(const SE3& T, const Vec3& p, const Vec3& q, Jacobian3x6* J) {
  const Vec3 x = T * p;
  if (J != nullptr) {
    J->block<3, 3>(0, 0).setIdentity();
    J->block<3, 3>(0, 3) = -SO3::hat(x);
  }
  return x - q;
}

namespace {

double huber_weight(double r, double delta) {
  const double a = std::abs(r);
  return a <= delta ? 1.0 : delta / a;
}

}  // namespace

void evaluate_alignment(const Cloud& source, const VoxelMap& target, const SE3& T,
                        double inlier_distance, double* fitness, double* rmse) {
  std::size_t inliers = 0;
  double sum_sq = 0.0;
#pragma omp parallel
  {
    std::vector<Vec3> nn;
    std::size_t local_in = 0;
    double local_sq = 0.0;
#pragma omp for schedule(static)
    for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(source.size()); ++i) {
      const Vec3 x = T * source[static_cast<std::size_t>(i)];
      if (target.knn(x, 1, inlier_distance, &nn) == 1) {
        ++local_in;
        local_sq += (nn.front() - x).squaredNorm();
      }
    }
#pragma omp critical
    {
      inliers += local_in;
      sum_sq += local_sq;
    }
  }
  *fitness = source.empty() ? 0.0 : static_cast<double>(inliers) / source.size();
  *rmse = inliers == 0 ? 0.0 : std::sqrt(sum_sq / static_cast<double>(inliers));
}

std::vector<PlaneCorrespondence> associate_point_to_plane(const Cloud& source,
                                                          const VoxelMap& target, const SE3& T,
                                                          const RegistrationParams& params) {
  std::vector<PlaneCorrespondence> out;
#pragma omp parallel
  {
    std::vector<PlaneCorrespondence> local;
    std::vector<Vec3> nn;
#pragma omp for schedule(static) nowait
    for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(source.size()); ++i) {
      const Vec3& p = source[static_cast<std::size_t>(i)];
      const Vec3 x = T * p;
      if (target.knn(x, params.knn, params.max_correspondence_distance, &nn) < 3) {
        continue;
      }
      const LocalGeometry g = fit_local_geometry(nn);
      if (!g.valid || g.planarity < params.min_planarity) {
        continue;
      }
      const double r = g.normal.dot(x - g.mean);
      local.push_back({p, g.mean, g.normal, huber_weight(r, params.huber_delta)});
    }
#pragma omp critical
    out.insert(out.end(), local.begin(), local.end());
  }
  // The thread interleaving above is not deterministic; a fixed order keeps runs repeatable.
  std::sort(out.begin(), out.end(), [](const PlaneCorrespondence& a, const PlaneCorrespondence& b) {
    return std::lexicographical_compare(a.p.data(), a.p.data() + 3, b.p.data(), b.p.data() + 3);
  });
  return out;
}

RegistrationResult register_scan_to_map(const Cloud& source, const std::vector<Mat3>* source_covs,
                                        const VoxelMap& target, const SE3& init,
                                        const RegistrationParams& params) {
  const bool gicp = params.method == RegistrationMethod::kGicp;
  if (gicp && (source_covs == nullptr || source_covs->size() != source.size())) {
    throw std::invalid_argument("GICP needs one covariance per source point");
  }
  // The Huber threshold is given in metres. For GICP the residual is whitened by a covariance
  // whose normal direction has variance ~2*eps, so the threshold is scaled accordingly.
  const double delta =
      gicp ? params.huber_delta / std::sqrt(2.0 * params.gicp_epsilon) : params.huber_delta;

  RegistrationResult res;
  res.T = init;
  for (int iter = 0; iter < params.max_iterations; ++iter) {
    Mat6 H = Mat6::Zero();
    Vec6 b = Vec6::Zero();
    int count = 0;
    const Mat3 R = res.T.rotationMatrix();
#pragma omp parallel
    {
      Mat6 H_l = Mat6::Zero();
      Vec6 b_l = Vec6::Zero();
      int count_l = 0;
      std::vector<Vec3> nn;
#pragma omp for schedule(static)
      for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(source.size()); ++i) {
        const auto idx = static_cast<std::size_t>(i);
        const Vec3& p = source[idx];
        const Vec3 x = res.T * p;
        if (target.knn(x, params.knn, params.max_correspondence_distance, &nn) < 3) {
          continue;
        }
        const LocalGeometry g = fit_local_geometry(nn);
        if (!g.valid) {
          continue;
        }
        if (gicp) {
          Jacobian3x6 J;
          const Vec3 r = gicp_residual(res.T, p, nn.front(), &J);
          const Mat3 C = regularize_covariance(g.cov, params.gicp_epsilon) +
                         R * (*source_covs)[idx] * R.transpose();
          const Mat3 W = C.inverse();
          const double m = std::sqrt(r.dot(W * r));
          const double w = huber_weight(m, delta);
          H_l.noalias() += w * J.transpose() * W * J;
          b_l.noalias() += w * J.transpose() * W * r;
        } else {
          if (g.planarity < params.min_planarity) {
            continue;
          }
          Jacobian1x6 J;
          const double r = point_to_plane_residual(res.T, p, g.mean, g.normal, &J);
          const double w = huber_weight(r, delta);
          H_l.noalias() += w * J.transpose() * J;
          b_l.noalias() += w * J.transpose() * r;
        }
        ++count_l;
      }
#pragma omp critical
      {
        H += H_l;
        b += b_l;
        count += count_l;
      }
    }
    res.num_correspondences = count;
    res.iterations = iter + 1;
    res.hessian = H;
    if (count < 6) {
      break;
    }
    const Vec6 dx = -H.ldlt().solve(b);
    if (!dx.allFinite()) {
      break;
    }
    res.T = SE3::exp(dx) * res.T;  // left (map-frame) update
    if (dx.norm() < params.convergence_eps) {
      res.converged = true;
      break;
    }
  }
  evaluate_alignment(source, target, res.T, params.inlier_distance, &res.fitness, &res.rmse);
  return res;
}

RegistrationResult register_coarse_to_fine(const Cloud& source,
                                           const std::vector<Mat3>* source_covs,
                                           const VoxelMap& target, const SE3& init,
                                           const RegistrationParams& params) {
  SE3 T = init;
  for (const auto& [gate, delta] : {std::pair<double, double>{8.0, 2.0}, {3.0, 1.0}}) {
    RegistrationParams coarse = params;
    coarse.max_correspondence_distance = gate;
    coarse.huber_delta = delta;
    coarse.max_iterations = 15;
    T = register_scan_to_map(source, source_covs, target, T, coarse).T;
  }
  return register_scan_to_map(source, source_covs, target, T, params);
}

}  // namespace lml
