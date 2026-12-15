#include "lml/imu_calib.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/SVD>

namespace lml {

HandEyeResult solve_hand_eye_rotation(const std::vector<SO3>& A, const std::vector<SO3>& B) {
  HandEyeResult r;
  Mat3 M = Mat3::Zero();
  for (std::size_t i = 0; i < A.size(); ++i) {
    M += A[i].log() * B[i].log().transpose();
  }
  Eigen::JacobiSVD<Mat3> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3 D = Mat3::Identity();
  D(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0 ? -1.0 : 1.0;
  r.R = SO3::fitToSO3(svd.matrixU() * D * svd.matrixV().transpose());
  r.rot_singular_values = svd.singularValues();
  r.pairs = static_cast<int>(A.size());
  double sq = 0.0;
  for (std::size_t i = 0; i < A.size(); ++i) {
    const Vec3 e = A[i].log() - r.R * B[i].log();
    sq += e.squaredNorm();
  }
  r.rot_residual_rms_deg = A.empty() ? 0.0 : std::sqrt(sq / A.size()) * 180.0 / M_PI;
  return r;
}

HandEyeResult solve_hand_eye(const std::vector<MotionPair>& pairs, double min_sv) {
  std::vector<SO3> A;
  std::vector<SO3> B;
  for (const auto& p : pairs) {
    A.push_back(p.A.so3());
    B.push_back(p.B.so3());
  }
  HandEyeResult r = solve_hand_eye_rotation(A, B);
  const auto n = static_cast<Eigen::Index>(pairs.size());
  Eigen::MatrixXd C(3 * n, 3);
  Eigen::VectorXd d(3 * n);
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto& p = pairs[static_cast<std::size_t>(i)];
    C.block<3, 3>(3 * i, 0) = p.A.rotationMatrix() - Mat3::Identity();
    d.segment<3>(3 * i) = r.R * p.B.translation() - p.A.translation();
  }
  if (n > 0) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(C, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Vec3 s = svd.singularValues();
    r.trans_singular_values = s;
    r.trans_weak_direction = svd.matrixV().col(2);
    // Truncated pseudo-inverse: unobservable directions stay at zero.
    Vec3 x = Vec3::Zero();
    const Eigen::VectorXd Utd = svd.matrixU().transpose() * d;
    for (int k = 0; k < 3; ++k) {
      if (s(k) > min_sv * s(0)) {
        x += svd.matrixV().col(k) * (Utd(k) / s(k));
      }
    }
    r.t = x;
  }
  return r;
}

namespace {

double interval_cost(const std::vector<double>& lt, const std::vector<double>& lidar_angle,
                     const std::vector<ImuSample>& imu, double tau, int* used) {
  double sum = 0.0;
  int n = 0;
  for (std::size_t k = 1; k < lt.size(); ++k) {
    const double a0 = lt[k - 1] + tau;
    const double a1 = lt[k] + tau;
    if (a0 < imu.front().t || a1 > imu.back().t) {
      continue;
    }
    const double gyro_angle = integrate_gyro(imu, a0, a1).log().norm() * 180.0 / M_PI;
    const double e = gyro_angle - lidar_angle[k];
    sum += e * e;
    ++n;
  }
  if (used != nullptr) {
    *used = n;
  }
  return n == 0 ? std::numeric_limits<double>::infinity() : sum / n;
}

}  // namespace

TimeOffsetResult estimate_time_offset(const std::vector<double>& lidar_t,
                                      const std::vector<SO3>& lidar_R,
                                      const std::vector<ImuSample>& imu, double search_s,
                                      double step_s) {
  TimeOffsetResult r;
  if (lidar_t.size() < 3 || imu.size() < 2) {
    return r;
  }
  std::vector<double> angle(lidar_t.size(), 0.0);
  for (std::size_t k = 1; k < lidar_t.size(); ++k) {
    angle[k] = (lidar_R[k - 1].inverse() * lidar_R[k]).log().norm() * 180.0 / M_PI;
  }
  // The comparison window must not depend on tau, so trim the LiDAR span by search_s.
  std::vector<double> lt;
  std::vector<double> la;
  for (std::size_t k = 0; k < lidar_t.size(); ++k) {
    if (lidar_t[k] - search_s >= imu.front().t && lidar_t[k] + search_s <= imu.back().t) {
      lt.push_back(lidar_t[k]);
      la.push_back(angle[k]);
    }
  }
  if (lt.size() < 3) {
    return r;
  }
  la.front() = 0.0;  // first kept interval would cross a trimmed sample
  const auto steps = static_cast<int>(std::round(search_s / step_s));
  double best = std::numeric_limits<double>::infinity();
  int best_k = 0;
  std::vector<double> costs(2 * static_cast<std::size_t>(steps) + 1);
  for (int k = -steps; k <= steps; ++k) {
    const double c = interval_cost(lt, la, imu, k * step_s, nullptr);
    costs[static_cast<std::size_t>(k + steps)] = c;
    if (c < best) {
      best = c;
      best_k = k;
    }
  }
  // Parabolic refinement around the best grid point.
  double tau = best_k * step_s;
  if (best_k > -steps && best_k < steps) {
    const double cm = costs[static_cast<std::size_t>(best_k + steps - 1)];
    const double c0 = costs[static_cast<std::size_t>(best_k + steps)];
    const double cp = costs[static_cast<std::size_t>(best_k + steps + 1)];
    const double den = cm - 2.0 * c0 + cp;
    if (den > 1e-12) {
      tau += 0.5 * step_s * (cm - cp) / den;
    }
  }
  r.tau = tau;
  r.cost = interval_cost(lt, la, imu, tau, &r.intervals);
  r.cost_at_zero = interval_cost(lt, la, imu, 0.0, nullptr);
  return r;
}

}  // namespace lml
