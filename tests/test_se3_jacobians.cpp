// Analytic Jacobians of the registration residuals are checked against central differences of
// the residual under the same left perturbation T <- exp(xi) T used by the solver.
#include <cmath>
#include <random>

#include <gtest/gtest.h>

#include "lml/registration.hpp"

namespace lml {
namespace {

SE3 random_pose(std::mt19937& rng) {
  std::normal_distribution<double> n(0.0, 1.0);
  Vec6 xi;
  for (int i = 0; i < 6; ++i) {
    xi(i) = n(rng);
  }
  return SE3::exp(xi);
}

Vec3 random_vec(std::mt19937& rng, double scale) {
  std::uniform_real_distribution<double> u(-scale, scale);
  return Vec3(u(rng), u(rng), u(rng));
}

TEST(Se3, ExpLogRoundTrip) {
  std::mt19937 rng(1);
  for (int k = 0; k < 50; ++k) {
    const SE3 T = random_pose(rng);
    const SE3 T2 = SE3::exp(T.log());
    EXPECT_LT((T.matrix() - T2.matrix()).norm(), 1e-9);
  }
}

TEST(Se3, SmallPerturbationActsAsTranslationPlusCross) {
  // exp(xi) p ~ p + rho + phi x p to first order, the identity the Jacobians are built on.
  const Vec3 p(1.0, -2.0, 0.5);
  Vec6 xi;
  xi << 1e-6, -2e-6, 3e-6, 2e-6, 1e-6, -1e-6;
  const Vec3 lhs = SE3::exp(xi) * p;
  const Vec3 rhs = p + xi.head<3>() + xi.tail<3>().cross(p);
  EXPECT_LT((lhs - rhs).norm(), 1e-11);
}

TEST(Se3, HatIsCrossProduct) {
  const Vec3 a(0.3, -1.2, 2.0);
  const Vec3 b(-0.7, 0.4, 1.5);
  EXPECT_LT((SO3::hat(a) * b - a.cross(b)).norm(), 1e-12);
}

TEST(PointToPlaneJacobian, MatchesCentralDifferences) {
  std::mt19937 rng(2);
  const double h = 1e-6;
  for (int k = 0; k < 100; ++k) {
    const SE3 T = random_pose(rng);
    const Vec3 p = random_vec(rng, 20.0);
    const Vec3 q = random_vec(rng, 20.0);
    const Vec3 n = random_vec(rng, 1.0).normalized();
    Jacobian1x6 J;
    point_to_plane_residual(T, p, q, n, &J);
    for (int i = 0; i < 6; ++i) {
      Vec6 d = Vec6::Zero();
      d(i) = h;
      const double rp = point_to_plane_residual(SE3::exp(d) * T, p, q, n, nullptr);
      const double rm = point_to_plane_residual(SE3::exp(-d) * T, p, q, n, nullptr);
      EXPECT_NEAR(J(0, i), (rp - rm) / (2.0 * h), 1e-5) << "column " << i;
    }
  }
}

TEST(GicpJacobian, MatchesCentralDifferences) {
  std::mt19937 rng(3);
  const double h = 1e-6;
  for (int k = 0; k < 100; ++k) {
    const SE3 T = random_pose(rng);
    const Vec3 p = random_vec(rng, 20.0);
    const Vec3 q = random_vec(rng, 20.0);
    Jacobian3x6 J;
    gicp_residual(T, p, q, &J);
    for (int i = 0; i < 6; ++i) {
      Vec6 d = Vec6::Zero();
      d(i) = h;
      const Vec3 rp = gicp_residual(SE3::exp(d) * T, p, q, nullptr);
      const Vec3 rm = gicp_residual(SE3::exp(-d) * T, p, q, nullptr);
      const Vec3 num = (rp - rm) / (2.0 * h);
      EXPECT_LT((J.col(i) - num).norm(), 1e-5) << "column " << i;
    }
  }
}

TEST(PointToPlaneJacobian, ZeroResidualOnPlane) {
  const SE3 T;
  const Vec3 n(0.0, 0.0, 1.0);
  EXPECT_NEAR(point_to_plane_residual(T, Vec3(5.0, -3.0, 2.0), Vec3(0.0, 0.0, 2.0), n, nullptr),
              0.0, 1e-12);
}

}  // namespace
}  // namespace lml
