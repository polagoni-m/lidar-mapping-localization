#include <cmath>
#include <random>

#include <gtest/gtest.h>

#include "lml/scan_context.hpp"
#include "synthetic_scene.hpp"

namespace lml {
namespace {

Cloud random_structures(unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> xy(-60.0, 60.0);
  std::uniform_real_distribution<double> h(0.0, 8.0);
  Cloud c;
  for (int k = 0; k < 40; ++k) {
    const double cx = xy(rng);
    const double cy = xy(rng);
    const double top = h(rng);
    for (double z = -1.7; z < top; z += 0.3) {
      for (double a = 0.0; a < 2 * M_PI; a += 0.3) {
        c.emplace_back(cx + std::cos(a), cy + std::sin(a), z);
      }
    }
  }
  return c;
}

TEST(ScanContext, ShapeAndRingKey) {
  ScanContextParams p;
  const ScanContext sc = make_scan_context(random_structures(1), p);
  EXPECT_EQ(sc.rows(), p.rings);
  EXPECT_EQ(sc.cols(), p.sectors);
  const auto k = ring_key(sc);
  EXPECT_EQ(k.size(), p.rings);
  EXPECT_GE(k.minCoeff(), 0.0);
  EXPECT_LE(k.maxCoeff(), 1.0);
}

TEST(ScanContext, RecoversYawOfARotatedScan) {
  ScanContextParams p;
  const Cloud scene = random_structures(2);
  const ScanContext ref = make_scan_context(scene, p);
  for (double yaw_deg : {-150.0, -42.0, 30.0, 96.0}) {
    const double yaw = yaw_deg * M_PI / 180.0;
    // The query sensor is rotated by yaw: it sees R_z(yaw)^-1 p.
    const Cloud query = transform_cloud(SE3(SO3::rotZ(yaw), Vec3::Zero()).inverse(), scene);
    const auto [d, shift] = scan_context_distance(make_scan_context(query, p), ref);
    EXPECT_LT(d, 0.1) << yaw_deg;
    const double est = shift_to_yaw(shift, p.sectors);
    const double err = std::remainder(est - yaw, 2.0 * M_PI);
    EXPECT_LT(std::abs(err), 2.0 * M_PI / p.sectors) << yaw_deg;
    // The ring key is rotation invariant (up to sector discretisation).
    EXPECT_LT((ring_key(make_scan_context(query, p)) - ring_key(ref)).norm(), 0.1);
  }
}

TEST(ScanContext, DifferentPlacesAreFartherApart) {
  ScanContextParams p;
  const ScanContext a = make_scan_context(random_structures(3), p);
  const ScanContext b = make_scan_context(random_structures(4), p);
  const ScanContext a2 =
      make_scan_context(transform_cloud(SE3(SO3(), Vec3(0.5, 0.3, 0.0)), random_structures(3)), p);
  EXPECT_LT(scan_context_distance(a, a2).first, scan_context_distance(a, b).first);
}

TEST(ScanContext, ShiftToYawWraps) {
  EXPECT_NEAR(shift_to_yaw(0, 60), 0.0, 1e-12);
  EXPECT_NEAR(shift_to_yaw(15, 60), M_PI / 2, 1e-12);
  EXPECT_NEAR(shift_to_yaw(45, 60), -M_PI / 2, 1e-12);
}

}  // namespace
}  // namespace lml
