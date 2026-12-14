#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "lml/relocalization.hpp"
#include "lml/voxel_map.hpp"
#include "synthetic_scene.hpp"

namespace lml {
namespace {

// Map: the town seen from three keyframes 3 m apart along x.
std::vector<MapKeyframe> make_map() {
  std::vector<MapKeyframe> map;
  for (int k = 0; k < 3; ++k) {
    MapKeyframe kf;
    kf.frame_index = k;
    kf.stamp = k;
    kf.pose = SE3(SO3(), Vec3(3.0 * k, 0.0, 0.0));
    kf.cloud = voxel_downsample(
        transform_cloud(kf.pose.inverse(), test::make_town(0.25, 0.01, 20 + k)), 0.5);
    map.push_back(kf);
  }
  return map;
}

TEST(Relocalizer, LocalizesWithoutAnInitialPose) {
  RelocParams p;
  p.min_range = 0.0;
  Relocalizer reloc(make_map(), p);
  Vec6 xi;
  xi << 4.2, 1.1, 0.05, 0.0, 0.0, -2.0;  // ~ -115 deg yaw, between keyframes
  const SE3 T_true = SE3::exp(xi);
  const Cloud scan = transform_cloud(T_true.inverse(), test::make_town(0.25, 0.01, 77));
  const RelocResult r = reloc.localize(scan);
  ASSERT_TRUE(r.accepted);
  const SE3 e = T_true.inverse() * r.T_map_query;
  EXPECT_LT(e.translation().norm(), 0.05);
  EXPECT_LT(e.so3().log().norm() * 180.0 / M_PI, 0.3);
  EXPECT_GE(r.verified, 1);
}

TEST(Relocalizer, RejectsAPlaceThatIsNotInTheMap) {
  RelocParams p;
  p.min_range = 0.0;
  Relocalizer reloc(make_map(), p);
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> xy(-40.0, 40.0);
  Cloud other;
  for (int k = 0; k < 30; ++k) {
    const double cx = xy(rng);
    const double cy = xy(rng);
    for (double z = -1.7; z < 4.0; z += 0.25) {
      for (double a = 0.0; a < 2.0 * M_PI; a += 0.2) {
        other.emplace_back(cx + std::cos(a), cy + std::sin(a), z);
      }
    }
  }
  EXPECT_FALSE(reloc.localize(other).accepted);
}

}  // namespace
}  // namespace lml
