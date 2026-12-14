#include <cmath>
#include <filesystem>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "lml/loop_closure.hpp"
#include "lml/map_io.hpp"
#include "lml/odometry.hpp"
#include "synthetic_scene.hpp"

namespace lml {
namespace {

// Randomly placed pillars on no ground: two seeds give two unrelated places.
Cloud pillars(unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> xy(-40.0, 40.0);
  std::uniform_real_distribution<double> h(1.0, 8.0);
  Cloud c;
  for (int k = 0; k < 30; ++k) {
    const double cx = xy(rng);
    const double cy = xy(rng);
    const double top = h(rng);
    for (double z = -1.7; z < top; z += 0.25) {
      for (double a = 0.0; a < 2.0 * M_PI; a += 0.2) {
        c.emplace_back(cx + std::cos(a), cy + std::sin(a), z);
      }
    }
  }
  return c;
}

Keyframe make_kf(int id, double stamp, const Cloud& cloud) {
  Keyframe k;
  k.id = id;
  k.frame_index = id;
  k.stamp = stamp;
  k.cloud = voxel_downsample(cloud, 0.5);
  return k;
}

TEST(LoopDetector, FindsAndVerifiesARevisitWithYawChange) {
  const Cloud town = test::make_town();
  Vec6 xi;
  xi << 0.6, -0.4, 0.0, 0.0, 0.0, 0.5;  // ~29 deg yaw, 0.7 m offset
  const SE3 T_true = SE3::exp(xi);       // match <- query

  LoopParams p;
  p.min_time_gap = 10.0;
  LoopDetector det(p);
  det.add(make_kf(0, 0.0, town));
  // An unrelated place in between.
  det.add(make_kf(1, 5.0, transform_cloud(SE3(SO3(), Vec3(80.0, 0.0, 0.0)), town)));
  det.add(make_kf(2, 60.0, transform_cloud(T_true.inverse(), test::make_town(0.25, 0.01, 99))));
  // Drifted estimates: the query believes it is 5 m away, so only Scan Context can find it.
  const std::vector<SE3> poses = {SE3(), SE3(SO3(), Vec3(200.0, 0.0, 0.0)),
                                  SE3(SO3(), Vec3(5.0, 3.0, 0.0))};
  const auto c = det.detect_latest(poses);
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(c->match, 0);
  EXPECT_EQ(c->query, 2);
  EXPECT_EQ(c->source, "scan_context");
  const SE3 err = T_true.inverse() * c->T_match_query;
  EXPECT_LT(err.translation().norm(), 0.05);
  EXPECT_LT(err.so3().log().norm() * 180.0 / M_PI, 0.3);
}

TEST(LoopDetector, RespectsTheTimeGap) {
  const Cloud town = test::make_town();
  LoopParams p;
  p.min_time_gap = 30.0;
  LoopDetector det(p);
  det.add(make_kf(0, 0.0, town));
  det.add(make_kf(1, 1.0, town));  // same place, but only 1 s later: odometry, not a loop
  EXPECT_FALSE(det.detect_latest({SE3(), SE3()}).has_value());
}

TEST(LoopDetector, RejectsADifferentPlace) {
  LoopParams p;
  p.min_time_gap = 10.0;
  p.radius_search = 0.0;
  LoopDetector det(p);
  det.add(make_kf(0, 0.0, pillars(1)));
  det.add(make_kf(1, 50.0, pillars(2)));
  EXPECT_FALSE(det.detect_latest({SE3(), SE3()}).has_value());
}

TEST(MapIo, RoundTrip) {
  const auto path = (std::filesystem::temp_directory_path() / "lml_map.bin").string();
  std::vector<Keyframe> kfs = {make_kf(0, 0.0, test::make_street_scene()),
                               make_kf(1, 1.5, test::make_town())};
  Vec6 xi;
  xi << 1.0, 2.0, 3.0, 0.1, 0.2, 0.3;
  save_map(path, kfs, {SE3(), SE3::exp(xi)});
  const auto back = load_map(path);
  ASSERT_EQ(back.size(), 2u);
  EXPECT_EQ(back[1].cloud.size(), kfs[1].cloud.size());
  EXPECT_NEAR(back[1].stamp, 1.5, 1e-12);
  EXPECT_LT((back[1].pose.matrix() - SE3::exp(xi).matrix()).norm(), 1e-9);
  EXPECT_LT((back[0].cloud[3] - kfs[0].cloud[3]).norm(), 1e-5);  // float storage
  std::filesystem::remove(path);
}

TEST(Odometry, TracksASyntheticDrive) {
  OdometryParams p;
  p.deskew = false;
  p.min_range = 0.0;
  LidarOdometry odom(p);
  std::vector<SE3> truth;
  for (int i = 0; i < 12; ++i) {
    Vec6 xi = Vec6::Zero();
    xi(0) = 0.8 * i;
    xi(5) = 0.01 * i;
    truth.push_back(SE3::exp(xi));
  }
  for (int i = 0; i < 12; ++i) {
    // Each scan is a fresh noisy sampling of the scene seen from the true pose.
    const Cloud scan = transform_cloud(truth[static_cast<std::size_t>(i)].inverse(),
                                       test::make_town(0.25, 0.01, 100 + static_cast<unsigned>(i)));
    odom.process(scan, 0.1 * i);
  }
  const SE3 err = truth.back().inverse() * odom.pose();
  EXPECT_LT(err.translation().norm(), 0.1);
  EXPECT_LT(err.so3().log().norm() * 180.0 / M_PI, 0.3);
}

}  // namespace
}  // namespace lml
