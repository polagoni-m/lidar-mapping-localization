#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "lml/kitti_io.hpp"
#include "lml/odometry.hpp"
#include "lml/trajectory.hpp"

namespace lml {
namespace {

TEST(Trajectory, TumRoundTrip) {
  const auto path = (std::filesystem::temp_directory_path() / "lml_traj.tum").string();
  Vec6 xi;
  xi << 1.0, 2.0, 3.0, 0.1, -0.2, 0.3;
  const std::vector<StampedPose> in = {{0.0, SE3()}, {0.1, SE3::exp(xi)}};
  write_tum(path, in);
  const auto out = read_tum(path);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_NEAR(out[1].t, 0.1, 1e-9);
  EXPECT_LT((out[1].T.matrix() - in[1].T.matrix()).norm(), 1e-8);
  std::filesystem::remove(path);
}

TEST(Trajectory, LidarPosesFromImuStartAtIdentity) {
  Vec6 a;
  a << 10.0, -3.0, 1.0, 0.0, 0.0, 0.4;
  Vec6 b;
  b << 15.0, -1.0, 1.2, 0.01, 0.0, 0.6;
  Vec6 c;
  c << -0.8, 0.3, -0.8, 0.002, -0.015, 0.0007;
  const SE3 T_velo_imu = SE3::exp(c);
  const auto poses = lidar_poses_from_imu({SE3::exp(a), SE3::exp(b)}, T_velo_imu);
  EXPECT_LT(poses[0].log().norm(), 1e-12);
  // The relative LiDAR motion is the IMU motion conjugated by the extrinsic.
  const SE3 rel_imu = SE3::exp(a).inverse() * SE3::exp(b);
  const SE3 expected = T_velo_imu * rel_imu * T_velo_imu.inverse();
  EXPECT_LT((poses[1].matrix() - expected.matrix()).norm(), 1e-9);
}

TEST(Trajectory, PathLength) {
  std::vector<SE3> p = {SE3(), SE3(SO3(), Vec3(3.0, 0.0, 0.0)), SE3(SO3(), Vec3(3.0, 4.0, 0.0))};
  EXPECT_NEAR(path_length(p), 7.0, 1e-12);
}

TEST(Deskew, SweepTimeCoversZeroToOne) {
  EXPECT_NEAR(sweep_time(Vec3(-1.0, 1e-9, 0.0)), 0.0, 1e-6);  // behind, just left
  EXPECT_NEAR(sweep_time(Vec3(1.0, 0.0, 0.0)), 0.5, 1e-12);   // straight ahead = mid sweep
  EXPECT_NEAR(sweep_time(Vec3(-1.0, -1e-9, 0.0)), 1.0, 1e-6);
}

TEST(Deskew, ZeroMotionIsIdentity) {
  const Cloud c = {Vec3(1.0, 2.0, 3.0), Vec3(-4.0, 1.0, 0.0)};
  const Cloud d = deskew_cloud(c, Vec6::Zero());
  for (std::size_t i = 0; i < c.size(); ++i) {
    EXPECT_LT((c[i] - d[i]).norm(), 1e-12);
  }
}

TEST(FrameSelection, ParsesWindows) {
  const auto w = parse_windows("6:7,16:18.5");
  ASSERT_EQ(w.size(), 2u);
  EXPECT_DOUBLE_EQ(w[1].first, 16.0);
  EXPECT_DOUBLE_EQ(w[1].second, 18.5);
  EXPECT_TRUE(parse_windows("").empty());
  EXPECT_THROW(parse_windows("3"), std::invalid_argument);
}

TEST(FrameSelection, StrideDropsAndKeepHead) {
  // 40 empty scans at 5 Hz (every 2nd frame index, like the on-disk drives), no OXTS.
  namespace fs = std::filesystem;
  const fs::path root = fs::temp_directory_path() / "lml_sel_drive";
  fs::remove_all(root);
  fs::create_directories(root / "velodyne_points" / "data");
  std::ofstream ts(root / "velodyne_points" / "timestamps.txt");
  for (int f = 0; f < 80; ++f) {
    char line[64];
    std::snprintf(line, sizeof(line), "2011-09-26 13:00:%02d.%06d000\n", 10 + f / 10,
                  (f % 10) * 100000);
    ts << line;
    if (f % 2 == 0) {
      std::ofstream((root / "velodyne_points" / "data" / (frame_stem(f) + ".bin")).string());
    }
  }
  ts.close();
  FrameSelection sel;
  sel.stride = 2;
  sel.drop = {{4.0, 5.0}};
  sel.keep_head_s = 2.0;
  const Drive d = load_drive(root.string(), "", "", 0, sel);
  // Head [0, 2) s: all 10 scans. Then every 2nd on-disk scan except [4, 5) s.
  std::vector<int> expected;
  for (int i = 0; i < 40; ++i) {
    const double t = 0.2 * i;
    if (t < 2.0 - 1e-9 || (i % 2 == 0 && !(t >= 4.0 - 1e-9 && t < 5.0 - 1e-9))) {
      expected.push_back(2 * i);
    }
  }
  EXPECT_EQ(d.frames, expected);
  EXPECT_DOUBLE_EQ(d.stamps.front(), 0.0);
  fs::remove_all(root);
}

TEST(Deskew, MovesPointsByTheirShareOfTheSweep) {
  Vec6 xi = Vec6::Zero();
  xi(0) = 1.0;  // 1 m forward per sweep
  // A point at sweep time 0.75 (azimuth -90 deg) moves forward by 0.25 m.
  const Cloud d = deskew_cloud({Vec3(0.0, -10.0, 0.0)}, xi);
  EXPECT_NEAR(d[0].x(), 0.25, 1e-9);
  EXPECT_NEAR(d[0].y(), -10.0, 1e-9);
}

}  // namespace
}  // namespace lml
