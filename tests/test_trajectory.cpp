#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include <gtest/gtest.h>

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
