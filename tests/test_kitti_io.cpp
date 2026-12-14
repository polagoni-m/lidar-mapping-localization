#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "lml/kitti_io.hpp"

namespace lml {
namespace {

const std::string kFix = LML_FIXTURE_DIR;

TEST(KittiIo, VelodyneBinRoundTrip) {
  const auto dir = std::filesystem::temp_directory_path() / "lml_test_velo";
  std::filesystem::create_directories(dir);
  const std::vector<PointXYZI> pts = {{1.f, 2.f, 3.f, 0.5f}, {10.f, 0.f, -1.f, 0.1f}};
  const auto path = (dir / (frame_stem(4) + ".bin")).string();
  {
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(pts.data()),
              static_cast<std::streamsize>(pts.size() * sizeof(PointXYZI)));
  }
  const auto back = read_velodyne_bin(path);
  ASSERT_EQ(back.size(), 2u);
  EXPECT_FLOAT_EQ(back[1].x, 10.f);
  EXPECT_FLOAT_EQ(back[0].intensity, 0.5f);
  EXPECT_EQ(list_frames(dir.string()), std::vector<int>{4});
  const Cloud c = to_cloud(back, 0.0, 5.0);  // range filter drops the 10 m point
  EXPECT_EQ(c.size(), 1u);
  std::filesystem::remove_all(dir);
}

TEST(KittiIo, FrameStem) { EXPECT_EQ(frame_stem(42), "0000000042"); }

TEST(KittiIo, RigidCalib) {
  const SE3 T = read_rigid_calib(kFix + "/calib_rigid.txt");
  EXPECT_NEAR(T.translation().x(), 0.1, 1e-12);
  // R maps x -> z: R * (1,0,0) = (0,0,1).
  EXPECT_LT((T.so3() * Vec3::UnitX() - Vec3::UnitZ()).norm(), 1e-9);
}

TEST(KittiIo, CameraCalib) {
  const CameraCalib c = read_camera_calib(kFix + "/calib_cam_to_cam.txt", 2);
  EXPECT_EQ(c.width, 1240);
  EXPECT_EQ(c.height, 375);
  EXPECT_DOUBLE_EQ(c.P_rect(0, 3), 42.0);
  EXPECT_TRUE(c.R_rect_00.isIdentity());
}

TEST(KittiIo, TimestampsCrossMidnight) {
  const auto t = read_timestamps(kFix + "/timestamps.txt");
  ASSERT_EQ(t.size(), 3u);
  EXPECT_NEAR(t[1], 0.1, 1e-9);
  EXPECT_NEAR(t[2], 0.35, 1e-9);
}

TEST(KittiIo, OxtsParse) {
  const OxtsPacket p = read_oxts_file(kFix + "/oxts_line.txt");
  EXPECT_DOUBLE_EQ(p.lat, 49.0);
  EXPECT_DOUBLE_EQ(p.yaw, 1.5);
}

TEST(KittiIo, OxtsMercatorScale) {
  // A 1e-5 degree step in latitude is ~1.113 m north at the reference latitude; a step in
  // longitude is shorter by cos(lat).
  OxtsPacket a;
  a.lat = 49.0;
  a.lon = 8.4;
  OxtsPacket b = a;
  b.lat += 1e-5;
  OxtsPacket c = a;
  c.lon += 1e-5;
  c.yaw = M_PI / 2;
  const auto poses = oxts_to_imu_poses({a, b, c});
  const double step = 6378137.0 * 1e-5 * M_PI / 180.0;
  EXPECT_NEAR((poses[1].translation() - poses[0].translation()).y(), step, 1e-3);
  EXPECT_NEAR((poses[2].translation() - poses[0].translation()).x(),
              step * std::cos(49.0 * M_PI / 180.0), 1e-6);
  // yaw = 90 deg rotates the IMU x axis onto the world y axis.
  EXPECT_LT((poses[2].so3() * Vec3::UnitX() - Vec3::UnitY()).norm(), 1e-9);
}

}  // namespace
}  // namespace lml
