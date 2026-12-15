#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "lml/calib_check.hpp"

namespace lml {
namespace {

const std::string kFix = LML_FIXTURE_DIR;

TEST(EdgeImage, InverseDistanceTransformMatchesBruteForce) {
  const int w = 23;
  const int h = 17;
  std::mt19937 rng(3);
  std::uniform_int_distribution<int> px(0, 255);
  std::vector<uint8_t> gray(static_cast<std::size_t>(w * h));
  for (auto& g : gray) g = static_cast<uint8_t>(px(rng));
  const double alpha = 1.0 / 3.0;
  const double gamma = 0.9;
  const EdgeImage img = make_edge_image(gray, w, h, alpha, gamma);
  // Brute force G = max_n E_n gamma^chebyshev. E is recomputed from D's definition: D(alpha=1).
  const EdgeImage E = make_edge_image(gray, w, h, 1.0, gamma);
  for (int v = 0; v < h; ++v) {
    for (int u = 0; u < w; ++u) {
      double g = 0.0;
      for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
          const int d = std::max(std::abs(x - u), std::abs(y - v));
          g = std::max(g, E.at(x, y) * std::pow(gamma, d));
        }
      }
      EXPECT_NEAR(img.at(u, v), alpha * E.at(u, v) + (1.0 - alpha) * g, 1e-2) << u << "," << v;
    }
  }
}

TEST(LidarEdges, KeepsTheNearSideOfADepthJump) {
  // One ring sweeping 0..20 deg in front of the sensor: a wall at 10 m with a pole at 5 m.
  std::vector<PointXYZI> scan;
  for (int i = 0; i <= 40; ++i) {
    const double az = (-10.0 + 0.5 * i) * M_PI / 180.0;
    const double r = (i >= 18 && i <= 22) ? 5.0 : 10.0;
    scan.push_back(
        {static_cast<float>(r * std::cos(az)), static_cast<float>(r * std::sin(az)), 0.0f, 0.0f});
  }
  const auto edges = lidar_depth_edges(scan, 0.5, 0.6);
  ASSERT_EQ(edges.size(), 2u);  // first and last pole points
  for (const auto& e : edges) {
    EXPECT_NEAR(e.p.norm(), 5.0, 1e-5);
    EXPECT_NEAR(e.w, std::sqrt(5.0), 1e-5);
  }
}

TEST(LidarEdges, RingChangesAreNotEdges) {
  // Two rings at different ranges, back to back: the azimuth jump separates them.
  std::vector<PointXYZI> scan;
  for (int ring = 0; ring < 2; ++ring) {
    for (int i = 0; i < 20; ++i) {
      const double az = (-5.0 + 0.5 * i) * M_PI / 180.0;
      const double r = ring == 0 ? 20.0 : 8.0;
      scan.push_back(
          {static_cast<float>(r * std::cos(az)), static_cast<float>(r * std::sin(az)), 0.0f, 0.0f});
    }
  }
  EXPECT_TRUE(lidar_depth_edges(scan, 0.5, 0.6).empty());
}

TEST(Projection, PinholeWithFixtureCalibration) {
  const CameraCalib cam = read_camera_calib(kFix + "/calib_cam_to_cam.txt", 2);
  double u = 0.0;
  double v = 0.0;
  // Identity extrinsic: a point on the optical axis at 10 m.
  ASSERT_TRUE(project(cam, SE3(), Vec3(0.0, 0.0, 10.0), &u, &v));
  EXPECT_NEAR(u, (620.0 * 10.0 + 42.0) / (10.0 + 0.003), 1e-9);
  EXPECT_NEAR(v, (187.0 * 10.0 + 0.5) / (10.0 + 0.003), 1e-9);
  EXPECT_FALSE(project(cam, SE3(), Vec3(0.0, 0.0, -10.0), &u, &v));
}

// Synthetic scene: poles at random positions in front of a far wall. The image edge map is
// rendered from the true extrinsic, so the true extrinsic must maximise the score.
struct SyntheticRig {
  CameraCalib cam;
  SE3 T_true;
  std::vector<CalibFrame> frames;
};

SyntheticRig make_rig() {
  SyntheticRig rig;
  rig.cam = read_camera_calib(kFix + "/calib_cam_to_cam.txt", 2);
  // Velodyne x forward, y left, z up -> camera x right, y down, z forward.
  Mat3 R;
  R << 0, -1, 0, 0, 0, -1, 1, 0, 0;
  rig.T_true = SE3(SO3(R), Vec3(0.0, -0.08, -0.27));
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> ux(6.0, 25.0);
  std::uniform_real_distribution<double> uy(-10.0, 10.0);
  for (int f = 0; f < 3; ++f) {
    std::vector<PointXYZI> scan;
    struct Pole {
      double x, y;
    };
    std::vector<Pole> poles;
    for (int k = 0; k < 6; ++k) poles.push_back({ux(rng), uy(rng)});
    for (int ring = 0; ring < 32; ++ring) {
      const double el = (-15.0 + ring * 0.6) * M_PI / 180.0;
      for (int i = 0; i < 600; ++i) {
        const double az = (-45.0 + 0.15 * i) * M_PI / 180.0;
        double r = 40.0 / std::cos(az);  // far wall at x = 40
        for (const auto& p : poles) {
          // Ray-circle intersection with a 0.3 m pole.
          const double dx = std::cos(az);
          const double dy = std::sin(az);
          const double b = dx * p.x + dy * p.y;
          const double c = p.x * p.x + p.y * p.y - 0.09;
          const double disc = b * b - c;
          if (disc > 0.0 && b - std::sqrt(disc) > 0.0) r = std::min(r, b - std::sqrt(disc));
        }
        const double rh = r * std::cos(el);
        scan.push_back({static_cast<float>(rh * std::cos(az)),
                        static_cast<float>(rh * std::sin(az)), static_cast<float>(r * std::sin(el)),
                        0.0f});
      }
    }
    std::vector<LidarEdgePoint> pts = lidar_depth_edges(scan, 0.5, 0.6);
    std::vector<uint8_t> gray(static_cast<std::size_t>(rig.cam.width * rig.cam.height), 40);
    for (const auto& e : pts) {
      double u = 0.0;
      double v = 0.0;
      if (project(rig.cam, rig.T_true, e.p, &u, &v)) {
        gray[static_cast<std::size_t>(std::lround(v)) * rig.cam.width +
             static_cast<std::size_t>(std::lround(u))] = 255;
      }
    }
    rig.frames.push_back(make_calib_frame(gray, rig.cam.width, rig.cam.height, std::move(pts)));
  }
  return rig;
}

TEST(CalibCheck, TrueExtrinsicIsALocalMaximum) {
  const SyntheticRig rig = make_rig();
  ASSERT_GT(rig.frames[0].points.size(), 50u);
  CalibCheckParams p;
  const double F = fraction_worse_neighbours(rig.frames, rig.cam, rig.T_true, p);
  EXPECT_GT(F, 0.95);
  Vec6 d = Vec6::Zero();
  d(4) = 1.0 * M_PI / 180.0;  // 1 deg about the camera y axis (yaw-like)
  const SE3 T_bad = SE3::exp(d) * rig.T_true;
  EXPECT_LT(alignment_score(rig.frames, rig.cam, T_bad),
            alignment_score(rig.frames, rig.cam, rig.T_true));
  EXPECT_LT(fraction_worse_neighbours(rig.frames, rig.cam, T_bad, p), 0.9);
}

void expect_recovers_yaw(double injected_deg, bool coarse_stage) {
  const SyntheticRig rig = make_rig();
  Vec6 d = Vec6::Zero();
  // The synthetic scene only has vertical pole silhouettes (ring-wise depth jumps), which pin
  // down horizontal image motion: rotation about the camera y axis is observable, pitch is not.
  d(4) = injected_deg * M_PI / 180.0;
  const SE3 T_bad = SE3::exp(d) * rig.T_true;
  CalibCheckParams p;
  p.refine_coarse_stage = coarse_stage;
  int evals = 0;
  const SE3 T_ref = refine_extrinsic(rig.frames, rig.cam, T_bad, p, &evals);
  const Vec3 resid_deg = (T_ref * rig.T_true.inverse()).so3().log() * 180.0 / M_PI;
  // Pitch (camera x) only moves points along the vertical silhouettes, so it is not asserted.
  EXPECT_LT(std::abs(resid_deg.y()), 0.3);
  EXPECT_LT(std::abs(resid_deg.z()), 0.5);
  EXPECT_GT(evals, 10);
}

TEST(CalibCheck, SharpStageUndoesASmallRotationError) { expect_recovers_yaw(0.5, false); }

TEST(CalibCheck, CoarseStageWidensTheBasin) { expect_recovers_yaw(1.5, true); }

}  // namespace
}  // namespace lml
