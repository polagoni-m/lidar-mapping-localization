#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "lml/registration.hpp"
#include "synthetic_scene.hpp"

namespace lml {
namespace {

struct Case {
  RegistrationMethod method;
  const char* name;
};

class RegistrationTest : public ::testing::TestWithParam<Case> {};

TEST_P(RegistrationTest, RecoversKnownTransform) {
  const Cloud scene = test::make_street_scene();
  VoxelMap map(1.0, 20);
  map.add(scene);

  Vec6 xi;
  xi << 0.4, -0.3, 0.1, 0.01, -0.02, 0.06;  // ~3.6 deg yaw, 0.5 m translation
  const SE3 T_true = SE3::exp(xi);
  // The scan sees the scene from the true pose: p_scan = T_true^-1 p_map.
  const Cloud scan = voxel_downsample(
      transform_cloud(T_true.inverse(), test::make_street_scene(0.25, 0.01, 11)), 0.5);

  RegistrationParams params;
  params.method = GetParam().method;
  std::vector<Mat3> covs;
  if (params.method == RegistrationMethod::kGicp) {
    covs = estimate_covariances(scan, 1.0, 10);
  }
  const RegistrationResult r =
      register_scan_to_map(scan, covs.empty() ? nullptr : &covs, map, SE3(), params);
  const SE3 err = T_true.inverse() * r.T;
  EXPECT_LT(err.translation().norm(), 0.03) << GetParam().name;
  EXPECT_LT(err.so3().log().norm() * 180.0 / M_PI, 0.2) << GetParam().name;
  EXPECT_TRUE(r.converged);
  EXPECT_GT(r.fitness, 0.9);
}

INSTANTIATE_TEST_SUITE_P(Methods, RegistrationTest,
                         ::testing::Values(Case{RegistrationMethod::kPointToPlane, "p2pl"},
                                           Case{RegistrationMethod::kGicp, "gicp"}),
                         [](const auto& info) { return std::string(info.param.name); });

TEST(Registration, CoarseToFineRecoversAMultiMetreOffset) {
  // Loop verification and relocalization start from a yaw-only guess with zero translation. The
  // neighbour search only reaches the adjacent voxels, so this checks that the coarse passes
  // still close a multi-metre offset over their iterations.
  const Cloud town = test::make_town();
  VoxelMap map(1.0, 20);
  map.add(town);
  Vec6 xi;
  xi << 6.0, -3.0, 0.0, 0.0, 0.0, 0.08;  // 6.7 m offset, ~4.6 deg yaw
  const SE3 T_true = SE3::exp(xi);
  const Cloud scan =
      voxel_downsample(transform_cloud(T_true.inverse(), test::make_town(0.25, 0.01, 31)), 1.0);
  RegistrationParams params;
  const RegistrationResult r = register_coarse_to_fine(scan, nullptr, map, SE3(), params);
  const SE3 err = T_true.inverse() * r.T;
  EXPECT_LT(err.translation().norm(), 0.05);
  EXPECT_LT(err.so3().log().norm() * 180.0 / M_PI, 0.3);
  EXPECT_GT(r.fitness, 0.6);
}

TEST(Registration, IdentityIsAFixedPoint) {
  const Cloud scene = test::make_street_scene();
  VoxelMap map(1.0, 20);
  map.add(scene);
  RegistrationParams params;
  const RegistrationResult r =
      register_scan_to_map(voxel_downsample(scene, 0.5), nullptr, map, SE3(), params);
  // The scene has 1 cm noise and planes are fitted to 5 neighbours, so the optimum moves by a few
  // millimetres, not more.
  EXPECT_LT(r.T.translation().norm(), 0.01);
  EXPECT_LT(r.T.so3().log().norm() * 180.0 / M_PI, 0.05);
}

TEST(Registration, GicpRequiresCovariances) {
  VoxelMap map(1.0, 20);
  RegistrationParams params;
  params.method = RegistrationMethod::kGicp;
  EXPECT_THROW(register_scan_to_map({Vec3::Zero()}, nullptr, map, SE3(), params),
               std::invalid_argument);
}

TEST(Registration, MethodNames) {
  EXPECT_EQ(method_from_string("gicp"), RegistrationMethod::kGicp);
  EXPECT_EQ(method_from_string("point_to_plane"), RegistrationMethod::kPointToPlane);
  EXPECT_THROW(method_from_string("ndt"), std::invalid_argument);
}

}  // namespace
}  // namespace lml
