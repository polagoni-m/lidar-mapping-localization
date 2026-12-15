#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "lml/voxel_map.hpp"

namespace lml {
namespace {

TEST(VoxelDownsample, OnePointPerVoxel) {
  Cloud c;
  for (int i = 0; i < 10; ++i) {
    c.emplace_back(0.01 * i, 0.0, 0.0);  // all inside voxel (0,0,0) at 0.5 m
  }
  c.emplace_back(0.6, 0.0, 0.0);
  c.emplace_back(-0.1, 0.0, 0.0);  // negative coordinates go to voxel -1
  const Cloud d = voxel_downsample(c, 0.5);
  EXPECT_EQ(d.size(), 3u);
  EXPECT_DOUBLE_EQ(d.front().x(), 0.0);  // the first point is kept
}

TEST(VoxelMap, CapsPointsPerVoxel) {
  VoxelMap m(1.0, 3);
  Cloud c(10, Vec3(0.5, 0.5, 0.5));
  m.add(c);
  EXPECT_EQ(m.num_voxels(), 1u);
  EXPECT_EQ(m.num_points(), 3u);
}

TEST(VoxelMap, KnnFindsNeighboursAcrossVoxelBorders) {
  VoxelMap m(1.0, 10);
  m.add({Vec3(0.95, 0.0, 0.0), Vec3(1.05, 0.0, 0.0), Vec3(1.5, 0.0, 0.0), Vec3(5.0, 0.0, 0.0)});
  std::vector<Vec3> nn;
  ASSERT_EQ(m.knn(Vec3(1.0, 0.0, 0.0), 2, 1.0, &nn), 2);
  EXPECT_NEAR((nn[0] - Vec3(1.0, 0.0, 0.0)).norm(), 0.05, 1e-12);
  EXPECT_NEAR((nn[1] - Vec3(1.0, 0.0, 0.0)).norm(), 0.05, 1e-12);
  EXPECT_EQ(m.knn(Vec3(1.0, 0.0, 0.0), 10, 0.2, &nn), 2);  // distance gate
  EXPECT_TRUE(std::isinf(m.nearest_distance(Vec3(100.0, 0.0, 0.0))));
}

TEST(VoxelMap, KnnReachIsTheNeighbouringVoxelBlock) {
  // Documents the search limit: a gate wider than the 3x3x3 block does not find farther points.
  VoxelMap m(1.0, 10);
  m.add({Vec3(3.5, 0.2, 0.2)});
  std::vector<Vec3> nn;
  EXPECT_EQ(m.knn(Vec3(0.0, 0.2, 0.2), 1, 8.0, &nn), 0);
  EXPECT_EQ(m.knn(Vec3(2.5, 0.2, 0.2), 1, 8.0, &nn), 1);
}

TEST(VoxelMap, RemoveFar) {
  VoxelMap m(1.0, 10);
  m.add({Vec3(0.5, 0.5, 0.5), Vec3(50.5, 0.5, 0.5)});
  m.remove_far(Vec3::Zero(), 10.0);
  EXPECT_EQ(m.num_points(), 1u);
}

TEST(LocalGeometry, PlaneNormalAndPlanarity) {
  std::vector<Vec3> pts;
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 5; ++j) {
      pts.emplace_back(0.1 * i, 0.1 * j, 2.0);
    }
  }
  const LocalGeometry g = fit_local_geometry(pts);
  ASSERT_TRUE(g.valid);
  EXPECT_NEAR(std::abs(g.normal.z()), 1.0, 1e-9);
  EXPECT_GT(g.planarity, 0.9);
  EXPECT_NEAR(g.mean.z(), 2.0, 1e-12);
}

TEST(LocalGeometry, LineIsNotPlanar) {
  std::vector<Vec3> pts;
  for (int i = 0; i < 6; ++i) {
    pts.emplace_back(0.1 * i, 0.0, 0.0);
  }
  const LocalGeometry g = fit_local_geometry(pts);
  EXPECT_LT(g.planarity, 1e-6);
}

TEST(RegularizeCovariance, ThinDiscAlongNormal) {
  Mat3 cov = Mat3::Zero();
  cov.diagonal() << 4.0, 2.0, 1e-4;  // a plane with normal z
  const Mat3 c = regularize_covariance(cov, 1e-3);
  EXPECT_NEAR(c(2, 2), 1e-3, 1e-9);
  EXPECT_NEAR(c(0, 0), 1.0, 1e-9);
  EXPECT_NEAR(c(1, 1), 1.0, 1e-9);
}

}  // namespace
}  // namespace lml
