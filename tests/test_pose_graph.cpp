#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "lml/pose_graph.hpp"

namespace lml {
namespace {

// A square loop driven 4 x 25 steps with a biased odometry (yaw drift), closed by one loop edge.
struct LoopFixture {
  std::vector<SE3> truth;
  std::vector<SE3> odom;  // integrated noisy odometry
  std::vector<SE3> rel;   // noisy relative measurements
};

LoopFixture make_square() {
  LoopFixture f;
  const int side = 25;
  SE3 T;
  f.truth.push_back(T);
  std::mt19937 rng(5);
  std::normal_distribution<double> n(0.0, 0.01);
  SE3 Todo;
  f.odom.push_back(Todo);
  for (int k = 1; k <= 4 * side; ++k) {
    Vec6 step = Vec6::Zero();
    step(0) = 1.0;
    if (k % side == 0) {
      step(5) = M_PI / 2;
    }
    const SE3 d = SE3::exp(step);
    T = T * d;
    f.truth.push_back(T);
    Vec6 noise;
    noise << n(rng), n(rng), 0.0, 0.0, 0.0, 0.004 + 0.2 * n(rng);  // yaw bias
    const SE3 meas = d * SE3::exp(noise);
    f.rel.push_back(meas);
    Todo = Todo * meas;
    f.odom.push_back(Todo);
  }
  return f;
}

double ate(const std::vector<SE3>& est, const std::vector<SE3>& gt) {
  double s = 0.0;
  for (std::size_t i = 0; i < gt.size(); ++i) {
    s += (est[i].translation() - gt[i].translation()).squaredNorm();
  }
  return std::sqrt(s / static_cast<double>(gt.size()));
}

TEST(PoseGraph, LoopClosureReducesDrift) {
  const LoopFixture f = make_square();
  PoseGraph g;
  for (std::size_t i = 0; i < f.odom.size(); ++i) {
    g.add_node(static_cast<int>(i), f.odom[i]);
  }
  g.add_prior(0, SE3(), PoseSigmas{1e-4, 1e-4});
  for (std::size_t i = 0; i < f.rel.size(); ++i) {
    g.add_between(static_cast<int>(i), static_cast<int>(i + 1), f.rel[i], PoseSigmas{0.01, 0.02},
                  false);
  }
  const double before = ate(f.odom, f.truth);
  const int last = static_cast<int>(f.odom.size()) - 1;
  // The last pose coincides with the first one (after the final 90 deg turn the frame is equal).
  g.add_between(0, last, f.truth.front().inverse() * f.truth.back(), PoseSigmas{0.001, 0.01},
                false);
  EXPECT_EQ(g.num_nodes(), f.odom.size());
  EXPECT_EQ(g.num_factors(), f.rel.size() + 2);
  const OptimizationReport rep = g.optimize();
  EXPECT_LT(rep.final_error, rep.initial_error);
  const double after = ate(g.poses(), f.truth);
  EXPECT_GT(before, 1.0);
  EXPECT_LT(after, 0.3 * before);
}

TEST(PoseGraph, CauchyKernelIgnoresALoopWithAHugeInitialResidual) {
  // The flip side of a robust kernel: with metres of drift, a correct loop starts hundreds of
  // sigmas away and Cauchy weights it almost to zero. This is why verified loops use a Gaussian.
  const LoopFixture f = make_square();
  PoseGraph g;
  for (std::size_t i = 0; i < f.odom.size(); ++i) {
    g.add_node(static_cast<int>(i), f.odom[i]);
  }
  g.add_prior(0, SE3(), PoseSigmas{1e-4, 1e-4});
  for (std::size_t i = 0; i < f.rel.size(); ++i) {
    g.add_between(static_cast<int>(i), static_cast<int>(i + 1), f.rel[i], PoseSigmas{0.01, 0.02},
                  false);
  }
  const int last = static_cast<int>(f.odom.size()) - 1;
  g.add_between(0, last, f.truth.front().inverse() * f.truth.back(), PoseSigmas{0.001, 0.01},
                true);
  g.optimize();
  EXPECT_GT(ate(g.poses(), f.truth), 0.8 * ate(f.odom, f.truth));
}

TEST(PoseGraph, RobustKernelLimitsAWrongLoop) {
  const LoopFixture f = make_square();
  auto build = [&](bool robust) {
    PoseGraph g;
    for (std::size_t i = 0; i < f.truth.size(); ++i) {
      g.add_node(static_cast<int>(i), f.truth[i]);
    }
    g.add_prior(0, SE3(), PoseSigmas{1e-4, 1e-4});
    for (std::size_t i = 0; i + 1 < f.truth.size(); ++i) {
      g.add_between(static_cast<int>(i), static_cast<int>(i + 1),
                    f.truth[i].inverse() * f.truth[i + 1], PoseSigmas{0.01, 0.02}, false);
    }
    // A false loop that claims pose 50 is 10 m away from where it is.
    const SE3 wrong = f.truth[10].inverse() * f.truth[50] * SE3(SO3(), Vec3(10.0, 0.0, 0.0));
    g.add_between(10, 50, wrong, PoseSigmas{0.01, 0.1}, robust);
    g.optimize();
    return ate(g.poses(), f.truth);
  };
  EXPECT_LT(build(true), 0.5 * build(false));
}

TEST(PoseGraph, NodesMustBeAddedInOrder) {
  PoseGraph g;
  EXPECT_THROW(g.add_node(1, SE3()), std::invalid_argument);
}

}  // namespace
}  // namespace lml
