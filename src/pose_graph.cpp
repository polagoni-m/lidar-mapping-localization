#include "lml/pose_graph.hpp"

#include <stdexcept>
#include <vector>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace lml {

namespace {

gtsam::Pose3 to_gtsam(const SE3& T) {
  return gtsam::Pose3(gtsam::Rot3(T.rotationMatrix()), gtsam::Point3(T.translation()));
}

SE3 from_gtsam(const gtsam::Pose3& P) {
  return SE3(SO3::fitToSO3(P.rotation().matrix()), Vec3(P.translation()));
}

gtsam::SharedNoiseModel make_noise(const PoseSigmas& s, bool robust) {
  // GTSAM Pose3 tangent order is (rotation, translation).
  gtsam::Vector6 sig;
  sig << s.rot, s.rot, s.rot, s.trans, s.trans, s.trans;
  auto base = gtsam::noiseModel::Diagonal::Sigmas(sig);
  if (!robust) {
    return base;
  }
  return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(1.0),
                                           base);
}

}  // namespace

struct PoseGraph::Impl {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  std::size_t nodes = 0;
};

PoseGraph::PoseGraph() : impl_(std::make_unique<Impl>()) {}
PoseGraph::~PoseGraph() = default;

void PoseGraph::add_node(int id, const SE3& initial) {
  if (id != static_cast<int>(impl_->nodes)) {
    throw std::invalid_argument("pose graph node ids must be added in order");
  }
  impl_->values.insert(static_cast<gtsam::Key>(id), to_gtsam(initial));
  ++impl_->nodes;
}

void PoseGraph::add_prior(int id, const SE3& pose, const PoseSigmas& sigmas) {
  impl_->graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      static_cast<gtsam::Key>(id), to_gtsam(pose), make_noise(sigmas, false));
}

void PoseGraph::add_between(int i, int j, const SE3& T_ij, const PoseSigmas& sigmas,
                            bool robust) {
  impl_->graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      static_cast<gtsam::Key>(i), static_cast<gtsam::Key>(j), to_gtsam(T_ij),
      make_noise(sigmas, robust));
}

OptimizationReport PoseGraph::optimize(int max_iterations) {
  OptimizationReport rep;
  rep.initial_error = impl_->graph.error(impl_->values);
  gtsam::LevenbergMarquardtParams params;
  params.maxIterations = max_iterations;
  gtsam::LevenbergMarquardtOptimizer opt(impl_->graph, impl_->values, params);
  impl_->values = opt.optimize();
  rep.final_error = impl_->graph.error(impl_->values);
  rep.iterations = static_cast<int>(opt.iterations());
  return rep;
}

std::size_t PoseGraph::num_nodes() const { return impl_->nodes; }
std::size_t PoseGraph::num_factors() const { return impl_->graph.size(); }

SE3 PoseGraph::pose(int id) const {
  return from_gtsam(impl_->values.at<gtsam::Pose3>(static_cast<gtsam::Key>(id)));
}

std::vector<SE3> PoseGraph::poses() const {
  std::vector<SE3> out;
  out.reserve(impl_->nodes);
  for (std::size_t i = 0; i < impl_->nodes; ++i) {
    out.push_back(pose(static_cast<int>(i)));
  }
  return out;
}

}  // namespace lml
