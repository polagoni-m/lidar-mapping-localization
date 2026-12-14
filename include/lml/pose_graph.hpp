#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include "lml/types.hpp"

namespace lml {

/// Standard deviations of a relative pose measurement (radians and metres).
struct PoseSigmas {
  double rot = 0.01;
  double trans = 0.05;
};

struct OptimizationReport {
  double initial_error = 0.0;
  double final_error = 0.0;
  int iterations = 0;
};

/// Thin wrapper around a GTSAM factor graph of Pose3 nodes with BetweenFactor edges and
/// Levenberg-Marquardt. GTSAM types stay inside pose_graph.cpp.
class PoseGraph {
 public:
  PoseGraph();
  ~PoseGraph();
  PoseGraph(const PoseGraph&) = delete;
  PoseGraph& operator=(const PoseGraph&) = delete;

  /// Adds node id with an initial estimate. Ids must be 0..N-1 and added in order.
  void add_node(int id, const SE3& initial);
  void add_prior(int id, const SE3& pose, const PoseSigmas& sigmas);
  /// Relative measurement T_ij = T_i^-1 T_j. robust=true wraps the noise in a Cauchy kernel.
  void add_between(int i, int j, const SE3& T_ij, const PoseSigmas& sigmas, bool robust);

  OptimizationReport optimize(int max_iterations = 100);

  std::size_t num_nodes() const;
  std::size_t num_factors() const;
  SE3 pose(int id) const;
  std::vector<SE3> poses() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lml
