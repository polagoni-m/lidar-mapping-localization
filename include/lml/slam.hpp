#pragma once

#include <vector>

#include "lml/loop_closure.hpp"
#include "lml/odometry.hpp"
#include "lml/pose_graph.hpp"

namespace lml {

struct SlamParams {
  OdometryParams odom;
  LoopParams loop;
  bool enable_loop_closure = true;
  PoseSigmas odom_sigmas{0.005, 0.05};
  PoseSigmas loop_sigmas{0.01, 0.1};
  /// Loops are already verified by ICP, so they use a Gaussian by default. A Cauchy kernel would
  /// also down-weight correct loops whose initial residual is large (several metres of drift).
  bool robust_loops = false;
};

struct SlamStats {
  int frames = 0;
  int keyframes = 0;
  int loops_accepted = 0;
  int optimizations = 0;
  double odom_ms_total = 0.0;
  double loop_ms_total = 0.0;
  double graph_ms_total = 0.0;
  std::vector<double> frame_ms;  ///< odometry time per frame
};

/// Odometry front end + Scan Context / radius loop closure + GTSAM pose graph back end.
class Slam {
 public:
  explicit Slam(const SlamParams& params);

  /// Processes the scan of frame `frame_index` taken at `stamp`.
  void process(int frame_index, double stamp, const Cloud& scan);

  /// Odometry pose of every processed frame.
  const std::vector<SE3>& odometry_poses() const { return odom_poses_; }
  /// Poses after the pose graph: each frame follows its latest keyframe's optimised pose.
  std::vector<SE3> optimized_poses() const;
  std::vector<SE3> keyframe_poses() const { return graph_.poses(); }
  const std::vector<LoopCandidate>& loops() const { return loops_; }
  const LoopDetector& loop_detector() const { return detector_; }
  const SlamStats& stats() const { return stats_; }

 private:
  SlamParams params_;
  LidarOdometry odom_;
  LoopDetector detector_;
  PoseGraph graph_;
  std::vector<SE3> odom_poses_;
  std::vector<int> frame_keyframe_;  ///< latest keyframe id at or before each frame
  std::vector<SE3> kf_estimates_;    ///< current graph estimate of each keyframe
  std::vector<LoopCandidate> loops_;
  SlamStats stats_;
};

}  // namespace lml
