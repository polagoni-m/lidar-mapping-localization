#include "lml/slam.hpp"

#include <chrono>
#include <cstddef>
#include <utility>
#include <vector>

namespace lml {

namespace {
double ms_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

Slam::Slam(const SlamParams& params)
    : params_(params), odom_(params.odom), detector_(params.loop) {}

void Slam::process(int frame_index, double stamp, const Cloud& scan) {
  OdometryFrame f = odom_.process(scan, stamp);
  stats_.frames++;
  stats_.odom_ms_total += f.total_ms;
  stats_.frame_ms.push_back(f.total_ms);
  odom_poses_.push_back(f.pose);

  if (f.is_keyframe) {
    const int id = static_cast<int>(kf_estimates_.size());
    Keyframe kf;
    kf.id = id;
    kf.frame_index = frame_index;
    kf.stamp = stamp;
    kf.odom_pose = f.pose;
    kf.cloud = std::move(f.keyframe_cloud);
    if (id == 0) {
      graph_.add_node(0, f.pose);
      graph_.add_prior(0, f.pose, PoseSigmas{1e-4, 1e-4});
      kf_estimates_.push_back(f.pose);
    } else {
      const auto& prev = detector_.keyframes().back();
      const SE3 rel = prev.odom_pose.inverse() * f.pose;
      const SE3 init = kf_estimates_.back() * rel;
      graph_.add_node(id, init);
      graph_.add_between(id - 1, id, rel, params_.odom_sigmas, false);
      kf_estimates_.push_back(init);
    }
    detector_.add(std::move(kf));
    stats_.keyframes++;

    if (params_.enable_loop_closure) {
      const auto t0 = std::chrono::steady_clock::now();
      const auto cand = detector_.detect_latest(kf_estimates_);
      stats_.loop_ms_total += ms_since(t0);
      if (cand) {
        graph_.add_between(cand->match, cand->query, cand->T_match_query, params_.loop_sigmas,
                           params_.robust_loops);
        loops_.push_back(*cand);
        stats_.loops_accepted++;
        const auto t1 = std::chrono::steady_clock::now();
        graph_.optimize();
        stats_.graph_ms_total += ms_since(t1);
        stats_.optimizations++;
        kf_estimates_ = graph_.poses();
      }
    }
  }
  frame_keyframe_.push_back(static_cast<int>(kf_estimates_.size()) - 1);
}

std::vector<SE3> Slam::optimized_poses() const {
  std::vector<SE3> out;
  out.reserve(odom_poses_.size());
  const auto& kfs = detector_.keyframes();
  for (std::size_t i = 0; i < odom_poses_.size(); ++i) {
    const auto k = static_cast<std::size_t>(frame_keyframe_[i]);
    out.push_back(kf_estimates_[k] * kfs[k].odom_pose.inverse() * odom_poses_[i]);
  }
  return out;
}

}  // namespace lml
