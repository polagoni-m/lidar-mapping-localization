#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "lml/registration.hpp"
#include "lml/scan_context.hpp"
#include "lml/types.hpp"

namespace lml {

struct Keyframe {
  int id = 0;
  int frame_index = 0;   ///< position in the drive's frame list
  double stamp = 0.0;
  SE3 odom_pose;         ///< odometry pose (map <- scan)
  Cloud cloud;           ///< downsampled scan in the sensor frame
  ScanContext sc;
  Eigen::VectorXd key;
};

struct LoopParams {
  ScanContextParams sc;
  double min_time_gap = 30.0;    ///< seconds between query and candidate
  int num_candidates = 10;       ///< ring-key nearest neighbours checked with the full distance
  double sc_threshold = 0.35;    ///< accept Scan Context matches below this distance
  double radius_search = 8.0;    ///< metres around the current estimate (0 disables)
  int submap_half_window = 5;    ///< keyframes on each side of the match used as ICP target
  double submap_voxel = 0.5;
  double min_fitness = 0.6;      ///< ICP verification thresholds
  double max_rmse = 0.25;
  RegistrationParams reg;        ///< ICP used for verification
};

struct LoopCandidate {
  int query = -1;
  int match = -1;
  SE3 T_match_query;             ///< relative pose from verification ICP
  double sc_distance = 1.0;
  double fitness = 0.0;
  double rmse = 0.0;
  std::string source;            ///< "scan_context" or "radius"
};

/// Detects loop closures for the newest keyframe: Scan Context retrieval (ring key k-NN, then
/// column-shift distance) plus a radius search around the current pose estimate, each candidate
/// verified by ICP against a submap around the matched keyframe.
class LoopDetector {
 public:
  explicit LoopDetector(const LoopParams& params);

  void add(Keyframe kf);
  const std::vector<Keyframe>& keyframes() const { return keyframes_; }

  /// poses: current best estimate of every keyframe pose (same order as keyframes()).
  std::optional<LoopCandidate> detect_latest(const std::vector<SE3>& poses) const;

  /// Verifies one hypothesis: aligns keyframe `query` to a submap around `match`.
  std::optional<LoopCandidate> verify(int query, int match, const SE3& init_match_query,
                                      const std::vector<SE3>& poses) const;

 private:
  LoopParams params_;
  std::vector<Keyframe> keyframes_;
};

}  // namespace lml
