#pragma once

#include <vector>

#include <Eigen/Core>

#include "lml/map_io.hpp"
#include "lml/registration.hpp"
#include "lml/scan_context.hpp"

namespace lml {

struct RelocParams {
  ScanContextParams sc;
  double min_range = 3.0;
  double max_range = 80.0;
  double query_voxel = 0.5;
  int ring_key_candidates = 20;  ///< ring-key nearest neighbours scored with the full distance
  int verify_top = 5;            ///< best Scan Context matches verified with ICP
  int submap_half_window = 5;
  double min_fitness = 0.6;
  double max_rmse = 0.25;
  RegistrationParams reg;
};

struct RelocResult {
  bool accepted = false;
  SE3 T_map_query;
  int match = -1;           ///< map keyframe used
  double sc_distance = 1.0;
  double fitness = 0.0;
  double rmse = 0.0;
  int verified = 0;         ///< ICP verifications run
  double ms = 0.0;
};

/// Global relocalization in a prebuilt keyframe map, with no initial pose: Scan Context
/// retrieval gives candidate keyframes and yaw, ICP against the candidate's submap gives the
/// 6-DoF pose, and the best-fitting verified candidate is accepted.
class Relocalizer {
 public:
  Relocalizer(std::vector<MapKeyframe> map, const RelocParams& params);

  RelocResult localize(const Cloud& scan) const;
  const std::vector<MapKeyframe>& map() const { return map_; }

 private:
  std::vector<MapKeyframe> map_;
  RelocParams params_;
  std::vector<ScanContext> sc_;
  std::vector<Eigen::VectorXd> keys_;
};

}  // namespace lml
