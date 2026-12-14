#pragma once

#include <string>
#include <vector>

#include "lml/loop_closure.hpp"
#include "lml/types.hpp"

namespace lml {

/// A keyframe of a prebuilt map: pose in the map frame and its downsampled scan.
struct MapKeyframe {
  int frame_index = 0;
  double stamp = 0.0;
  SE3 pose;
  Cloud cloud;
};

/// Binary map format "LMLMAP1": keyframe poses and float32 clouds.
void save_map(const std::string& path, const std::vector<Keyframe>& keyframes,
              const std::vector<SE3>& poses);
std::vector<MapKeyframe> load_map(const std::string& path);

}  // namespace lml
