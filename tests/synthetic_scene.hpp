#pragma once

#include <cmath>
#include <random>

#include "lml/types.hpp"

namespace lml::test {

/// A small synthetic "street": ground plane, two walls and a few boxes, sampled with noise.
/// Rich enough in normals to constrain all six degrees of freedom.
inline Cloud make_street_scene(double spacing = 0.25, double noise = 0.01, unsigned seed = 7) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, noise);
  Cloud c;
  for (double x = -20.0; x <= 20.0; x += spacing) {
    for (double y = -8.0; y <= 8.0; y += spacing) {
      c.emplace_back(x + n(rng), y + n(rng), -1.7 + n(rng));  // ground
    }
    for (double z = -1.7; z <= 3.0; z += spacing) {
      c.emplace_back(x + n(rng), 8.0 + n(rng), z + n(rng));   // left wall
      c.emplace_back(x + n(rng), -8.0 + n(rng), z + n(rng));  // right wall
    }
  }
  // Boxes give constraints along x.
  for (double cx : {-12.0, -3.0, 6.0, 14.0}) {
    for (double y = -1.0; y <= 1.0; y += spacing) {
      for (double z = -1.7; z <= 0.5; z += spacing) {
        c.emplace_back(cx - 1.0 + n(rng), y + 4.0 + n(rng), z + n(rng));
        c.emplace_back(cx + 1.0 + n(rng), y + 4.0 + n(rng), z + n(rng));
        c.emplace_back(cx + y + n(rng), 3.0 + n(rng), z + n(rng));
      }
    }
  }
  // A slanted roof gives a non-axis-aligned normal.
  for (double x = -5.0; x <= 5.0; x += spacing) {
    for (double s = 0.0; s <= 3.0; s += spacing) {
      c.emplace_back(x + n(rng), -7.0 + s + n(rng), 3.0 + 0.5 * s + n(rng));
    }
  }
  return c;
}

}  // namespace lml::test
