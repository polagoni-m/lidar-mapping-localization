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

/// The street plus pillars of different heights scattered around it, which gives Scan Context
/// a distinctive, non-symmetric signature.
inline Cloud make_town(double spacing = 0.25, double noise = 0.01, unsigned seed = 7) {
  Cloud c = make_street_scene(spacing, noise, seed);
  std::mt19937 rng(seed + 1000);
  std::normal_distribution<double> n(0.0, noise);
  const double pillars[][3] = {{25.0, 12.0, 6.0},   {-30.0, 15.0, 3.0}, {10.0, -25.0, 9.0},
                               {-18.0, -30.0, 4.5}, {40.0, -5.0, 2.0},  {-45.0, 2.0, 7.0},
                               {5.0, 35.0, 5.0}};
  for (const auto& pl : pillars) {
    for (double z = -1.7; z < pl[2]; z += spacing) {
      for (double a = 0.0; a < 2.0 * M_PI; a += 0.2) {
        c.emplace_back(pl[0] + 1.5 * std::cos(a) + n(rng), pl[1] + 1.5 * std::sin(a) + n(rng),
                       z + n(rng));
      }
    }
  }
  return c;
}

}  // namespace lml::test
