#pragma once

#include <utility>

#include <Eigen/Core>

#include "lml/types.hpp"

namespace lml {

/// Scan Context (Kim and Kim, IROS 2018): a rings x sectors polar grid of the scan, each cell
/// holding the maximum point height. Rotation invariance comes from searching over column shifts.
struct ScanContextParams {
  int rings = 20;
  int sectors = 60;
  double max_range = 80.0;
  double height_offset = 2.0;  ///< added to z so the ground (~ -1.73 m for KITTI) is positive
};

using ScanContext = Eigen::MatrixXd;  ///< rings x sectors

ScanContext make_scan_context(const Cloud& scan, const ScanContextParams& p);

/// Ring key: occupancy ratio of each ring (rotation invariant), used for candidate retrieval.
Eigen::VectorXd ring_key(const ScanContext& sc);

/// Column-wise cosine distance minimised over column shifts of b.
/// Returns (distance in [0, 1], best shift s) where column j of a matches column j + s of b.
std::pair<double, int> scan_context_distance(const ScanContext& a, const ScanContext& b);

/// Yaw (rad) of the query sensor in the candidate's frame implied by a column shift, i.e. the
/// rotation R_z(yaw) that maps query points into the candidate frame.
double shift_to_yaw(int shift, int sectors);

}  // namespace lml
