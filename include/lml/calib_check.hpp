#pragma once

#include <cstdint>
#include <vector>

#include "lml/kitti_io.hpp"
#include "lml/types.hpp"

namespace lml {

/// Edge-likelihood image: E = max absolute intensity difference to the 8 neighbours, smoothed by
/// Levinson and Thrun's inverse distance transform D = alpha E + (1 - alpha) max_n E_n gamma^d.
struct EdgeImage {
  int width = 0;
  int height = 0;
  std::vector<float> data;
  float at(int u, int v) const { return data[static_cast<std::size_t>(v) * width + u]; }
};

EdgeImage make_edge_image(const std::vector<uint8_t>& gray, int width, int height,
                          double alpha = 1.0 / 3.0, double gamma = 0.98);

/// LiDAR point on a depth discontinuity, weighted by the size of the jump.
struct LidarEdgePoint {
  Vec3 p;
  double w = 0.0;
};

/// Depth discontinuities along each laser ring (consecutive points in a KITTI scan follow the
/// ring). X_i = max(r_{i-1} - r_i, r_{i+1} - r_i, 0)^0.5: the nearer side of a jump is kept.
std::vector<LidarEdgePoint> lidar_depth_edges(const std::vector<PointXYZI>& scan,
                                              double min_jump = 0.5,
                                              double max_azimuth_gap_deg = 0.6);

struct CalibFrame {
  EdgeImage edges;         ///< sharp edge map (gamma 0.98): detection and final refinement
  EdgeImage edges_coarse;  ///< wide edge map (gamma 0.995): first refinement stage, wide basin
  std::vector<LidarEdgePoint> points;
};

/// Builds both edge maps of a frame from a grayscale image.
CalibFrame make_calib_frame(const std::vector<uint8_t>& gray, int width, int height,
                            std::vector<LidarEdgePoint> points);

/// Pixel of a LiDAR point for the extrinsic T_cam_velo (reference camera 0) and rectified
/// camera model. Returns false if behind the camera or outside the image.
bool project(const CameraCalib& cam, const SE3& T_cam_velo, const Vec3& p, double* u, double* v);

/// Sum over frames and edge points of w_i * D(project(p_i)), divided by the number of frames.
double alignment_score(const std::vector<CalibFrame>& frames, const CameraCalib& cam,
                       const SE3& T_cam_velo, bool coarse = false);

struct CalibCheckParams {
  double grid_rot_deg = 0.5;  ///< neighbourhood used by the miscalibration statistic
  double grid_trans_m = 0.05;
  double refine_rot_deg = 1.0;  ///< initial steps of the refinement search
  double refine_trans_m = 0.10;
  double refine_min_rot_deg = 0.05;
  double refine_min_trans_m = 0.005;
  /// The score is not bounded (points can be pushed onto textured areas), so the search is kept
  /// inside a trust region around the starting extrinsic.
  double refine_max_rot_deg = 3.0;
  double refine_max_trans_m = 0.3;
  /// Translation is weakly observable from edges at 5-40 m, so by default only the rotation is
  /// refined (the translation stays at its starting value).
  bool refine_translation = false;
  double refine_min_gain = 1e-3;  ///< relative score gain needed to accept a step
  /// Optional wide-edge-map stage before the sharp one. Off by default: on the tuning drives it
  /// pulled the estimate towards textured areas (median 2.87 deg away from the KITTI extrinsic,
  /// vs 0.14 deg with the sharp stage alone).
  bool refine_coarse_stage = false;
};

/// Fraction F of the 3^6 - 1 grid neighbours exp(delta) T whose score is below the score of T.
/// A correct calibration is a local maximum (F close to 1).
double fraction_worse_neighbours(const std::vector<CalibFrame>& frames, const CameraCalib& cam,
                                 const SE3& T_cam_velo, const CalibCheckParams& params);

/// Coordinate ascent over the tangent directions with step halving on the sharp edge maps (from
/// 0.25 deg down to the minimum step), optionally preceded by a stage on the wide edge maps.
SE3 refine_extrinsic(const std::vector<CalibFrame>& frames, const CameraCalib& cam,
                     const SE3& T_init, const CalibCheckParams& params, int* evaluations);

}  // namespace lml
