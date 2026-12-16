#pragma once

#include <string>
#include <utility>
#include <vector>

#include "lml/types.hpp"

namespace lml {

struct StampedPose {
  double t = 0.0;
  SE3 T;
};

/// TUM format: "t tx ty tz qx qy qz qw" per line (what evo reads with --tum / file_interface).
void write_tum(const std::string& path, const std::vector<StampedPose>& traj);
std::vector<StampedPose> read_tum(const std::string& path);

/// Converts OXTS IMU poses to LiDAR poses expressed relative to the first LiDAR pose:
///   T_w_velo_i = T_w_imu_i * T_velo_imu^-1,   result_i = T_w_velo_0^-1 * T_w_velo_i.
std::vector<SE3> lidar_poses_from_imu(const std::vector<SE3>& T_w_imu, const SE3& T_velo_imu);

/// One KITTI raw drive restricted to the Velodyne frames present on disk.
struct Drive {
  std::string name;
  std::string velodyne_dir;        ///< .../velodyne_points/data
  std::vector<int> frames;         ///< frame indices present on disk
  std::vector<double> stamps;      ///< seconds since the first frame on disk
  std::vector<double> stamps_abs;  ///< absolute LiDAR timestamps (NaN if unknown)
  std::vector<SE3> ground_truth;   ///< LiDAR poses from OXTS, relative to the first frame on disk
  bool has_ground_truth = false;
  std::string scan_path(std::size_t i) const;
};

/// Which of the scans on disk a run uses (stress tests). The default keeps all of them.
struct FrameSelection {
  int stride = 1;  ///< keep every stride-th scan on disk
  /// Dropped time windows [start, end) in seconds since the first scan on disk (LiDAR outages).
  std::vector<std::pair<double, double>> drop;
  /// Scans in the first keep_head_s seconds are never removed, so every method starts (and the
  /// tightly coupled LIO initialises) at the on-disk rate before the stress begins.
  double keep_head_s = 0.0;
};

/// Parses "a:b,c:d" (seconds) into drop windows; an empty string gives none.
std::vector<std::pair<double, double>> parse_windows(const std::string& s);

/// drive_dir contains velodyne_points/; oxts_dir contains data/*.txt (may be empty to skip GT);
/// calib_imu_to_velo is the KITTI calibration file. max_frames <= 0 keeps every frame.
/// Stamps and ground truth are relative to the first *selected* scan.
Drive load_drive(const std::string& drive_dir, const std::string& oxts_dir,
                 const std::string& calib_imu_to_velo, int max_frames = 0,
                 const FrameSelection& selection = FrameSelection());

/// Path length of a trajectory (sum of translation steps).
double path_length(const std::vector<SE3>& poses);

}  // namespace lml
