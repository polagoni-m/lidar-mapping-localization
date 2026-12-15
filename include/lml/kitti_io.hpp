#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "lml/types.hpp"

namespace lml {

/// Reads a KITTI Velodyne .bin file (float32 x, y, z, reflectance per point).
std::vector<PointXYZI> read_velodyne_bin(const std::string& path);

/// Converts raw points to a cloud, keeping points with min_range <= |p| <= max_range.
Cloud to_cloud(const std::vector<PointXYZI>& raw, double min_range, double max_range);

/// One OXTS packet; only the fields needed for the pose are kept.
struct OxtsPacket {
  double lat = 0.0;    ///< degrees
  double lon = 0.0;    ///< degrees
  double alt = 0.0;    ///< metres
  double roll = 0.0;   ///< rad
  double pitch = 0.0;  ///< rad
  double yaw = 0.0;    ///< rad
};

/// Parses one line of an OXTS text file (30 whitespace separated values).
OxtsPacket parse_oxts_line(const std::string& line);
OxtsPacket read_oxts_file(const std::string& path);

/// Converts OXTS packets to IMU poses in a local metric frame, following the KITTI devkit
/// (Mercator projection with the scale of the first packet). The first pose is NOT moved to the
/// origin here.
std::vector<SE3> oxts_to_imu_poses(const std::vector<OxtsPacket>& packets);

/// Reads a KITTI rigid calibration file with "R:" (row-major 3x3) and "T:" lines, e.g.
/// calib_imu_to_velo.txt or calib_velo_to_cam.txt. The result maps points from the source frame
/// into the target frame (T_velo_imu for calib_imu_to_velo.txt).
SE3 read_rigid_calib(const std::string& path);

/// Rectified camera model of one KITTI camera.
struct CameraCalib {
  Eigen::Matrix<double, 3, 4> P_rect;  ///< projection of the rectified camera
  Mat3 R_rect_00;                      ///< rectifying rotation of the reference camera
  int width = 0;
  int height = 0;
};

/// Reads calib_cam_to_cam.txt for the camera with the given index (0..3).
CameraCalib read_camera_calib(const std::string& path, int camera);

/// Reads a KITTI timestamps.txt file and returns seconds since the first entry.
std::vector<double> read_timestamps(const std::string& path);
/// Same, as absolute seconds (day of month * 86400 + time of day); NaN for unparsable lines.
std::vector<double> read_timestamps_abs(const std::string& path);

/// Lists the frame indices of the .bin files in a velodyne_points/data folder, sorted.
std::vector<int> list_frames(const std::string& velodyne_data_dir);

/// Ten-digit zero padded file stem used by KITTI raw ("0000000042").
std::string frame_stem(int index);

}  // namespace lml
