#include "lml/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "lml/kitti_io.hpp"

namespace lml {

namespace fs = std::filesystem;

void write_tum(const std::string& path, const std::vector<StampedPose>& traj) {
  std::ofstream out(path);
  if (!out) {
    throw std::runtime_error("cannot write " + path);
  }
  out << std::fixed << std::setprecision(9);
  for (const auto& sp : traj) {
    const Eigen::Quaterniond q = sp.T.unit_quaternion();
    const Vec3 t = sp.T.translation();
    out << sp.t << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << ' ' << q.x() << ' ' << q.y()
        << ' ' << q.z() << ' ' << q.w() << '\n';
  }
}

std::vector<StampedPose> read_tum(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open " + path);
  }
  std::vector<StampedPose> out;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream ss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (!(ss >> t >> x >> y >> z >> qx >> qy >> qz >> qw)) {
      throw std::runtime_error("malformed TUM line in " + path);
    }
    Eigen::Quaterniond q(qw, qx, qy, qz);
    q.normalize();
    out.push_back({t, SE3(q, Vec3(x, y, z))});
  }
  return out;
}

std::vector<SE3> lidar_poses_from_imu(const std::vector<SE3>& T_w_imu, const SE3& T_velo_imu) {
  std::vector<SE3> out;
  if (T_w_imu.empty()) {
    return out;
  }
  const SE3 T_imu_velo = T_velo_imu.inverse();
  const SE3 first_inv = (T_w_imu.front() * T_imu_velo).inverse();
  out.reserve(T_w_imu.size());
  for (const SE3& T : T_w_imu) {
    out.push_back(first_inv * T * T_imu_velo);
  }
  return out;
}

std::string Drive::scan_path(std::size_t i) const {
  return velodyne_dir + "/" + frame_stem(frames.at(i)) + ".bin";
}

std::vector<std::pair<double, double>> parse_windows(const std::string& s) {
  std::vector<std::pair<double, double>> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    if (item.empty()) {
      continue;
    }
    const auto colon = item.find(':');
    if (colon == std::string::npos) {
      throw std::invalid_argument("window must be start:end, got " + item);
    }
    out.emplace_back(std::stod(item.substr(0, colon)), std::stod(item.substr(colon + 1)));
  }
  return out;
}

Drive load_drive(const std::string& drive_dir, const std::string& oxts_dir,
                 const std::string& calib_imu_to_velo, int max_frames,
                 const FrameSelection& selection) {
  Drive d;
  d.name = fs::path(drive_dir).filename().string();
  if (d.name.empty()) {
    d.name = fs::path(drive_dir).parent_path().filename().string();
  }
  d.velodyne_dir = drive_dir + "/velodyne_points/data";
  d.frames = list_frames(d.velodyne_dir);
  if (max_frames > 0 && static_cast<int>(d.frames.size()) > max_frames) {
    d.frames.resize(static_cast<std::size_t>(max_frames));
  }
  if (d.frames.empty()) {
    throw std::runtime_error("no scans in " + d.velodyne_dir);
  }
  const std::string ts_path = drive_dir + "/velodyne_points/timestamps.txt";
  std::vector<double> all_ts;
  if (fs::exists(ts_path)) {
    all_ts = read_timestamps_abs(ts_path);
  }
  auto stamp_of = [&](int f) {
    const auto fi = static_cast<std::size_t>(f);
    return fi < all_ts.size() && std::isfinite(all_ts[fi]) ? all_ts[fi] : 0.1 * f;
  };
  if (selection.stride > 1 || !selection.drop.empty()) {  // keep_head_s alone changes nothing
    const double t_first = stamp_of(d.frames.front());
    std::vector<int> kept;
    for (std::size_t i = 0; i < d.frames.size(); ++i) {
      const double t = stamp_of(d.frames[i]) - t_first;
      bool dropped = i % static_cast<std::size_t>(std::max(selection.stride, 1)) != 0;
      for (const auto& [a, b] : selection.drop) {
        dropped = dropped || (t >= a && t < b);
      }
      dropped = dropped && t >= selection.keep_head_s;
      if (!dropped) {
        kept.push_back(d.frames[i]);
      }
    }
    d.frames = kept;
    if (d.frames.empty()) {
      throw std::runtime_error("frame selection removed every scan");
    }
  }
  for (int f : d.frames) {
    const auto fi = static_cast<std::size_t>(f);
    const bool known = fi < all_ts.size() && std::isfinite(all_ts[fi]);
    d.stamps_abs.push_back(known ? all_ts[fi] : std::numeric_limits<double>::quiet_NaN());
    d.stamps.push_back(stamp_of(f));
  }
  const double t0 = d.stamps.front();
  for (double& t : d.stamps) {
    t -= t0;
  }
  if (!oxts_dir.empty()) {
    std::vector<OxtsPacket> packets;
    for (int f : d.frames) {
      packets.push_back(read_oxts_file(oxts_dir + "/data/" + frame_stem(f) + ".txt"));
    }
    d.ground_truth =
        lidar_poses_from_imu(oxts_to_imu_poses(packets), read_rigid_calib(calib_imu_to_velo));
    d.has_ground_truth = true;
  }
  return d;
}

double path_length(const std::vector<SE3>& poses) {
  double len = 0.0;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    len += (poses[i].translation() - poses[i - 1].translation()).norm();
  }
  return len;
}

}  // namespace lml
