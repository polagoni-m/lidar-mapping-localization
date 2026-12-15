#include "lml/kitti_io.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace lml {

namespace fs = std::filesystem;

std::vector<PointXYZI> read_velodyne_bin(const std::string& path) {
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) {
    throw std::runtime_error("cannot open " + path);
  }
  const auto bytes = static_cast<std::size_t>(in.tellg());
  if (bytes % sizeof(PointXYZI) != 0) {
    throw std::runtime_error("truncated velodyne file " + path);
  }
  std::vector<PointXYZI> pts(bytes / sizeof(PointXYZI));
  in.seekg(0);
  in.read(reinterpret_cast<char*>(pts.data()), static_cast<std::streamsize>(bytes));
  return pts;
}

Cloud to_cloud(const std::vector<PointXYZI>& raw, double min_range, double max_range) {
  Cloud out;
  out.reserve(raw.size());
  const double r2min = min_range * min_range;
  const double r2max = max_range * max_range;
  for (const auto& p : raw) {
    const Vec3 v(p.x, p.y, p.z);
    const double r2 = v.squaredNorm();
    if (r2 >= r2min && r2 <= r2max) {
      out.push_back(v);
    }
  }
  return out;
}

OxtsPacket parse_oxts_line(const std::string& line) {
  std::istringstream ss(line);
  OxtsPacket p;
  if (!(ss >> p.lat >> p.lon >> p.alt >> p.roll >> p.pitch >> p.yaw)) {
    throw std::runtime_error("malformed OXTS line");
  }
  return p;
}

OxtsPacket read_oxts_file(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open " + path);
  }
  std::string line;
  std::getline(in, line);
  return parse_oxts_line(line);
}

std::vector<SE3> oxts_to_imu_poses(const std::vector<OxtsPacket>& packets) {
  std::vector<SE3> poses;
  if (packets.empty()) {
    return poses;
  }
  constexpr double kEarthRadius = 6378137.0;  // metres, as in the KITTI devkit
  constexpr double kDeg = M_PI / 180.0;
  const double scale = std::cos(packets.front().lat * kDeg);
  poses.reserve(packets.size());
  for (const auto& o : packets) {
    const double tx = scale * kEarthRadius * o.lon * kDeg;
    const double ty = scale * kEarthRadius * std::log(std::tan((90.0 + o.lat) * M_PI / 360.0));
    const double tz = o.alt;
    const Mat3 R =
        (Eigen::AngleAxisd(o.yaw, Vec3::UnitZ()) * Eigen::AngleAxisd(o.pitch, Vec3::UnitY()) *
         Eigen::AngleAxisd(o.roll, Vec3::UnitX()))
            .toRotationMatrix();
    poses.emplace_back(SO3::fitToSO3(R), Vec3(tx, ty, tz));
  }
  return poses;
}

namespace {

bool read_key_values(const std::string& path, const std::string& key, std::vector<double>* out) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open " + path);
  }
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind(key + ":", 0) == 0) {
      std::istringstream ss(line.substr(key.size() + 1));
      double v = 0.0;
      out->clear();
      while (ss >> v) {
        out->push_back(v);
      }
      return true;
    }
  }
  return false;
}

}  // namespace

SE3 read_rigid_calib(const std::string& path) {
  std::vector<double> r;
  std::vector<double> t;
  if (!read_key_values(path, "R", &r) || !read_key_values(path, "T", &t) || r.size() != 9 ||
      t.size() != 3) {
    throw std::runtime_error("malformed rigid calibration " + path);
  }
  Mat3 R;
  R << r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8];
  return SE3(SO3::fitToSO3(R), Vec3(t[0], t[1], t[2]));
}

CameraCalib read_camera_calib(const std::string& path, int camera) {
  std::ostringstream id;
  id << std::setw(2) << std::setfill('0') << camera;
  std::vector<double> p;
  std::vector<double> r;
  std::vector<double> s;
  if (!read_key_values(path, "P_rect_" + id.str(), &p) || p.size() != 12 ||
      !read_key_values(path, "R_rect_00", &r) || r.size() != 9 ||
      !read_key_values(path, "S_rect_" + id.str(), &s) || s.size() != 2) {
    throw std::runtime_error("malformed camera calibration " + path);
  }
  CameraCalib c;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 4; ++j) {
      c.P_rect(i, j) = p[static_cast<std::size_t>(4 * i + j)];
    }
    for (int j = 0; j < 3; ++j) {
      c.R_rect_00(i, j) = r[static_cast<std::size_t>(3 * i + j)];
    }
  }
  c.width = static_cast<int>(std::lround(s[0]));
  c.height = static_cast<int>(std::lround(s[1]));
  return c;
}

std::vector<double> read_timestamps_abs(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open " + path);
  }
  std::vector<double> out;
  std::string line;
  while (std::getline(in, line)) {
    // "2011-09-26 13:02:25.964389445": the day of month is kept so a run may cross midnight.
    int year = 0;
    int month = 0;
    int day = 0;
    int hh = 0;
    int mm = 0;
    double sec = 0.0;
    if (line.size() < 19 ||
        std::sscanf(line.c_str(), "%d-%d-%d %d:%d:%lf", &year, &month, &day, &hh, &mm, &sec) != 6) {
      out.push_back(std::numeric_limits<double>::quiet_NaN());
      continue;
    }
    out.push_back(day * 86400.0 + hh * 3600.0 + mm * 60.0 + sec);
  }
  return out;
}

std::vector<double> read_timestamps(const std::string& path) {
  std::vector<double> out = read_timestamps_abs(path);
  double first = std::numeric_limits<double>::quiet_NaN();
  std::vector<double> rel;
  for (double t : out) {
    if (!std::isfinite(t)) {
      continue;
    }
    if (!std::isfinite(first)) {
      first = t;
    }
    rel.push_back(t - first);
  }
  return rel;
}

std::vector<int> list_frames(const std::string& velodyne_data_dir) {
  std::vector<int> ids;
  for (const auto& e : fs::directory_iterator(velodyne_data_dir)) {
    if (e.path().extension() == ".bin") {
      ids.push_back(std::stoi(e.path().stem().string()));
    }
  }
  std::sort(ids.begin(), ids.end());
  return ids;
}

std::string frame_stem(int index) {
  std::ostringstream s;
  s << std::setw(10) << std::setfill('0') << index;
  return s.str();
}

}  // namespace lml
