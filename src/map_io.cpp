#include "lml/map_io.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace lml {

namespace {
constexpr char kMagic[8] = {'L', 'M', 'L', 'M', 'A', 'P', '1', '\0'};

template <typename T>
void put(std::ofstream& out, const T& v) {
  out.write(reinterpret_cast<const char*>(&v), sizeof(T));
}
template <typename T>
T get(std::ifstream& in) {
  T v{};
  in.read(reinterpret_cast<char*>(&v), sizeof(T));
  if (!in) {
    throw std::runtime_error("truncated map file");
  }
  return v;
}
}  // namespace

void save_map(const std::string& path, const std::vector<Keyframe>& keyframes,
              const std::vector<SE3>& poses) {
  if (keyframes.size() != poses.size()) {
    throw std::invalid_argument("one pose per keyframe expected");
  }
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    throw std::runtime_error("cannot write " + path);
  }
  out.write(kMagic, sizeof(kMagic));
  put<uint32_t>(out, static_cast<uint32_t>(keyframes.size()));
  for (std::size_t i = 0; i < keyframes.size(); ++i) {
    put<int32_t>(out, keyframes[i].frame_index);
    put<double>(out, keyframes[i].stamp);
    const Eigen::Quaterniond q = poses[i].unit_quaternion();
    const Vec3 t = poses[i].translation();
    for (double v : {q.w(), q.x(), q.y(), q.z(), t.x(), t.y(), t.z()}) {
      put<double>(out, v);
    }
    put<uint32_t>(out, static_cast<uint32_t>(keyframes[i].cloud.size()));
    for (const Vec3& p : keyframes[i].cloud) {
      const std::array<float, 3> f = {static_cast<float>(p.x()), static_cast<float>(p.y()),
                                      static_cast<float>(p.z())};
      out.write(reinterpret_cast<const char*>(f.data()), sizeof(f));
    }
  }
}

std::vector<MapKeyframe> load_map(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("cannot open " + path);
  }
  char magic[8];
  in.read(magic, sizeof(magic));
  if (!in || std::memcmp(magic, kMagic, sizeof(kMagic)) != 0) {
    throw std::runtime_error("not an LMLMAP1 file: " + path);
  }
  const auto n = get<uint32_t>(in);
  std::vector<MapKeyframe> out(n);
  for (auto& kf : out) {
    kf.frame_index = get<int32_t>(in);
    kf.stamp = get<double>(in);
    double v[7];
    for (double& x : v) {
      x = get<double>(in);
    }
    kf.pose = SE3(Eigen::Quaterniond(v[0], v[1], v[2], v[3]).normalized(), Vec3(v[4], v[5], v[6]));
    const auto m = get<uint32_t>(in);
    kf.cloud.resize(m);
    for (auto& p : kf.cloud) {
      std::array<float, 3> f{};
      in.read(reinterpret_cast<char*>(f.data()), sizeof(f));
      p = Vec3(f[0], f[1], f[2]);
    }
    if (!in) {
      throw std::runtime_error("truncated map file");
    }
  }
  return out;
}

}  // namespace lml
