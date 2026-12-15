#include "lml/calib_check.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <utility>
#include <vector>

namespace lml {

EdgeImage make_edge_image(const std::vector<uint8_t>& gray, int width, int height, double alpha,
                          double gamma) {
  EdgeImage img;
  img.width = width;
  img.height = height;
  const auto n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::vector<float> E(n, 0.0f);
  auto idx = [width](int u, int v) { return static_cast<std::size_t>(v) * width + u; };
  for (int v = 1; v + 1 < height; ++v) {
    for (int u = 1; u + 1 < width; ++u) {
      const int c = gray[idx(u, v)];
      int m = 0;
      for (int dv = -1; dv <= 1; ++dv) {
        for (int du = -1; du <= 1; ++du) {
          m = std::max(m, std::abs(c - static_cast<int>(gray[idx(u + du, v + dv)])));
        }
      }
      E[idx(u, v)] = static_cast<float>(m);
    }
  }
  // Two-pass max-propagation gives G = max_n E_n gamma^(Chebyshev distance) exactly.
  std::vector<float> G = E;
  const auto g = static_cast<float>(gamma);
  for (int v = 0; v < height; ++v) {
    for (int u = 0; u < width; ++u) {
      float best = G[idx(u, v)];
      if (u > 0) best = std::max(best, g * G[idx(u - 1, v)]);
      if (v > 0) {
        for (int du = -1; du <= 1; ++du) {
          if (u + du >= 0 && u + du < width) best = std::max(best, g * G[idx(u + du, v - 1)]);
        }
      }
      G[idx(u, v)] = best;
    }
  }
  for (int v = height - 1; v >= 0; --v) {
    for (int u = width - 1; u >= 0; --u) {
      float best = G[idx(u, v)];
      if (u + 1 < width) best = std::max(best, g * G[idx(u + 1, v)]);
      if (v + 1 < height) {
        for (int du = -1; du <= 1; ++du) {
          if (u + du >= 0 && u + du < width) best = std::max(best, g * G[idx(u + du, v + 1)]);
        }
      }
      G[idx(u, v)] = best;
    }
  }
  img.data.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    img.data[i] = static_cast<float>(alpha * E[i] + (1.0 - alpha) * G[i]);
  }
  return img;
}

std::vector<LidarEdgePoint> lidar_depth_edges(const std::vector<PointXYZI>& scan, double min_jump,
                                              double max_azimuth_gap_deg) {
  std::vector<LidarEdgePoint> out;
  const std::size_t n = scan.size();
  if (n < 3) {
    return out;
  }
  std::vector<double> r(n);
  std::vector<double> az(n);
  for (std::size_t i = 0; i < n; ++i) {
    r[i] = std::sqrt(scan[i].x * scan[i].x + scan[i].y * scan[i].y + scan[i].z * scan[i].z);
    az[i] = std::atan2(scan[i].y, scan[i].x) * 180.0 / M_PI;
  }
  auto adjacent = [&](std::size_t a, std::size_t b) {
    double d = std::abs(az[a] - az[b]);
    d = std::min(d, 360.0 - d);
    return d <= max_azimuth_gap_deg;  // breaks at ring changes and dropouts
  };
  for (std::size_t i = 1; i + 1 < n; ++i) {
    double jump = 0.0;
    if (adjacent(i, i - 1)) jump = std::max(jump, r[i - 1] - r[i]);
    if (adjacent(i, i + 1)) jump = std::max(jump, r[i + 1] - r[i]);
    if (jump >= min_jump && scan[i].x > 0.0f) {
      out.push_back({Vec3(scan[i].x, scan[i].y, scan[i].z), std::sqrt(jump)});
    }
  }
  return out;
}

bool project(const CameraCalib& cam, const SE3& T_cam_velo, const Vec3& p, double* u, double* v) {
  const Vec3 x = cam.R_rect_00 * (T_cam_velo * p);
  if (x.z() < 1.0) {
    return false;
  }
  const Eigen::Vector3d uvw = cam.P_rect.leftCols<3>() * x + cam.P_rect.col(3);
  *u = uvw.x() / uvw.z();
  *v = uvw.y() / uvw.z();
  return *u >= 0.0 && *v >= 0.0 && *u <= cam.width - 1 && *v <= cam.height - 1;
}

CalibFrame make_calib_frame(const std::vector<uint8_t>& gray, int width, int height,
                            std::vector<LidarEdgePoint> points) {
  CalibFrame f;
  f.edges = make_edge_image(gray, width, height, 1.0 / 3.0, 0.98);
  f.edges_coarse = make_edge_image(gray, width, height, 0.1, 0.995);
  f.points = std::move(points);
  return f;
}

double alignment_score(const std::vector<CalibFrame>& frames, const CameraCalib& cam,
                       const SE3& T_cam_velo, bool coarse) {
  if (frames.empty()) {
    return 0.0;
  }
  double total = 0.0;
  for (const auto& f : frames) {
    const EdgeImage& img = coarse && !f.edges_coarse.data.empty() ? f.edges_coarse : f.edges;
    double s = 0.0;
    for (const auto& e : f.points) {
      double u = 0.0;
      double v = 0.0;
      if (project(cam, T_cam_velo, e.p, &u, &v)) {
        const int iu = std::min(img.width - 1, static_cast<int>(std::lround(u)));
        const int iv = std::min(img.height - 1, static_cast<int>(std::lround(v)));
        s += e.w * img.at(iu, iv);
      }
    }
    total += s;
  }
  return total / static_cast<double>(frames.size());
}

namespace {
Vec6 step_vector(int axis, double rot_rad, double trans_m) {
  Vec6 d = Vec6::Zero();
  d(axis) = axis < 3 ? trans_m : rot_rad;  // Sophus order: translation then rotation
  return d;
}
}  // namespace

double fraction_worse_neighbours(const std::vector<CalibFrame>& frames, const CameraCalib& cam,
                                 const SE3& T, const CalibCheckParams& params) {
  const double s0 = alignment_score(frames, cam, T);
  const double rot = params.grid_rot_deg * M_PI / 180.0;
  const double tr = params.grid_trans_m;
  int worse = 0;
  int total = 0;
#pragma omp parallel for reduction(+ : worse, total) schedule(dynamic, 8)
  for (int code = 0; code < 729; ++code) {
    std::array<int, 6> k{};
    int c = code;
    bool zero = true;
    for (int i = 0; i < 6; ++i) {
      k[static_cast<std::size_t>(i)] = c % 3 - 1;
      c /= 3;
      zero = zero && k[static_cast<std::size_t>(i)] == 0;
    }
    if (zero) {
      continue;
    }
    Vec6 d;
    for (int i = 0; i < 6; ++i) {
      d(i) = k[static_cast<std::size_t>(i)] * (i < 3 ? tr : rot);
    }
    ++total;
    if (alignment_score(frames, cam, SE3::exp(d) * T) < s0) {
      ++worse;
    }
  }
  return static_cast<double>(worse) / total;
}

namespace {

SE3 coordinate_ascent(const std::vector<CalibFrame>& frames, const CameraCalib& cam,
                      const SE3& T_start, const SE3& T_init, const CalibCheckParams& params,
                      bool coarse, double rot, double tr, double min_rot, double min_tr,
                      int* evals) {
  SE3 T = T_start;
  double best = alignment_score(frames, cam, T, coarse);
  ++*evals;
  const double max_rot = params.refine_max_rot_deg * M_PI / 180.0;
  const double max_tr = params.refine_max_trans_m;
  while (rot >= min_rot || (params.refine_translation && tr >= min_tr)) {
    bool improved = false;
    for (int axis = 0; axis < 6; ++axis) {
      const bool is_rot = axis >= 3;
      if ((is_rot && rot < min_rot) || (!is_rot && (!params.refine_translation || tr < min_tr))) {
        continue;
      }
      for (double sign : {1.0, -1.0}) {
        const SE3 cand = SE3::exp(sign * step_vector(axis, rot, tr)) * T;
        const SE3 total = cand * T_init.inverse();
        if (total.so3().log().norm() > max_rot || total.translation().norm() > max_tr) {
          continue;
        }
        const double s = alignment_score(frames, cam, cand, coarse);
        ++*evals;
        // A minimum relative gain keeps the search from drifting along flat (unobservable)
        // directions of the score.
        if (s > best * (1.0 + params.refine_min_gain)) {
          best = s;
          T = cand;
          improved = true;
          break;
        }
      }
    }
    if (!improved) {
      rot *= 0.5;
      tr *= 0.5;
    }
  }
  return T;
}

}  // namespace

SE3 refine_extrinsic(const std::vector<CalibFrame>& frames, const CameraCalib& cam,
                     const SE3& T_init, const CalibCheckParams& params, int* evaluations) {
  int evals = 0;
  const double deg = M_PI / 180.0;
  const SE3 T1 = params.refine_coarse_stage
                     ? coordinate_ascent(frames, cam, T_init, T_init, params, true,
                                         params.refine_rot_deg * deg, params.refine_trans_m,
                                         0.25 * deg, 0.02, &evals)
                     : T_init;
  const SE3 T2 =
      coordinate_ascent(frames, cam, T1, T_init, params, false, 0.25 * deg, 0.02,
                        params.refine_min_rot_deg * deg, params.refine_min_trans_m, &evals);
  if (evaluations != nullptr) {
    *evaluations = evals;
  }
  return T2;
}

}  // namespace lml
