#include "lml/scan_context.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace lml {

ScanContext make_scan_context(const Cloud& scan, const ScanContextParams& p) {
  ScanContext sc = ScanContext::Zero(p.rings, p.sectors);
  for (const Vec3& pt : scan) {
    const double r = std::hypot(pt.x(), pt.y());
    if (r >= p.max_range || r < 1e-6) {
      continue;
    }
    const double az = std::atan2(pt.y(), pt.x()) + M_PI;  // [0, 2 pi]
    const int ring = std::min(p.rings - 1, static_cast<int>(r / p.max_range * p.rings));
    const int sector =
        std::min(p.sectors - 1, static_cast<int>(az / (2.0 * M_PI) * p.sectors));
    const double h = std::max(0.0, pt.z() + p.height_offset);
    sc(ring, sector) = std::max(sc(ring, sector), h);
  }
  return sc;
}

Eigen::VectorXd ring_key(const ScanContext& sc) {
  Eigen::VectorXd k(sc.rows());
  for (Eigen::Index i = 0; i < sc.rows(); ++i) {
    k(i) = (sc.row(i).array() > 0.0).cast<double>().mean();
  }
  return k;
}

std::pair<double, int> scan_context_distance(const ScanContext& a, const ScanContext& b) {
  const Eigen::Index n = a.cols();
  double best = std::numeric_limits<double>::infinity();
  int best_shift = 0;
  for (Eigen::Index s = 0; s < n; ++s) {
    double sum = 0.0;
    int valid = 0;
    for (Eigen::Index j = 0; j < n; ++j) {
      const auto ca = a.col(j);
      const auto cb = b.col((j + s) % n);
      const double na = ca.norm();
      const double nb = cb.norm();
      if (na < 1e-9 || nb < 1e-9) {
        continue;
      }
      sum += ca.dot(cb) / (na * nb);
      ++valid;
    }
    const double d = valid == 0 ? 1.0 : 1.0 - sum / valid;
    if (d < best) {
      best = d;
      best_shift = static_cast<int>(s);
    }
  }
  return {best, best_shift};
}

double shift_to_yaw(int shift, int sectors) {
  double yaw = 2.0 * M_PI * shift / sectors;
  if (yaw > M_PI) {
    yaw -= 2.0 * M_PI;
  }
  return yaw;
}

}  // namespace lml
