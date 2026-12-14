#include "lml/types.hpp"

#include <cstddef>

namespace lml {

Cloud transform_cloud(const SE3& T, const Cloud& cloud) {
  Cloud out;
  out.reserve(cloud.size());
  const Mat3 R = T.rotationMatrix();
  const Vec3 t = T.translation();
  for (const Vec3& p : cloud) {
    out.emplace_back(R * p + t);
  }
  return out;
}

}  // namespace lml
