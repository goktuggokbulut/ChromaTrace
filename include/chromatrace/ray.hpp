#pragma once

#include "chromatrace/vec3.hpp"

namespace ct {

struct Ray {
    Point3 origin;
    Vec3 dir;
    Vec3 inv_dir;

    Ray() = default;

    Ray(const Point3& origin_, const Vec3& dir_)
        : origin(origin_),
          dir(dir_),
          inv_dir(
              std::fabs(dir_.x) > 1e-15 ? 1.0 / dir_.x : (dir_.x >= 0.0 ? 1e15 : -1e15),
              std::fabs(dir_.y) > 1e-15 ? 1.0 / dir_.y : (dir_.y >= 0.0 ? 1e15 : -1e15),
              std::fabs(dir_.z) > 1e-15 ? 1.0 / dir_.z : (dir_.z >= 0.0 ? 1e15 : -1e15)
          ) {}

    Point3 at(double t) const {
        return origin + t * dir;
    }
};

}  // namespace ct
