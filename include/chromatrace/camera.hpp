#pragma once

#include <cmath>
#include "chromatrace/ray.hpp"
#include "chromatrace/vec3.hpp"

namespace ct {

class ThinLensCamera {
public:
    ThinLensCamera() = default;

    ThinLensCamera(const Point3& lookfrom,
                   const Point3& lookat,
                   const Vec3& vup,
                   double vfov_deg,
                   double aspect_ratio) {
        double theta = deg_to_rad(vfov_deg);
        double h = std::tan(theta * 0.5);
        double viewport_height = 2.0 * h;
        double viewport_width = aspect_ratio * viewport_height;

        w_ = normalize(lookfrom - lookat);
        u_ = normalize(cross(vup, w_));
        v_ = cross(w_, u_);

        origin_ = lookfrom;
        horizontal_ = viewport_width * u_;
        vertical_ = viewport_height * v_;
        lower_left_ = origin_ - 0.5 * horizontal_ - 0.5 * vertical_ - w_;
    }

    Ray generate_ray(double s, double t) const {
        Point3 target = lower_left_ + s * horizontal_ + t * vertical_;
        return Ray(origin_, normalize(target - origin_));
    }

private:
    Point3 origin_;
    Point3 lower_left_;
    Vec3 horizontal_;
    Vec3 vertical_;
    Vec3 u_;
    Vec3 v_;
    Vec3 w_;
};

}  // namespace ct
