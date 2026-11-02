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
                   double aspect_ratio,
                   double aperture = 0.0,
                   double focus_dist = 1.0) {
        double theta = deg_to_rad(vfov_deg);
        double h = std::tan(theta * 0.5);
        double viewport_height = 2.0 * h;
        double viewport_width = aspect_ratio * viewport_height;

        w_ = normalize(lookfrom - lookat);
        u_ = normalize(cross(vup, w_));
        v_ = cross(w_, u_);

        origin_ = lookfrom;
        focus_dist_ = (focus_dist > 1e-4) ? focus_dist : (lookfrom - lookat).length();
        horizontal_ = focus_dist_ * viewport_width * u_;
        vertical_ = focus_dist_ * viewport_height * v_;
        lower_left_ = origin_ - 0.5 * horizontal_ - 0.5 * vertical_ - focus_dist_ * w_;
        lens_radius_ = aperture * 0.5;
    }

    Ray generate_ray(double s, double t, RNG& rng, bool deterministic = false) const {
        Vec3 offset(0.0, 0.0, 0.0);
        if (!deterministic && lens_radius_ > 1e-6) {
            Vec3 rd = lens_radius_ * random_in_unit_disk(rng);
            offset = u_ * rd.x + v_ * rd.y;
        }
        Point3 ray_origin = origin_ + offset;
        Point3 focal_target = lower_left_ + s * horizontal_ + t * vertical_;
        return Ray(ray_origin, normalize(focal_target - ray_origin));
    }

    double aperture() const { return lens_radius_ * 2.0; }
    double focus_dist() const { return focus_dist_; }

private:
    Point3 origin_;
    Point3 lower_left_;
    Vec3 horizontal_;
    Vec3 vertical_;
    Vec3 u_;
    Vec3 v_;
    Vec3 w_;
    double lens_radius_ = 0.0;
    double focus_dist_ = 1.0;
};

}  // namespace ct
