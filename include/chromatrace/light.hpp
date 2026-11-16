#pragma once

#include <cmath>
#include "chromatrace/vec3.hpp"

namespace ct {

enum class LightShape {
    QUAD,
    SPHERE
};

struct AreaLight {
    LightShape shape = LightShape::QUAD;
    Point3 corner{0.0, 0.0, 0.0};
    Vec3 u_edge{1.0, 0.0, 0.0};
    Vec3 v_edge{0.0, 0.0, 1.0};
    Vec3 normal{0.0, -1.0, 0.0};

    Point3 center_pos{0.0, 0.0, 0.0};
    double radius = 0.5;

    Color intensity{1.0, 1.0, 1.0};
    double power = 10.0;
    double area = 1.0;

    static AreaLight make_quad(const Point3& corner_, const Vec3& u_, const Vec3& v_,
                               const Color& intensity_, double power_) {
        AreaLight l;
        l.shape = LightShape::QUAD;
        l.corner = corner_;
        l.u_edge = u_;
        l.v_edge = v_;
        Vec3 cr = cross(u_, v_);
        l.area = cr.length();
        l.normal = normalize(cr);
        l.center_pos = corner_ + 0.5 * u_ + 0.5 * v_;
        l.intensity = intensity_;
        l.power = power_;
        return l;
    }

    static AreaLight make_sphere(const Point3& center_, double radius_,
                                 const Color& intensity_, double power_) {
        AreaLight l;
        l.shape = LightShape::SPHERE;
        l.center_pos = center_;
        l.radius = radius_;
        l.area = 4.0 * kPi * radius_ * radius_;
        l.intensity = intensity_;
        l.power = power_;
        return l;
    }

    Point3 sample_point(RNG& rng, const Point3& target_pt, bool deterministic) const {
        if (deterministic) {
            return center_pos;
        }
        if (shape == LightShape::QUAD) {
            double su = rng.uniform01();
            double sv = rng.uniform01();
            return corner + su * u_edge + sv * v_edge;
        }
        // Uniform sample on front-facing hemisphere of spherical emitter so emitter never self-occludes
        Vec3 dir = random_unit_vector(rng);
        if (dot(dir, target_pt - center_pos) < 0.0) {
            dir = -dir;
        }
        return center_pos + radius * dir;
    }
};

}  // namespace ct
