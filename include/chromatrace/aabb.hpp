#pragma once

#include <algorithm>
#include <cmath>
#include "chromatrace/ray.hpp"
#include "chromatrace/vec3.hpp"

namespace ct {

struct AABB {
    Point3 min_pt{kInf, kInf, kInf};
    Point3 max_pt{-kInf, -kInf, -kInf};

    AABB() = default;
    AABB(const Point3& a, const Point3& b) : min_pt(min_vec(a, b)), max_pt(max_vec(a, b)) {}

    void expand(const Point3& p) {
        min_pt = min_vec(min_pt, p);
        max_pt = max_vec(max_pt, p);
    }

    void expand(const AABB& other) {
        min_pt = min_vec(min_pt, other.min_pt);
        max_pt = max_vec(max_pt, other.max_pt);
    }

    void pad_if_degenerate(double eps = 1e-4) {
        if (max_pt.x - min_pt.x < eps) { min_pt.x -= eps * 0.5; max_pt.x += eps * 0.5; }
        if (max_pt.y - min_pt.y < eps) { min_pt.y -= eps * 0.5; max_pt.y += eps * 0.5; }
        if (max_pt.z - min_pt.z < eps) { min_pt.z -= eps * 0.5; max_pt.z += eps * 0.5; }
    }

    static AABB merge(const AABB& a, const AABB& b) {
        return AABB(min_vec(a.min_pt, b.min_pt), max_vec(a.max_pt, b.max_pt));
    }

    Point3 centroid() const {
        return 0.5 * (min_pt + max_pt);
    }

    Vec3 extent() const {
        return max_pt - min_pt;
    }

    int longest_axis() const {
        Vec3 e = extent();
        if (e.x >= e.y && e.x >= e.z) return 0;
        if (e.y >= e.z) return 1;
        return 2;
    }

    double surface_area() const {
        Vec3 e = extent();
        if (e.x < 0.0 || e.y < 0.0 || e.z < 0.0) return 0.0;
        return 2.0 * (e.x * e.y + e.y * e.z + e.z * e.x);
    }

    bool hit(const Ray& ray, double t_min, double t_max) const {
        double tx1 = (min_pt.x - ray.origin.x) * ray.inv_dir.x;
        double tx2 = (max_pt.x - ray.origin.x) * ray.inv_dir.x;
        t_min = std::fmax(t_min, std::fmin(tx1, tx2));
        t_max = std::fmin(t_max, std::fmax(tx1, tx2));
        if (t_max < t_min) return false;

        double ty1 = (min_pt.y - ray.origin.y) * ray.inv_dir.y;
        double ty2 = (max_pt.y - ray.origin.y) * ray.inv_dir.y;
        t_min = std::fmax(t_min, std::fmin(ty1, ty2));
        t_max = std::fmin(t_max, std::fmax(ty1, ty2));
        if (t_max < t_min) return false;

        double tz1 = (min_pt.z - ray.origin.z) * ray.inv_dir.z;
        double tz2 = (max_pt.z - ray.origin.z) * ray.inv_dir.z;
        t_min = std::fmax(t_min, std::fmin(tz1, tz2));
        t_max = std::fmin(t_max, std::fmax(tz1, tz2));
        return t_max >= t_min;
    }
};

}  // namespace ct
