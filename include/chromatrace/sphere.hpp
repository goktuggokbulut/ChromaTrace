#pragma once

#include <cmath>
#include <memory>
#include "chromatrace/hittable.hpp"

namespace ct {

class Sphere final : public Hittable {
public:
    Sphere(const Point3& center, double radius, std::shared_ptr<Material> mat)
        : center_(center), radius_(radius), mat_(std::move(mat)) {
        double abs_r = std::fabs(radius_);
        Vec3 rvec(abs_r, abs_r, abs_r);
        bbox_ = AABB(center_ - rvec, center_ + rvec);
    }

    bool hit(const Ray& ray, double t_min, double t_max,
             HitRecord& rec, TraversalCounters* counters = nullptr) const override {
        if (counters) ++counters->prim_tests;

        Vec3 oc = ray.origin - center_;
        double a = ray.dir.length_sq();
        double half_b = dot(oc, ray.dir);
        double c = oc.length_sq() - radius_ * radius_;
        double disc = half_b * half_b - a * c;
        if (disc < 0.0) return false;

        double sqrt_d = std::sqrt(disc);
        double root = (-half_b - sqrt_d) / a;
        if (root < t_min || root > t_max) {
            root = (-half_b + sqrt_d) / a;
            if (root < t_min || root > t_max) return false;
        }

        rec.t = root;
        rec.point = ray.at(rec.t);
        Vec3 outward_normal = (rec.point - center_) / radius_;
        rec.set_face_normal(ray, outward_normal);

        // Spherical UV parameterization
        double theta = std::acos(std::clamp(-outward_normal.y, -1.0, 1.0));
        double phi = std::atan2(-outward_normal.z, outward_normal.x) + kPi;
        rec.u = phi / (2.0 * kPi);
        rec.v = theta / kPi;
        rec.mat = mat_.get();
        return true;
    }

    AABB bounding_box() const override { return bbox_; }

    const Point3& center() const { return center_; }
    double radius() const { return radius_; }

private:
    Point3 center_;
    double radius_;
    std::shared_ptr<Material> mat_;
    AABB bbox_;
};

}  // namespace ct
