#pragma once

#include <cmath>
#include <memory>
#include "chromatrace/hittable.hpp"

namespace ct {

class Triangle final : public Hittable {
public:
    Triangle(const Point3& v0, const Point3& v1, const Point3& v2,
             const Vec3& n0, const Vec3& n1, const Vec3& n2,
             std::shared_ptr<Material> mat, bool smooth_normals = true)
        : v0_(v0),
          e1_(v1 - v0),
          e2_(v2 - v0),
          n0_(normalize(n0)),
          n1_(normalize(n1)),
          n2_(normalize(n2)),
          mat_(std::move(mat)),
          smooth_(smooth_normals) {
        face_normal_ = normalize(cross(e1_, e2_));
        bbox_ = AABB(v0, v1);
        bbox_.expand(v2);
        bbox_.pad_if_degenerate(1e-4);
    }

    Triangle(const Point3& v0, const Point3& v1, const Point3& v2,
             std::shared_ptr<Material> mat)
        : v0_(v0),
          e1_(v1 - v0),
          e2_(v2 - v0),
          mat_(std::move(mat)),
          smooth_(false) {
        face_normal_ = normalize(cross(e1_, e2_));
        n0_ = n1_ = n2_ = face_normal_;
        bbox_ = AABB(v0, v1);
        bbox_.expand(v2);
        bbox_.pad_if_degenerate(1e-4);
    }

    // Moller-Trumbore ray-triangle intersection with barycentric smooth normal interpolation
    bool hit(const Ray& ray, double t_min, double t_max,
             HitRecord& rec, TraversalCounters* counters = nullptr) const override {
        if (counters) ++counters->prim_tests;

        Vec3 pvec = cross(ray.dir, e2_);
        double det = dot(e1_, pvec);
        if (std::fabs(det) < 1e-10) return false;

        double inv_det = 1.0 / det;
        Vec3 tvec = ray.origin - v0_;
        double u = dot(tvec, pvec) * inv_det;
        if (u < 0.0 || u > 1.0) return false;

        Vec3 qvec = cross(tvec, e1_);
        double v = dot(ray.dir, qvec) * inv_det;
        if (v < 0.0 || u + v > 1.0) return false;

        double t = dot(e2_, qvec) * inv_det;
        if (t < t_min || t > t_max) return false;

        rec.t = t;
        rec.point = ray.at(t);
        rec.u = u;
        rec.v = v;

        Vec3 shading_normal = face_normal_;
        if (smooth_) {
            double w = 1.0 - u - v;
            shading_normal = normalize(w * n0_ + u * n1_ + v * n2_);
            // Ensure shading normal agrees with geometric hemisphere to prevent silhouette artifacts
            if (dot(shading_normal, face_normal_) < 0.0) {
                shading_normal = -shading_normal;
            }
        }
        rec.set_face_normal(ray, shading_normal);
        rec.mat = mat_.get();
        return true;
    }

    AABB bounding_box() const override { return bbox_; }

private:
    Point3 v0_;
    Vec3 e1_;
    Vec3 e2_;
    Vec3 n0_;
    Vec3 n1_;
    Vec3 n2_;
    Vec3 face_normal_;
    std::shared_ptr<Material> mat_;
    bool smooth_;
    AABB bbox_;
};

}  // namespace ct
