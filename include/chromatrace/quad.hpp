#pragma once

#include <cmath>
#include <memory>
#include <vector>
#include "chromatrace/hittable.hpp"

namespace ct {

class PlanarQuad final : public Hittable {
public:
    PlanarQuad(const Point3& corner, const Vec3& u_edge, const Vec3& v_edge,
               std::shared_ptr<Material> mat)
        : q_(corner), u_(u_edge), v_(v_edge), mat_(std::move(mat)) {
        Vec3 n = cross(u_, v_);
        normal_ = normalize(n);
        d_ = dot(normal_, q_);
        double n_len_sq = dot(n, n);
        w_ = (n_len_sq > 1e-18) ? (n / n_len_sq) : Vec3(0.0);

        AABB box1(q_, q_ + u_ + v_);
        AABB box2(q_ + u_, q_ + v_);
        bbox_ = AABB::merge(box1, box2);
        bbox_.pad_if_degenerate(1e-4);
    }

    bool hit(const Ray& ray, double t_min, double t_max,
             HitRecord& rec, TraversalCounters* counters = nullptr) const override {
        if (counters) ++counters->prim_tests;

        double denom = dot(normal_, ray.dir);
        if (std::fabs(denom) < 1e-9) return false;

        double t = (d_ - dot(normal_, ray.origin)) / denom;
        if (t < t_min || t > t_max) return false;

        Point3 hit_pt = ray.at(t);
        Vec3 planar_vec = hit_pt - q_;
        double alpha = dot(w_, cross(planar_vec, v_));
        double beta = dot(w_, cross(u_, planar_vec));

        if (alpha < 0.0 || alpha > 1.0 || beta < 0.0 || beta > 1.0) {
            return false;
        }

        rec.t = t;
        rec.point = hit_pt;
        rec.u = alpha;
        rec.v = beta;
        rec.set_face_normal(ray, normal_);
        rec.mat = mat_.get();
        return true;
    }

    AABB bounding_box() const override { return bbox_; }

private:
    Point3 q_;
    Vec3 u_;
    Vec3 v_;
    Vec3 w_;
    Vec3 normal_;
    double d_ = 0.0;
    std::shared_ptr<Material> mat_;
    AABB bbox_;
};

// Utility to create an oriented 3D box (6 PlanarQuad faces) rotated around Y by yaw_deg
inline void add_rotated_box(std::vector<HittablePtr>& out,
                            const Point3& center,
                            const Vec3& size,
                            double yaw_deg,
                            const std::shared_ptr<Material>& mat) {
    double rad = deg_to_rad(yaw_deg);
    double c = std::cos(rad);
    double s = std::sin(rad);

    auto rotate_y = [c, s](const Vec3& v) {
        return Vec3(c * v.x + s * v.z, v.y, -s * v.x + c * v.z);
    };

    Vec3 hx = rotate_y(Vec3(size.x, 0.0, 0.0));
    Vec3 hy = Vec3(0.0, size.y, 0.0);
    Vec3 hz = rotate_y(Vec3(0.0, 0.0, size.z));
    Point3 p000 = center - 0.5 * hx - 0.5 * hy - 0.5 * hz;

    // 6 faces with outward normals
    out.push_back(std::make_shared<PlanarQuad>(p000 + hz, hx, hy, mat));           // +Z front
    out.push_back(std::make_shared<PlanarQuad>(p000 + hx, -hx, hy, mat));          // -Z back
    out.push_back(std::make_shared<PlanarQuad>(p000 + hx + hz, -hz, hy, mat));     // +X right
    out.push_back(std::make_shared<PlanarQuad>(p000, hz, hy, mat));                // -X left
    out.push_back(std::make_shared<PlanarQuad>(p000 + hy + hz, hx, -hz, mat));     // +Y top
    out.push_back(std::make_shared<PlanarQuad>(p000, hx, hz, mat));                // -Y bottom
}

}  // namespace ct
