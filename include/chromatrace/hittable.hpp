#pragma once

#include <cstdint>
#include <memory>
#include "chromatrace/aabb.hpp"
#include "chromatrace/ray.hpp"
#include "chromatrace/vec3.hpp"

namespace ct {

class Material;

struct TraversalCounters {
    uint64_t aabb_tests = 0;
    uint64_t prim_tests = 0;
};

struct HitRecord {
    Point3 point;
    Vec3 normal;
    double t = kInf;
    double u = 0.0;
    double v = 0.0;
    bool front_face = true;
    const Material* mat = nullptr;

    void set_face_normal(const Ray& ray, const Vec3& outward_normal) {
        front_face = dot(ray.dir, outward_normal) < 0.0;
        normal = front_face ? outward_normal : -outward_normal;
    }
};

class Hittable {
public:
    virtual ~Hittable() = default;

    virtual bool hit(const Ray& ray, double t_min, double t_max,
                     HitRecord& rec, TraversalCounters* counters = nullptr) const = 0;

    virtual AABB bounding_box() const = 0;

    virtual size_t primitive_count() const { return 1; }
};

using HittablePtr = std::shared_ptr<Hittable>;

}  // namespace ct
