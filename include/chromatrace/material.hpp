#pragma once

#include <algorithm>
#include <cmath>
#include "chromatrace/hittable.hpp"
#include "chromatrace/ray.hpp"
#include "chromatrace/vec3.hpp"

namespace ct {

enum class MaterialKind {
    LAMBERTIAN,
    METAL,
    DIELECTRIC,
    EMISSIVE
};

struct ScatterResult {
    bool did_scatter = false;
    Ray scattered_ray;
    Color attenuation{1.0, 1.0, 1.0};
};

class Material {
public:
    virtual ~Material() = default;

    virtual MaterialKind kind() const = 0;

    virtual Color base_albedo(const HitRecord& /*rec*/) const {
        return Color(0.0, 0.0, 0.0);
    }

    virtual Color emitted() const {
        return Color(0.0, 0.0, 0.0);
    }

    virtual ScatterResult scatter(const Ray& /*in_ray*/,
                                  const HitRecord& /*rec*/,
                                  RNG& /*rng*/,
                                  bool /*deterministic*/) const {
        return ScatterResult{};
    }
};

class Lambertian final : public Material {
public:
    explicit Lambertian(const Color& albedo) : albedo_(albedo) {}

    MaterialKind kind() const override { return MaterialKind::LAMBERTIAN; }

    Color base_albedo(const HitRecord& /*rec*/) const override {
        return albedo_;
    }

private:
    Color albedo_;
};

class CheckerLambertian final : public Material {
public:
    CheckerLambertian(const Color& even_color, const Color& odd_color, double scale = 2.0)
        : even_(even_color), odd_(odd_color), scale_(scale) {}

    MaterialKind kind() const override { return MaterialKind::LAMBERTIAN; }

    Color base_albedo(const HitRecord& rec) const override {
        int ix = static_cast<int>(std::floor(rec.point.x * scale_));
        int iz = static_cast<int>(std::floor(rec.point.z * scale_));
        bool is_even = ((ix + iz) & 1) == 0;
        return is_even ? even_ : odd_;
    }

private:
    Color even_;
    Color odd_;
    double scale_;
};

class Metal final : public Material {
public:
    Metal(const Color& albedo, double roughness)
        : albedo_(albedo), roughness_(std::clamp(roughness, 0.0, 1.0)) {}

    MaterialKind kind() const override { return MaterialKind::METAL; }

    Color base_albedo(const HitRecord& /*rec*/) const override {
        return albedo_;
    }

    double roughness() const { return roughness_; }

    ScatterResult scatter(const Ray& in_ray,
                          const HitRecord& rec,
                          RNG& rng,
                          bool deterministic) const override {
        Vec3 unit_in = normalize(in_ray.dir);
        Vec3 reflected = reflect(unit_in, rec.normal);

        double eff_fuzz = deterministic ? 0.0 : roughness_;
        Vec3 scattered_dir = reflected;
        if (eff_fuzz > 0.0) {
            scattered_dir = reflected + eff_fuzz * random_in_unit_sphere(rng);
            if (dot(scattered_dir, rec.normal) <= 0.0) {
                // Keep fuzzy bounce in valid upper hemisphere
                scattered_dir = reflected;
            }
        }

        ScatterResult res;
        res.did_scatter = dot(scattered_dir, rec.normal) > 0.0;
        res.scattered_ray = Ray(rec.point + rec.normal * 1e-4, normalize(scattered_dir));
        res.attenuation = albedo_;
        return res;
    }

private:
    Color albedo_;
    double roughness_;
};

class Dielectric final : public Material {
public:
    explicit Dielectric(double index_of_refraction, const Color& tint = Color(0.98, 0.99, 1.0))
        : ior_(index_of_refraction), tint_(tint) {}

    MaterialKind kind() const override { return MaterialKind::DIELECTRIC; }

    Color base_albedo(const HitRecord& /*rec*/) const override { return tint_; }
    double ior() const { return ior_; }

    // Exact Snell's law + Total Internal Reflection (TIR) + Schlick Fresnel reflectance
    ScatterResult scatter(const Ray& in_ray,
                          const HitRecord& rec,
                          RNG& rng,
                          bool deterministic) const override {
        double eta_ratio = rec.front_face ? (1.0 / ior_) : ior_;
        Vec3 unit_dir = normalize(in_ray.dir);

        double cos_theta = std::fmin(dot(-unit_dir, rec.normal), 1.0);
        double sin_theta = std::sqrt(std::fmax(0.0, 1.0 - cos_theta * cos_theta));

        bool cannot_refract = (eta_ratio * sin_theta) > 1.0;
        double fresnel_prob = schlick_fresnel(cos_theta, eta_ratio);

        Vec3 out_dir;
        bool reflect_ray = cannot_refract || (!deterministic && fresnel_prob > rng.uniform01());
        if (reflect_ray) {
            out_dir = reflect(unit_dir, rec.normal);
        } else {
            out_dir = refract(unit_dir, rec.normal, eta_ratio);
        }

        // Offset along the chosen side of the surface normal to prevent self-intersection
        Vec3 offset_dir = (dot(out_dir, rec.normal) >= 0.0) ? rec.normal : -rec.normal;

        ScatterResult res;
        res.did_scatter = true;
        res.scattered_ray = Ray(rec.point + offset_dir * 1e-4, normalize(out_dir));
        res.attenuation = tint_;
        return res;
    }

private:
    double ior_;
    Color tint_;
};

class Emissive final : public Material {
public:
    explicit Emissive(const Color& radiance) : radiance_(radiance) {}

    MaterialKind kind() const override { return MaterialKind::EMISSIVE; }

    Color emitted() const override { return radiance_; }
    Color base_albedo(const HitRecord& /*rec*/) const override { return radiance_; }

private:
    Color radiance_;
};

}  // namespace ct
