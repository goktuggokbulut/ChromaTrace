#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>
#include "chromatrace/bvh.hpp"
#include "chromatrace/camera.hpp"
#include "chromatrace/image_io.hpp"
#include "chromatrace/light.hpp"
#include "chromatrace/material.hpp"
#include "chromatrace/sampler.hpp"

namespace ct {

struct Scene {
    std::vector<HittablePtr> objects;
    std::vector<AreaLight> lights;
    ThinLensCamera camera;
    Color background_bottom{0.05, 0.06, 0.08};
    Color background_top{0.18, 0.25, 0.40};
    double ambient_strength = 0.08;
    bool use_sky_gradient = true;
    bool enable_indirect_diffuse = false;
    bool use_reinhard = true;
};

struct RenderConfig {
    int width = 800;
    int height = 600;
    int spp = 16;
    int max_depth = 8;
    int shadow_samples = 1;
    int num_threads = 0;  // 0 = hardware_concurrency()
    SamplerType sampler = SamplerType::STRATIFIED;
    BVHMode bvh_mode = BVHMode::SAH;
    uint64_t seed = 1337;
    bool deterministic = false;
    bool quiet = false;
};

struct RenderReport {
    double bvh_build_ms = 0.0;
    double render_time_ms = 0.0;
    uint64_t primary_rays = 0;
    uint64_t total_rays = 0;
    uint64_t aabb_tests = 0;
    uint64_t prim_tests = 0;
    size_t primitive_count = 0;
    size_t bvh_node_count = 0;
    size_t bvh_memory_bytes = 0;
    int threads_used = 1;
};

class Renderer {
public:
    ImageBuffer render(const Scene& scene, const RenderConfig& cfg, RenderReport& out_report) const {
        BVHAccelerator accel;
        accel.build(scene.objects, cfg.bvh_mode);
        return render_with_accel(scene, accel, cfg, out_report);
    }

    ImageBuffer render_with_accel(const Scene& scene,
                                  const BVHAccelerator& accel,
                                  const RenderConfig& cfg,
                                  RenderReport& out_report) const {
        ImageBuffer img(cfg.width, cfg.height);
        PixelSampler sampler(cfg.sampler, cfg.spp);

        int hw_threads = static_cast<int>(std::thread::hardware_concurrency());
        if (hw_threads <= 0) hw_threads = 4;
        int n_threads = (cfg.num_threads > 0) ? cfg.num_threads : hw_threads;
        n_threads = std::min(n_threads, cfg.height);

        std::atomic<int> next_row{0};
        std::vector<TraversalCounters> thread_counters(static_cast<size_t>(n_threads));
        std::vector<uint64_t> thread_rays(static_cast<size_t>(n_threads), 0);

        auto t0 = std::chrono::steady_clock::now();

        auto worker = [&](int tid) {
            TraversalCounters local_counters;
            uint64_t local_rays = 0;

            while (true) {
                int y = next_row.fetch_add(1, std::memory_order_relaxed);
                if (y >= cfg.height) break;

                // Deterministic per-scanline seed so output is reproducible regardless of thread schedule
                uint64_t row_seed = cfg.seed ^ (static_cast<uint64_t>(y + 1) * 0x9E3779B97F4A7C15ULL);
                RNG rng(row_seed);

                for (int x = 0; x < cfg.width; ++x) {
                    Color accum(0.0, 0.0, 0.0);
                    for (int s = 0; s < cfg.spp; ++s) {
                        auto [du, dv] = sampler.sample_offset(s, rng);
                        double u = (static_cast<double>(x) + du) / static_cast<double>(cfg.width);
                        double v = (static_cast<double>(cfg.height - 1 - y) + dv) / static_cast<double>(cfg.height);

                        Ray ray = scene.camera.generate_ray(u, v, rng, cfg.deterministic);
                        Color c = trace_ray(ray, scene, accel, cfg, cfg.max_depth, rng, local_counters, local_rays);
                        if (c.is_finite()) {
                            accum += c;
                        }
                    }
                    img.at(x, y) = accum / static_cast<double>(cfg.spp);
                }
            }

            thread_counters[static_cast<size_t>(tid)] = local_counters;
            thread_rays[static_cast<size_t>(tid)] = local_rays;
        };

        std::vector<std::thread> pool;
        pool.reserve(static_cast<size_t>(n_threads));
        for (int t = 0; t < n_threads; ++t) {
            pool.emplace_back(worker, t);
        }
        for (auto& th : pool) th.join();

        auto t1 = std::chrono::steady_clock::now();

        out_report = RenderReport{};
        out_report.bvh_build_ms = accel.metrics().build_time_ms;
        out_report.render_time_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        out_report.primary_rays = static_cast<uint64_t>(cfg.width) * cfg.height * cfg.spp;
        out_report.primitive_count = accel.metrics().primitive_count;
        out_report.bvh_node_count = accel.metrics().node_count;
        out_report.bvh_memory_bytes = accel.metrics().memory_bytes;
        out_report.threads_used = n_threads;

        for (int t = 0; t < n_threads; ++t) {
            out_report.aabb_tests += thread_counters[static_cast<size_t>(t)].aabb_tests;
            out_report.prim_tests += thread_counters[static_cast<size_t>(t)].prim_tests;
            out_report.total_rays += thread_rays[static_cast<size_t>(t)];
        }

        return img;
    }

private:
    Color evaluate_background(const Ray& ray, const Scene& scene) const {
        if (!scene.use_sky_gradient) return scene.background_bottom;
        Vec3 unit_dir = normalize(ray.dir);
        double t = 0.5 * (unit_dir.y + 1.0);
        return (1.0 - t) * scene.background_bottom + t * scene.background_top;
    }

    Color evaluate_direct_lights(const HitRecord& rec,
                                 const Ray& in_ray,
                                 const Scene& scene,
                                 const BVHAccelerator& accel,
                                 const RenderConfig& cfg,
                                 RNG& rng,
                                 TraversalCounters& counters,
                                 uint64_t& ray_count,
                                 bool specular_only) const {
        Color direct(0.0, 0.0, 0.0);
        Color albedo = rec.mat->base_albedo(rec);
        int n_shadow = cfg.deterministic ? 1 : std::max(1, cfg.shadow_samples);
        Vec3 view_dir = normalize(-in_ray.dir);

        for (const auto& light : scene.lights) {
            Color light_contrib(0.0, 0.0, 0.0);
            for (int k = 0; k < n_shadow; ++k) {
                Point3 lpt = light.sample_point(rng, rec.point, cfg.deterministic);
                Vec3 to_light = lpt - rec.point;
                double dist_sq = to_light.length_sq();
                double dist = std::sqrt(dist_sq);
                if (dist < 1e-5) continue;

                Vec3 ldir = to_light / dist;
                double ndotl = dot(rec.normal, ldir);
                if (ndotl <= 0.0) continue;

                double emitter_cos = 1.0;
                if (light.shape == LightShape::QUAD) {
                    emitter_cos = dot(light.normal, -ldir);
                    if (emitter_cos <= 0.0) continue;
                }

                // Offset shadow origin along surface normal to prevent self-intersection shadow acne
                Ray shadow_ray(rec.point + rec.normal * 1e-3, ldir);
                ++ray_count;
                // Stop slightly before the light plane so the emitting quad itself does not occlude the ray
                double shadow_max = std::fmax(1e-4, dist - 2e-3);
                if (accel.hit_any(shadow_ray, 1e-4, shadow_max, &counters)) {
                    continue;
                }

                double attenuation = light.power * emitter_cos / (dist_sq + 0.35);
                if (!specular_only) {
                    light_contrib += albedo * light.intensity * (ndotl * attenuation);
                } else {
                    // Subtle Blinn-Phong highlight for metallic surfaces
                    Vec3 half_v = normalize(ldir + view_dir);
                    double spec = std::pow(std::fmax(0.0, dot(rec.normal, half_v)), 48.0);
                    light_contrib += albedo * light.intensity * (spec * attenuation * 0.35);
                }
            }
            direct += light_contrib / static_cast<double>(n_shadow);
        }
        return direct;
    }

    Color trace_ray(const Ray& ray,
                    const Scene& scene,
                    const BVHAccelerator& accel,
                    const RenderConfig& cfg,
                    int depth,
                    RNG& rng,
                    TraversalCounters& counters,
                    uint64_t& ray_count) const {
        if (depth <= 0) return Color(0.0, 0.0, 0.0);
        ++ray_count;

        HitRecord rec;
        if (!accel.hit(ray, 1e-4, kInf, rec, &counters)) {
            return evaluate_background(ray, scene);
        }

        if (!rec.mat) return Color(0.0, 0.0, 0.0);

        MaterialKind kind = rec.mat->kind();
        if (kind == MaterialKind::EMISSIVE) {
            return rec.mat->emitted();
        }

        if (kind == MaterialKind::LAMBERTIAN) {
            Color albedo = rec.mat->base_albedo(rec);
            Color direct = evaluate_direct_lights(rec, ray, scene, accel, cfg, rng, counters, ray_count, false);

            // Ambient hemisphere fill
            double hemi = 0.5 * (rec.normal.y + 1.0);
            Color ambient_tint = (1.0 - hemi) * Color(0.45, 0.45, 0.48) + hemi * Color(1.0, 1.0, 1.0);
            Color result = direct + albedo * ambient_tint * scene.ambient_strength;

            // Optional 1-bounce stochastic diffuse indirect illumination for soft color bleeding
            if (scene.enable_indirect_diffuse && !cfg.deterministic && depth == cfg.max_depth) {
                Vec3 bounce_dir = normalize(rec.normal + random_unit_vector(rng));
                if (bounce_dir.near_zero()) bounce_dir = rec.normal;
                Ray indirect_ray(rec.point + rec.normal * 1e-3, bounce_dir);
                Color indirect_col = trace_ray(indirect_ray, scene, accel, cfg, depth - 1, rng, counters, ray_count);
                result += albedo * indirect_col * 0.48;
            }
            return result;
        }

        if (kind == MaterialKind::METAL) {
            Color spec_glint = evaluate_direct_lights(rec, ray, scene, accel, cfg, rng, counters, ray_count, true);
            ScatterResult sc = rec.mat->scatter(ray, rec, rng, cfg.deterministic);
            if (!sc.did_scatter) return spec_glint;
            Color bounced = trace_ray(sc.scattered_ray, scene, accel, cfg, depth - 1, rng, counters, ray_count);
            return spec_glint + sc.attenuation * bounced;
        }

        if (kind == MaterialKind::DIELECTRIC) {
            const auto* diel = static_cast<const Dielectric*>(rec.mat);
            double ior = diel->ior();
            double eta_ratio = rec.front_face ? (1.0 / ior) : ior;
            Vec3 unit_dir = normalize(ray.dir);
            double cos_theta = std::fmin(dot(-unit_dir, rec.normal), 1.0);
            double sin_theta = std::sqrt(std::fmax(0.0, 1.0 - cos_theta * cos_theta));
            bool cannot_refract = (eta_ratio * sin_theta) > 1.0;

            Color tint = diel->base_albedo(rec);

            // Deterministic Fresnel split on shallow bounces yields noise-free glass refraction + reflection
            if (!cannot_refract && (cfg.deterministic || depth >= cfg.max_depth - 1)) {
                double kr = schlick_fresnel(cos_theta, eta_ratio);
                Vec3 refl_dir = normalize(reflect(unit_dir, rec.normal));
                Vec3 refr_dir = normalize(refract(unit_dir, rec.normal, eta_ratio));

                Ray refl_ray(rec.point + rec.normal * 1e-4, refl_dir);
                Ray refr_ray(rec.point - rec.normal * 1e-4, refr_dir);

                Color c_refl = trace_ray(refl_ray, scene, accel, cfg, depth - 1, rng, counters, ray_count);
                Color c_refr = trace_ray(refr_ray, scene, accel, cfg, depth - 1, rng, counters, ray_count);
                return tint * (kr * c_refl + (1.0 - kr) * c_refr);
            }

            // Deeper bounces or TIR use single-ray scatter
            ScatterResult sc = rec.mat->scatter(ray, rec, rng, cfg.deterministic);
            if (!sc.did_scatter) return Color(0.0, 0.0, 0.0);
            return sc.attenuation * trace_ray(sc.scattered_ray, scene, accel, cfg, depth - 1, rng, counters, ray_count);
        }

        return Color(0.0, 0.0, 0.0);
    }
};

}  // namespace ct
