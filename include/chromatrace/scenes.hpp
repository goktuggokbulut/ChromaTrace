#pragma once

#include <cmath>
#include <memory>
#include <string>
#include "chromatrace/light.hpp"
#include "chromatrace/material.hpp"
#include "chromatrace/mesh.hpp"
#include "chromatrace/quad.hpp"
#include "chromatrace/renderer.hpp"
#include "chromatrace/sphere.hpp"

namespace ct {

inline Scene build_cornell_scene(int width, int height, const std::string& assets_dir) {
    Scene sc;
    sc.use_sky_gradient = false;
    sc.background_bottom = Color(0.02, 0.02, 0.03);
    sc.ambient_strength = 0.08;
    sc.enable_indirect_diffuse = true;
    sc.use_reinhard = true;

    double aspect = static_cast<double>(width) / static_cast<double>(height);
    sc.camera = ThinLensCamera(
        Point3(0.0, 2.5, 7.6),
        Point3(0.0, 2.4, 0.0),
        Vec3(0.0, 1.0, 0.0),
        40.0,
        aspect,
        0.03,  // Subtle lens aperture
        7.8
    );

    auto white = std::make_shared<Lambertian>(Color(0.76, 0.75, 0.72));
    auto red = std::make_shared<Lambertian>(Color(0.72, 0.14, 0.12));
    auto green = std::make_shared<Lambertian>(Color(0.14, 0.56, 0.19));
    auto brushed_metal = std::make_shared<Metal>(Color(0.86, 0.88, 0.92), 0.14);
    auto gold_metal = std::make_shared<Metal>(Color(0.92, 0.72, 0.28), 0.18);
    auto glass = std::make_shared<Dielectric>(1.5, Color(0.97, 0.99, 1.0));
    auto light_mat = std::make_shared<Emissive>(Color(6.0, 5.7, 5.1));

    // Room bounds: x in [-3.2, 3.2], y in [0.0, 5.0], z in [-3.0, 3.0]
    // Floor
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-3.2, 0.0, 3.0), Vec3(6.4, 0.0, 0.0), Vec3(0.0, 0.0, -6.0), white));
    // Ceiling
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-3.2, 5.0, -3.0), Vec3(6.4, 0.0, 0.0), Vec3(0.0, 0.0, 6.0), white));
    // Back wall
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-3.2, 0.0, -3.0), Vec3(6.4, 0.0, 0.0), Vec3(0.0, 5.0, 0.0), white));
    // Left wall (red)
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-3.2, 0.0, 3.0), Vec3(0.0, 0.0, -6.0), Vec3(0.0, 5.0, 0.0), red));
    // Right wall (green)
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(3.2, 0.0, -3.0), Vec3(0.0, 0.0, 6.0), Vec3(0.0, 5.0, 0.0), green));

    // Ceiling rectangular area light panel (emissive geometry + area light emitter)
    Point3 l_corner(-1.1, 4.98, -1.0);
    Vec3 l_u(2.2, 0.0, 0.0);
    Vec3 l_v(0.0, 0.0, 1.8);
    sc.objects.push_back(std::make_shared<PlanarQuad>(l_corner, l_u, l_v, light_mat));
    sc.lights.push_back(AreaLight::make_quad(l_corner, l_u, l_v, Color(1.0, 0.96, 0.88), 26.0));

    // Reflective tall metallic box on back-left
    add_rotated_box(sc.objects, Point3(-1.35, 1.55, -1.05), Vec3(1.5, 3.1, 1.5), 22.0, brushed_metal);

    // Pedestal + refractive glass sphere on front-right
    add_rotated_box(sc.objects, Point3(1.3, 0.45, 0.35), Vec3(1.4, 0.9, 1.4), -16.0, white);
    sc.objects.push_back(std::make_shared<Sphere>(Point3(1.3, 1.65, 0.35), 0.75, glass));

    // Smooth-shaded Stanford Bunny in brushed gold on front-left
    MeshTransform bunny_xf;
    bunny_xf.scale = 1.65;
    bunny_xf.yaw_deg = 28.0;
    bunny_xf.translate = Vec3(-0.35, 0.0, 0.75);
    ObjMeshLoader::load_into(assets_dir + "/models/bunny.obj", bunny_xf, gold_metal, sc.objects, true);

    return sc;
}

inline Scene build_studio_scene(int width, int height, const std::string& assets_dir) {
    Scene sc;
    sc.use_sky_gradient = true;
    sc.background_bottom = Color(0.08, 0.10, 0.14);
    sc.background_top = Color(0.28, 0.38, 0.56);
    sc.ambient_strength = 0.14;
    sc.enable_indirect_diffuse = true;
    sc.use_reinhard = true;

    double aspect = static_cast<double>(width) / static_cast<double>(height);
    Point3 cam_pos(0.0, 2.15, 6.2);
    Point3 target(0.0, 0.95, 0.0);
    double focus_dist = (target - cam_pos).length() - 0.15;

    sc.camera = ThinLensCamera(
        cam_pos,
        target,
        Vec3(0.0, 1.0, 0.0),
        36.0,
        aspect,
        0.10,  // Photographic thin-lens Depth of Field
        focus_dist
    );

    auto floor_mat = std::make_shared<CheckerLambertian>(Color(0.80, 0.80, 0.82), Color(0.24, 0.27, 0.32), 1.0);
    auto backdrop_mat = std::make_shared<Lambertian>(Color(0.16, 0.19, 0.25));
    auto bunny_ceramic = std::make_shared<Lambertian>(Color(0.86, 0.36, 0.24));
    auto spot_gold = std::make_shared<Metal>(Color(0.94, 0.76, 0.32), 0.12);
    auto glass = std::make_shared<Dielectric>(1.5, Color(0.95, 0.99, 1.0));
    auto chrome = std::make_shared<Metal>(Color(0.92, 0.94, 0.98), 0.03);
    auto matte_teal = std::make_shared<Lambertian>(Color(0.18, 0.58, 0.62));
    auto soft_key_mat = std::make_shared<Emissive>(Color(5.5, 5.2, 4.7));
    auto cool_rim_mat = std::make_shared<Emissive>(Color(3.2, 4.0, 5.5));

    // Studio floor and curved-style backdrop wall
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-18.0, 0.0, 18.0), Vec3(36.0, 0.0, 0.0), Vec3(0.0, 0.0, -36.0), floor_mat));
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-18.0, 0.0, -5.2), Vec3(36.0, 0.0, 0.0), Vec3(0.0, 14.0, 0.0), backdrop_mat));

    // Dual studio area lights: warm overhead key quad + cool right-back spherical rim light
    Point3 key_q(-3.2, 5.4, 0.5);
    sc.objects.push_back(std::make_shared<PlanarQuad>(key_q, Vec3(2.8, 0.0, 0.0), Vec3(0.0, 0.0, 2.2), soft_key_mat));
    sc.lights.push_back(AreaLight::make_quad(key_q, Vec3(2.8, 0.0, 0.0), Vec3(0.0, 0.0, 2.2), Color(1.0, 0.94, 0.85), 34.0));

    Point3 rim_center(4.0, 3.8, 2.2);
    sc.objects.push_back(std::make_shared<Sphere>(rim_center, 0.65, cool_rim_mat));
    sc.lights.push_back(AreaLight::make_sphere(rim_center, 0.65, Color(0.74, 0.86, 1.0), 22.0));

    // Center-left hero: Smooth Stanford Bunny (4,968 tris)
    MeshTransform bunny_xf;
    bunny_xf.scale = 2.0;
    bunny_xf.yaw_deg = 22.0;
    bunny_xf.translate = Vec3(-1.15, 0.0, 0.15);
    ObjMeshLoader::load_into(assets_dir + "/models/bunny.obj", bunny_xf, bunny_ceramic, sc.objects, true);

    // Center-right hero: Smooth Spot the Cow (5,856 tris) in brushed gold metal
    MeshTransform spot_xf;
    spot_xf.scale = 1.95;
    spot_xf.yaw_deg = -145.0;
    spot_xf.translate = Vec3(1.25, 0.0, -0.05);
    ObjMeshLoader::load_into(assets_dir + "/models/spot.obj", spot_xf, spot_gold, sc.objects, true);

    // Foreground glass sphere (demonstrates crisp refraction) and background chrome/teal spheres (demonstrate DoF bokeh)
    sc.objects.push_back(std::make_shared<Sphere>(Point3(0.05, 0.55, 1.45), 0.55, glass));
    sc.objects.push_back(std::make_shared<Sphere>(Point3(-2.7, 0.85, -2.1), 0.85, chrome));
    sc.objects.push_back(std::make_shared<Sphere>(Point3(2.6, 0.70, -2.4), 0.70, matte_teal));

    return sc;
}

// High-contrast deterministic geometric scene for Anti-Aliasing Convergence Benchmark
inline Scene build_aa_test_scene(int width, int height) {
    Scene sc;
    sc.use_sky_gradient = false;
    sc.background_bottom = Color(0.05, 0.06, 0.09);
    sc.ambient_strength = 0.25;
    sc.enable_indirect_diffuse = false;
    sc.use_reinhard = false;  // Keep crisp linear contrast for MSE/PSNR edge measurement

    double aspect = static_cast<double>(width) / static_cast<double>(height);
    sc.camera = ThinLensCamera(
        Point3(0.0, 1.6, 5.8),
        Point3(0.0, 0.65, 0.0),
        Vec3(0.0, 1.0, 0.0),
        40.0,
        aspect,
        0.0,  // Pinhole (no stochastic DoF)
        5.8
    );

    auto floor_checker = std::make_shared<CheckerLambertian>(Color(0.95, 0.95, 0.95), Color(0.06, 0.06, 0.08), 3.0);
    auto bright_red = std::make_shared<Lambertian>(Color(0.94, 0.15, 0.12));
    auto bright_yellow = std::make_shared<Lambertian>(Color(0.96, 0.86, 0.14));
    auto bright_cyan = std::make_shared<Lambertian>(Color(0.10, 0.84, 0.92));
    auto pure_white = std::make_shared<Lambertian>(Color(0.96, 0.96, 0.96));
    auto mirror = std::make_shared<Metal>(Color(0.92, 0.92, 0.95), 0.0);

    // High-frequency perspective checkerboard ground plane (classic aliasing stress test)
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-15.0, 0.0, 15.0), Vec3(30.0, 0.0, 0.0), Vec3(0.0, 0.0, -35.0), floor_checker));

    // Thin tilted high-contrast bars and sharp triangles
    sc.objects.push_back(std::make_shared<Triangle>(Point3(-2.4, 0.05, -0.5), Point3(-0.3, 2.35, -0.6), Point3(-2.15, 0.05, -0.5), bright_yellow));
    sc.objects.push_back(std::make_shared<Triangle>(Point3(-2.0, 0.05, -0.5), Point3(-0.05, 2.35, -0.6), Point3(-1.82, 0.05, -0.5), bright_red));
    sc.objects.push_back(std::make_shared<Triangle>(Point3(0.3, 0.05, -0.8), Point3(2.35, 2.25, -0.9), Point3(1.15, 0.05, -0.8), bright_cyan));

    // Thin diagonal white rods
    add_rotated_box(sc.objects, Point3(0.0, 1.05, -1.2), Vec3(0.08, 2.2, 0.08), 35.0, pure_white);
    add_rotated_box(sc.objects, Point3(0.55, 1.05, -1.1), Vec3(0.06, 2.2, 0.06), -28.0, bright_yellow);

    // Crisp silhouette spheres
    sc.objects.push_back(std::make_shared<Sphere>(Point3(-0.75, 0.65, 0.85), 0.65, mirror));
    sc.objects.push_back(std::make_shared<Sphere>(Point3(0.95, 0.55, 1.05), 0.55, bright_red));

    // Single overhead light (sampled deterministically at center when deterministic=true)
    sc.lights.push_back(AreaLight::make_quad(Point3(-1.0, 5.5, 1.5), Vec3(2.0, 0.0, 0.0), Vec3(0.0, 0.0, 2.0), Color(1.0, 1.0, 1.0), 34.0));

    return sc;
}

// BVH Acceleration Benchmark Scene across 4 triangle complexity tiers
inline Scene build_bvh_test_scene(int width, int height, const std::string& assets_dir, int tier) {
    Scene sc;
    sc.use_sky_gradient = true;
    sc.background_bottom = Color(0.10, 0.12, 0.16);
    sc.background_top = Color(0.32, 0.44, 0.62);
    sc.ambient_strength = 0.18;
    sc.enable_indirect_diffuse = false;
    sc.use_reinhard = true;

    double aspect = static_cast<double>(width) / static_cast<double>(height);
    sc.camera = ThinLensCamera(
        Point3(0.0, 1.45, 4.1),
        Point3(0.0, 0.85, 0.0),
        Vec3(0.0, 1.0, 0.0),
        38.0,
        aspect,
        0.0,
        4.1
    );

    auto floor_mat = std::make_shared<CheckerLambertian>(Color(0.75, 0.75, 0.75), Color(0.30, 0.32, 0.36), 1.5);
    auto mesh_mat_a = std::make_shared<Lambertian>(Color(0.84, 0.56, 0.34));
    auto mesh_mat_b = std::make_shared<Lambertian>(Color(0.34, 0.62, 0.78));

    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-10.0, 0.0, 10.0), Vec3(20.0, 0.0, 0.0), Vec3(0.0, 0.0, -20.0), floor_mat));
    sc.lights.push_back(AreaLight::make_sphere(Point3(3.0, 5.0, 4.0), 0.5, Color(1.0, 0.97, 0.92), 42.0));

    if (tier == 0) {
        // Tier 0: 1,280 triangles (3-level procedural icosphere mesh)
        RawMeshData ico = ObjMeshLoader::generate_icosphere(3);
        MeshTransform xf;
        xf.scale = 1.65;
        xf.translate = Vec3(0.0, 0.0, 0.0);
        ObjMeshLoader::append_mesh(ico, xf, mesh_mat_a, sc.objects, true);
    } else if (tier == 1) {
        // Tier 1: 4,968 triangles (Stanford Bunny)
        MeshTransform xf;
        xf.scale = 1.85;
        xf.yaw_deg = 20.0;
        xf.translate = Vec3(0.0, 0.0, 0.0);
        ObjMeshLoader::load_into(assets_dir + "/models/bunny.obj", xf, mesh_mat_a, sc.objects, true, 0);
    } else if (tier == 2) {
        // Tier 2: 10,824 triangles (Stanford Bunny + Spot the Cow -> satisfies >10,000 tris milestone)
        MeshTransform xf_b;
        xf_b.scale = 1.65;
        xf_b.yaw_deg = 25.0;
        xf_b.translate = Vec3(-0.95, 0.0, 0.0);
        ObjMeshLoader::load_into(assets_dir + "/models/bunny.obj", xf_b, mesh_mat_a, sc.objects, true, 0);

        MeshTransform xf_s;
        xf_s.scale = 1.60;
        xf_s.yaw_deg = -140.0;
        xf_s.translate = Vec3(0.95, 0.0, 0.0);
        ObjMeshLoader::load_into(assets_dir + "/models/spot.obj", xf_s, mesh_mat_b, sc.objects, true, 0);
    } else {
        // Tier 3: 19,872 triangles (1-level subdivided Stanford Bunny HD)
        MeshTransform xf;
        xf.scale = 1.85;
        xf.yaw_deg = 20.0;
        xf.translate = Vec3(0.0, 0.0, 0.0);
        ObjMeshLoader::load_into(assets_dir + "/models/bunny.obj", xf, mesh_mat_a, sc.objects, true, 1);
    }

    return sc;
}

// Optical Material Verification Scene: Dielectric Refraction/TIR (n=1.5) + Metal Roughness (fuzz 0..1)
inline Scene build_optics_materials_scene(int width, int height) {
    Scene sc;
    sc.use_sky_gradient = true;
    sc.background_bottom = Color(0.14, 0.16, 0.22);
    sc.background_top = Color(0.42, 0.58, 0.82);
    sc.ambient_strength = 0.16;
    sc.enable_indirect_diffuse = false;
    sc.use_reinhard = true;

    double aspect = static_cast<double>(width) / static_cast<double>(height);
    sc.camera = ThinLensCamera(
        Point3(0.0, 2.65, 7.1),
        Point3(0.0, 1.05, -0.2),
        Vec3(0.0, 1.0, 0.0),
        38.0,
        aspect,
        0.0,
        7.1
    );

    auto floor_checker = std::make_shared<CheckerLambertian>(Color(0.86, 0.86, 0.88), Color(0.18, 0.22, 0.28), 1.5);
    auto wall_checker = std::make_shared<CheckerLambertian>(Color(0.90, 0.28, 0.24), Color(0.92, 0.92, 0.92), 1.2);
    auto shelf_mat = std::make_shared<Lambertian>(Color(0.24, 0.27, 0.33));

    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-16.0, 0.0, 16.0), Vec3(32.0, 0.0, 0.0), Vec3(0.0, 0.0, -32.0), floor_checker));
    // High-contrast striped backdrop behind glass spheres to visually verify Snell refraction inversion and TIR
    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-10.0, 0.0, -3.4), Vec3(20.0, 0.0, 0.0), Vec3(0.0, 6.5, 0.0), wall_checker));

    // Raised display step for the 4 metallic roughness spheres so they are completely unobstructed
    add_rotated_box(sc.objects, Point3(0.0, 0.45, -1.65), Vec3(6.6, 0.90, 1.3), 0.0, shelf_mat);

    // Back row (elevated): 4 Metallic spheres demonstrating roughness attenuation fuzz = 0.0, 0.25, 0.60, 1.0
    double fuzz_vals[4] = {0.0, 0.25, 0.60, 1.0};
    double xs[4] = {-2.25, -0.75, 0.75, 2.25};
    for (int i = 0; i < 4; ++i) {
        auto m = std::make_shared<Metal>(Color(0.92, 0.78, 0.38), fuzz_vals[i]);
        sc.objects.push_back(std::make_shared<Sphere>(Point3(xs[i], 1.52, -1.65), 0.62, m));
    }

    // Front row: Solid glass sphere (n=1.5), Hollow glass bubble (outer r=0.68, inner r=-0.60 for TIR ring), Water sphere (n=1.33)
    auto glass = std::make_shared<Dielectric>(1.5, Color(0.98, 0.99, 1.0));
    auto water = std::make_shared<Dielectric>(1.33, Color(0.90, 0.98, 1.0));
    sc.objects.push_back(std::make_shared<Sphere>(Point3(-1.55, 0.68, 1.35), 0.68, glass));
    sc.objects.push_back(std::make_shared<Sphere>(Point3(0.0, 0.68, 1.35), 0.68, glass));
    sc.objects.push_back(std::make_shared<Sphere>(Point3(0.0, 0.68, 1.35), -0.60, glass));  // Inner inverted normal for hollow glass TIR
    sc.objects.push_back(std::make_shared<Sphere>(Point3(1.55, 0.68, 1.35), 0.68, water));

    sc.lights.push_back(AreaLight::make_quad(Point3(-2.5, 5.5, 2.5), Vec3(5.0, 0.0, 0.0), Vec3(0.0, 0.0, 2.0), Color(1.0, 0.97, 0.92), 45.0));
    return sc;
}

// Depth of Field & Soft Penumbra Area Shadow Showcase Scene
inline Scene build_dof_shadows_scene(int width, int height, double aperture_override = 0.28) {
    Scene sc;
    sc.use_sky_gradient = true;
    sc.background_bottom = Color(0.10, 0.12, 0.18);
    sc.background_top = Color(0.30, 0.45, 0.72);
    sc.ambient_strength = 0.10;
    sc.enable_indirect_diffuse = false;
    sc.use_reinhard = true;

    double aspect = static_cast<double>(width) / static_cast<double>(height);
    Point3 cam_pos(-1.4, 1.6, 5.5);
    Point3 focus_center(0.0, 0.75, 0.0);
    double focus_dist = (focus_center - cam_pos).length();

    sc.camera = ThinLensCamera(
        cam_pos,
        focus_center,
        Vec3(0.0, 1.0, 0.0),
        34.0,
        aspect,
        aperture_override,
        focus_dist
    );

    auto floor_mat = std::make_shared<CheckerLambertian>(Color(0.84, 0.84, 0.84), Color(0.32, 0.34, 0.38), 1.4);
    auto m_front = std::make_shared<Lambertian>(Color(0.85, 0.24, 0.22));
    auto m_focus = std::make_shared<Metal>(Color(0.92, 0.76, 0.30), 0.08);
    auto m_glass = std::make_shared<Dielectric>(1.5);
    auto m_back = std::make_shared<Lambertian>(Color(0.22, 0.56, 0.86));
    auto m_far = std::make_shared<Lambertian>(Color(0.34, 0.74, 0.42));

    sc.objects.push_back(std::make_shared<PlanarQuad>(Point3(-18.0, 0.0, 18.0), Vec3(36.0, 0.0, 0.0), Vec3(0.0, 0.0, -36.0), floor_mat));

    // Diagonal row of spheres across depth to exhibit foreground blur, sharp focal plane and background blur
    sc.objects.push_back(std::make_shared<Sphere>(Point3(-1.3, 0.55, 2.3), 0.55, m_front));  // Foreground (blurred)
    sc.objects.push_back(std::make_shared<Sphere>(Point3(0.0, 0.75, 0.0), 0.75, m_focus));   // In-focus hero (sharp)
    sc.objects.push_back(std::make_shared<Sphere>(Point3(1.15, 0.65, -0.5), 0.65, m_glass)); // Near-focus glass
    sc.objects.push_back(std::make_shared<Sphere>(Point3(1.6, 0.80, -3.2), 0.80, m_back));   // Mid-background (blurred)
    sc.objects.push_back(std::make_shared<Sphere>(Point3(-1.4, 0.90, -5.0), 0.90, m_far));   // Far background (heavily blurred)

    // Large finite-area overhead quad light casting broad penumbra soft shadows
    sc.lights.push_back(AreaLight::make_quad(Point3(-2.5, 4.2, -0.5), Vec3(3.0, 0.0, 0.0), Vec3(0.0, 0.0, 3.0), Color(1.0, 0.96, 0.90), 36.0));
    return sc;
}

}  // namespace ct
