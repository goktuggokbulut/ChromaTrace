#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "chromatrace/bvh.hpp"
#include "chromatrace/image_io.hpp"
#include "chromatrace/renderer.hpp"
#include "chromatrace/scenes.hpp"

namespace {

void print_usage() {
    std::cout
        << "ChromaTrace - Multi-Threaded CPU Ray Tracing Engine\n"
        << "Usage:\n"
        << "  chromatrace [options]\n\n"
        << "Options:\n"
        << "  --scene <name>       cornell | studio | aa_test | bvh_test | optics | dof\n"
        << "  --width <int>        Image width (default: 800)\n"
        << "  --height <int>       Image height (default: 600)\n"
        << "  --spp <int>          Samples per pixel (default: 16)\n"
        << "  --depth <int>        Max ray recursion depth (default: 8)\n"
        << "  --shadow-spp <int>   Shadow ray samples per hit (default: 1)\n"
        << "  --sampler <type>     uniform | random | stratified (default: stratified)\n"
        << "  --bvh <mode>         naive | midpoint | sah (default: sah)\n"
        << "  --tier <0..3>        BVH test mesh tier: 0=1.2k, 1=4.9k, 2=10.8k, 3=19.8k\n"
        << "  --aperture <float>   Override aperture for dof scene (default: 0.28)\n"
        << "  --threads <int>      Number of worker threads (0 = auto)\n"
        << "  --seed <int>         RNG seed (default: 1337)\n"
        << "  --deterministic      Disable stochastic light/lens/fuzz jitter\n"
        << "  --assets <dir>       Path to assets directory (default: assets)\n"
        << "  --output <file>      Output image path (.png or .ppm)\n"
        << "  --benchmark-aa       Run full Anti-Aliasing convergence benchmark suite\n"
        << "  --benchmark-bvh      Run full BVH acceleration benchmark suite\n"
        << "  --benchmark-threads  Run multi-thread scaling benchmark\n"
        << "  --results-dir <dir>  Output directory for benchmark files (default: results)\n";
}

ct::SamplerType parse_sampler(const std::string& s) {
    if (s == "uniform") return ct::SamplerType::UNIFORM;
    if (s == "random") return ct::SamplerType::RANDOM;
    return ct::SamplerType::STRATIFIED;
}

ct::BVHMode parse_bvh(const std::string& s) {
    if (s == "naive") return ct::BVHMode::NAIVE;
    if (s == "midpoint") return ct::BVHMode::MIDPOINT;
    return ct::BVHMode::SAH;
}

int run_aa_benchmark(const std::string& results_dir) {
    const int W = 400;
    const int H = 300;
    ct::Scene sc = ct::build_aa_test_scene(W, H);

    ct::BVHAccelerator accel;
    accel.build(sc.objects, ct::BVHMode::SAH);
    ct::Renderer renderer;

    std::cout << "[AA Benchmark] Rendering 1024-spp (32x32) ground truth at " << W << "x" << H << "...\n";
    ct::RenderConfig gt_cfg;
    gt_cfg.width = W;
    gt_cfg.height = H;
    gt_cfg.spp = 1024;
    gt_cfg.max_depth = 5;
    gt_cfg.sampler = ct::SamplerType::UNIFORM;
    gt_cfg.bvh_mode = ct::BVHMode::SAH;
    gt_cfg.deterministic = true;
    gt_cfg.seed = 42;

    ct::RenderReport gt_rep;
    ct::ImageBuffer gt_img = renderer.render_with_accel(sc, accel, gt_cfg, gt_rep);
    ct::save_image(results_dir + "/aa_ground_truth_1024spp.png", gt_img, sc.use_reinhard);
    std::cout << "  Ground truth finished in " << std::fixed << std::setprecision(1) << gt_rep.render_time_ms << " ms\n";

    std::ofstream csv(results_dir + "/aa_benchmark.csv");
    csv << "sampler,spp,mse,psnr_db,render_time_ms\n";

    const std::vector<int> spp_list = {1, 4, 16, 64};
    const std::vector<uint64_t> random_seeds = {101, 202, 303, 404, 505};

    for (int spp : spp_list) {
        // 1. Uniform grid
        {
            ct::RenderConfig cfg = gt_cfg;
            cfg.spp = spp;
            cfg.sampler = ct::SamplerType::UNIFORM;
            ct::RenderReport rep;
            ct::ImageBuffer img = renderer.render_with_accel(sc, accel, cfg, rep);
            auto q = ct::compute_mse_psnr(img, gt_img, sc.use_reinhard);
            csv << "uniform," << spp << "," << std::scientific << std::setprecision(6) << q.mse << ","
                << std::fixed << std::setprecision(4) << q.psnr_db << ","
                << std::setprecision(2) << rep.render_time_ms << "\n";
            ct::save_image(results_dir + "/aa_uniform_" + std::to_string(spp) + "spp.png", img, sc.use_reinhard);
            std::cout << "  uniform    " << std::setw(2) << spp << " spp | MSE=" << std::scientific << q.mse
                      << " | PSNR=" << std::fixed << std::setprecision(2) << q.psnr_db << " dB\n";
        }

        // 2. Random (averaged over 5 independent random seeds)
        {
            double mse_sum = 0.0;
            double psnr_sum = 0.0;
            double time_sum = 0.0;
            for (size_t i = 0; i < random_seeds.size(); ++i) {
                ct::RenderConfig cfg = gt_cfg;
                cfg.spp = spp;
                cfg.sampler = ct::SamplerType::RANDOM;
                cfg.seed = random_seeds[i];
                ct::RenderReport rep;
                ct::ImageBuffer img = renderer.render_with_accel(sc, accel, cfg, rep);
                auto q = ct::compute_mse_psnr(img, gt_img, sc.use_reinhard);
                mse_sum += q.mse;
                psnr_sum += q.psnr_db;
                time_sum += rep.render_time_ms;
                if (i == 0) {
                    ct::save_image(results_dir + "/aa_random_" + std::to_string(spp) + "spp.png", img, sc.use_reinhard);
                }
            }
            double avg_mse = mse_sum / static_cast<double>(random_seeds.size());
            double avg_psnr = psnr_sum / static_cast<double>(random_seeds.size());
            double avg_time = time_sum / static_cast<double>(random_seeds.size());
            csv << "random," << spp << "," << std::scientific << std::setprecision(6) << avg_mse << ","
                << std::fixed << std::setprecision(4) << avg_psnr << ","
                << std::setprecision(2) << avg_time << "\n";
            std::cout << "  random(5x) " << std::setw(2) << spp << " spp | MSE=" << std::scientific << avg_mse
                      << " | PSNR=" << std::fixed << std::setprecision(2) << avg_psnr << " dB\n";
        }

        // 3. Stratified Jittered (also averaged over 5 seeds for fair variance comparison)
        {
            double mse_sum = 0.0;
            double psnr_sum = 0.0;
            double time_sum = 0.0;
            for (size_t i = 0; i < random_seeds.size(); ++i) {
                ct::RenderConfig cfg = gt_cfg;
                cfg.spp = spp;
                cfg.sampler = ct::SamplerType::STRATIFIED;
                cfg.seed = random_seeds[i];
                ct::RenderReport rep;
                ct::ImageBuffer img = renderer.render_with_accel(sc, accel, cfg, rep);
                auto q = ct::compute_mse_psnr(img, gt_img, sc.use_reinhard);
                mse_sum += q.mse;
                psnr_sum += q.psnr_db;
                time_sum += rep.render_time_ms;
                if (i == 0) {
                    ct::save_image(results_dir + "/aa_stratified_" + std::to_string(spp) + "spp.png", img, sc.use_reinhard);
                }
            }
            double avg_mse = mse_sum / static_cast<double>(random_seeds.size());
            double avg_psnr = psnr_sum / static_cast<double>(random_seeds.size());
            double avg_time = time_sum / static_cast<double>(random_seeds.size());
            csv << "stratified," << spp << "," << std::scientific << std::setprecision(6) << avg_mse << ","
                << std::fixed << std::setprecision(4) << avg_psnr << ","
                << std::setprecision(2) << avg_time << "\n";
            std::cout << "  stratified " << std::setw(2) << spp << " spp | MSE=" << std::scientific << avg_mse
                      << " | PSNR=" << std::fixed << std::setprecision(2) << avg_psnr << " dB\n";
        }
    }

    csv.close();
    std::cout << "[AA Benchmark] Saved results to " << results_dir << "/aa_benchmark.csv\n";
    return 0;
}

int run_bvh_benchmark(const std::string& assets_dir, const std::string& results_dir) {
    const int W = 800;
    const int H = 600;
    ct::Renderer renderer;

    std::ofstream csv(results_dir + "/bvh_benchmark.csv");
    csv << "tier,label,primitives,mode,build_ms,render_ms,speedup_vs_naive,aabb_tests,prim_tests,node_count,memory_kb\n";

    struct TierSpec {
        int id;
        std::string label;
    };
    const std::vector<TierSpec> tiers = {
        {0, "Icosphere (1.3k)"},
        {1, "Stanford Bunny (5.0k)"},
        {2, "Bunny + Spot (10.8k)"},
        {3, "Bunny HD (19.9k)"}
    };

    const std::vector<ct::BVHMode> modes = {
        ct::BVHMode::NAIVE,
        ct::BVHMode::MIDPOINT,
        ct::BVHMode::SAH
    };

    std::cout << "[BVH Benchmark] Fixed viewpoint " << W << "x" << H << " at 1 spp across 4 mesh tiers:\n";

    for (const auto& t : tiers) {
        ct::Scene sc = ct::build_bvh_test_scene(W, H, assets_dir, t.id);
        double naive_render_ms = 0.0;

        for (auto mode : modes) {
            ct::RenderConfig cfg;
            cfg.width = W;
            cfg.height = H;
            cfg.spp = 1;
            cfg.max_depth = 3;
            cfg.sampler = ct::SamplerType::UNIFORM;
            cfg.bvh_mode = mode;
            cfg.deterministic = true;

            ct::RenderReport rep;
            ct::ImageBuffer img = renderer.render(sc, cfg, rep);

            if (mode == ct::BVHMode::NAIVE) {
                naive_render_ms = rep.render_time_ms;
            }
            if (mode == ct::BVHMode::SAH && t.id == 2) {
                ct::save_image(results_dir + "/bvh_tier2_bunny_spot_800x600.png", img, sc.use_reinhard);
            }

            double speedup = (rep.render_time_ms > 1e-6) ? (naive_render_ms / rep.render_time_ms) : 1.0;
            double mem_kb = static_cast<double>(rep.bvh_memory_bytes) / 1024.0;

            csv << t.id << ",\"" << t.label << "\"," << rep.primitive_count << ","
                << ct::bvh_mode_name(mode) << ","
                << std::fixed << std::setprecision(3) << rep.bvh_build_ms << ","
                << std::setprecision(2) << rep.render_time_ms << ","
                << std::setprecision(2) << speedup << ","
                << rep.aabb_tests << "," << rep.prim_tests << ","
                << rep.bvh_node_count << "," << std::setprecision(2) << mem_kb << "\n";

            std::cout << "  " << std::left << std::setw(22) << t.label
                      << " | " << std::setw(8) << ct::bvh_mode_name(mode)
                      << " | build=" << std::right << std::setw(7) << std::fixed << std::setprecision(2) << rep.bvh_build_ms << " ms"
                      << " | render=" << std::setw(9) << rep.render_time_ms << " ms"
                      << " | speedup=" << std::setw(7) << speedup << "x"
                      << " | prim_tests=" << rep.prim_tests << "\n";
        }
    }

    csv.close();
    std::cout << "[BVH Benchmark] Saved results to " << results_dir << "/bvh_benchmark.csv\n";
    return 0;
}

int run_thread_benchmark(const std::string& assets_dir, const std::string& results_dir) {
    const int W = 800;
    const int H = 600;
    ct::Scene sc = ct::build_cornell_scene(W, H, assets_dir);

    ct::BVHAccelerator accel;
    accel.build(sc.objects, ct::BVHMode::SAH);
    ct::Renderer renderer;

    std::ofstream csv(results_dir + "/thread_scaling.csv");
    csv << "threads,spp,render_ms,speedup,efficiency_pct\n";

    std::cout << "[Thread Scaling Benchmark] Cornell Box + Bunny at " << W << "x" << H << ":\n";

    const std::vector<int> spp_modes = {1, 16};
    const std::vector<int> thread_counts = {1, 2, 4, 8};

    for (int spp : spp_modes) {
        double t1_ms = 0.0;
        for (int nt : thread_counts) {
            ct::RenderConfig cfg;
            cfg.width = W;
            cfg.height = H;
            cfg.spp = spp;
            cfg.max_depth = 6;
            cfg.num_threads = nt;
            cfg.sampler = ct::SamplerType::STRATIFIED;
            cfg.bvh_mode = ct::BVHMode::SAH;

            ct::RenderReport rep;
            renderer.render_with_accel(sc, accel, cfg, rep);
            if (nt == 1) t1_ms = rep.render_time_ms;
            double speedup = t1_ms / rep.render_time_ms;
            double eff = (speedup / static_cast<double>(nt)) * 100.0;

            csv << nt << "," << spp << "," << std::fixed << std::setprecision(2)
                << rep.render_time_ms << "," << speedup << "," << eff << "\n";

            std::cout << "  SPP=" << std::setw(2) << spp
                      << " | threads=" << nt
                      << " | time=" << std::setw(8) << rep.render_time_ms << " ms"
                      << " | speedup=" << std::setw(5) << speedup << "x"
                      << " | efficiency=" << std::setw(5) << eff << "%\n";
        }
    }

    csv.close();
    std::cout << "[Thread Scaling Benchmark] Saved results to " << results_dir << "/thread_scaling.csv\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::string scene_name = "cornell";
    std::string assets_dir = "assets";
    std::string results_dir = "results";
    std::string output_path = "render.png";
    int tier = 2;
    double aperture_override = 0.28;
    bool bench_aa = false;
    bool bench_bvh = false;
    bool bench_threads = false;

    ct::RenderConfig cfg;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need_val = [&](const std::string& flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value after " << flag << "\n";
                std::exit(1);
            }
            return argv[++i];
        };

        if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (arg == "--scene") {
            scene_name = need_val(arg);
        } else if (arg == "--width") {
            cfg.width = std::stoi(need_val(arg));
        } else if (arg == "--height") {
            cfg.height = std::stoi(need_val(arg));
        } else if (arg == "--spp") {
            cfg.spp = std::stoi(need_val(arg));
        } else if (arg == "--depth") {
            cfg.max_depth = std::stoi(need_val(arg));
        } else if (arg == "--shadow-spp") {
            cfg.shadow_samples = std::stoi(need_val(arg));
        } else if (arg == "--sampler") {
            cfg.sampler = parse_sampler(need_val(arg));
        } else if (arg == "--bvh") {
            cfg.bvh_mode = parse_bvh(need_val(arg));
        } else if (arg == "--tier") {
            tier = std::stoi(need_val(arg));
        } else if (arg == "--aperture") {
            aperture_override = std::stod(need_val(arg));
        } else if (arg == "--threads") {
            cfg.num_threads = std::stoi(need_val(arg));
        } else if (arg == "--seed") {
            cfg.seed = static_cast<uint64_t>(std::stoull(need_val(arg)));
        } else if (arg == "--deterministic") {
            cfg.deterministic = true;
        } else if (arg == "--assets") {
            assets_dir = need_val(arg);
        } else if (arg == "--output") {
            output_path = need_val(arg);
        } else if (arg == "--results-dir") {
            results_dir = need_val(arg);
        } else if (arg == "--benchmark-aa") {
            bench_aa = true;
        } else if (arg == "--benchmark-bvh") {
            bench_bvh = true;
        } else if (arg == "--benchmark-threads") {
            bench_threads = true;
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            print_usage();
            return 1;
        }
    }

    try {
        if (bench_aa) return run_aa_benchmark(results_dir);
        if (bench_bvh) return run_bvh_benchmark(assets_dir, results_dir);
        if (bench_threads) return run_thread_benchmark(assets_dir, results_dir);

        ct::Scene sc;
        if (scene_name == "cornell") {
            sc = ct::build_cornell_scene(cfg.width, cfg.height, assets_dir);
        } else if (scene_name == "studio") {
            sc = ct::build_studio_scene(cfg.width, cfg.height, assets_dir);
        } else if (scene_name == "aa_test") {
            sc = ct::build_aa_test_scene(cfg.width, cfg.height);
        } else if (scene_name == "bvh_test") {
            sc = ct::build_bvh_test_scene(cfg.width, cfg.height, assets_dir, tier);
        } else if (scene_name == "optics") {
            sc = ct::build_optics_materials_scene(cfg.width, cfg.height);
        } else if (scene_name == "dof") {
            sc = ct::build_dof_shadows_scene(cfg.width, cfg.height, aperture_override);
        } else {
            std::cerr << "Unknown scene: " << scene_name << "\n";
            return 1;
        }

        ct::Renderer renderer;
        ct::RenderReport rep;
        std::cout << "Rendering scene='" << scene_name << "' " << cfg.width << "x" << cfg.height
                  << " | spp=" << cfg.spp
                  << " | sampler=" << ct::sampler_name(cfg.sampler)
                  << " | bvh=" << ct::bvh_mode_name(cfg.bvh_mode) << "\n";

        ct::ImageBuffer img = renderer.render(sc, cfg, rep);
        ct::save_image(output_path, img, sc.use_reinhard);

        std::cout << "Done! Primitives=" << rep.primitive_count
                  << " | BVH Build=" << std::fixed << std::setprecision(2) << rep.bvh_build_ms << " ms"
                  << " | Render=" << rep.render_time_ms << " ms"
                  << " | Threads=" << rep.threads_used
                  << " | AABB tests=" << rep.aabb_tests
                  << " | Prim tests=" << rep.prim_tests
                  << " | Output=" << output_path << "\n";
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << "\n";
        return 1;
    }

    return 0;
}
