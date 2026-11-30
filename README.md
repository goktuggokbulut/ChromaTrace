# ChromaTrace

A modular, multi threaded CPU ray tracing engine written in modern C++17 with Bounding Volume Hierarchy (BVH) spatial acceleration, physically inspired optical materials, thin lens depth of field, finite area soft shadows and an empirical anti-aliasing benchmark suite.

Developed for CS 4361 Computer Graphics (Fall 2026) at the University of Texas at Dallas.

Team Members:
- Reid Lemons (UTD NetID: `RHL210002`)
- Sureyya Goktug Gokbulut (UTD NetID: `dal742650`)

---

## Core Features

1. Geometric Primitives & Custom `.obj` Pipeline:
   - Analytic spheres (`Sphere`), planar quads (`PlanarQuad`) and oriented 3D boxes.
   - Zero-dependency `.obj` mesh loader (`ObjMeshLoader`) supporting `v`, `vn` and polygon-fan `f` records, with automatic area-weighted smooth vertex normal computation for meshes without stored normals (e.g., Stanford Bunny) and 1-to-4 midpoint subdivision for high-poly benchmarking.
   - Moller-Trumbore ray-triangle intersection (`Triangle`) with barycentric smooth vertex normal interpolation.
2. BVH Spatial Acceleration (`BVHAccelerator`):
   - Contiguous flat-array BVH (`FlatBVHNode`) with iterative stack traversal and near-child ordering.
   - Three selectable modes: Naive brute-force linear scan ($O(N)$), Midpoint spatial split along the longest centroid axis and SAH (Surface Area Heuristic, 12-bucket binning across all three axes).
   - Built-in profiler tracking build time, node count, memory footprint and exact per-ray AABB and primitive intersection counts without atomic contention.
3. Physically-Inspired Material System:
   - Lambertian diffuse surfaces (solid albedo and procedural 3D checkerboard) with direct area lighting and optional one-bounce diffuse color bleeding.
   - Metallic Conductors (`Metal`) with configurable roughness/fuzz (`0.0 <= fuzz <= 1.0`).
   - Dielectric Media (`Dielectric`, e.g., glass `n = 1.5` and water `n = 1.33`) implementing Snell's Law, Total Internal Reflection (TIR) and Schlick's Fresnel reflectance approximation.
   - Emissive Area Emitters (`Emissive`) paired with rectangular and spherical `AreaLight` sources for soft penumbra shadows.
4. Thin-Lens Camera Optics & Sampling Engine:
   - Thin-lens camera (`ThinLensCamera`) with adjustable aperture and focal distance for photographic Depth of Field (DoF).
   - Sub-pixel samplers (`PixelSampler`): Uniform Grid, Random (seeded) and Stratified Jittered.
5. Cross-Platform Multi-Threading & Image I/O:
   - Dynamic scanline work queue via `std::thread` and `std::atomic<int>` with per-row deterministic RNG seeding.
   - Built-in zero-dependency `.png` and binary `.ppm` writers (`image_io.hpp`).

---

## Project Layout

```text
ChromaTrace/
├── CMakeLists.txt
├── README.md
├── assets/
│   └── models/
│       ├── bunny.obj             # Stanford Bunny (4,968 triangles)
│       └── spot.obj              # Spot the Cow (5,856 triangles)
├── include/
│   └── chromatrace/
│       ├── aabb.hpp              # Axis-Aligned Bounding Box + slab intersection
│       ├── bvh.hpp               # Flat BVH (Naive, Midpoint and 12-bin SAH)
│       ├── camera.hpp            # Thin-lens Depth of Field camera
│       ├── hittable.hpp          # HitRecord, TraversalCounters and Hittable interface
│       ├── image_io.hpp          # Zero-dependency PNG/PPM writer + MSE/PSNR metrics
│       ├── light.hpp             # Quad and spherical AreaLight emitters
│       ├── material.hpp          # Lambertian, Metal, Dielectric and Emissive materials
│       ├── mesh.hpp              # Custom OBJ loader, smooth normals and subdivision
│       ├── quad.hpp              # PlanarQuad primitive and rotated box helper
│       ├── ray.hpp               # Ray with precomputed inverse direction
│       ├── renderer.hpp          # Multi-threaded scanline renderer and ray transport
│       ├── sampler.hpp           # Uniform, Random and Stratified pixel samplers
│       ├── scenes.hpp            # Cornell Box, Studio, AA, BVH, Optics and DoF scenes
│       ├── sphere.hpp            # Analytic sphere intersection
│       ├── triangle.hpp          # Moller-Trumbore with smooth normal interpolation
│       └── vec3.hpp              # 3D vector math, Snell/Schlick helpers and RNG
├── src/
│   └── main.cpp                  # CLI entrypoint and automated benchmark harnesses
├── scripts/
│   └── run_benchmarks_and_plots.py
└── results/                      # Benchmark CSVs, Matplotlib charts and showcase PNGs
```

---

## Build Instructions

### Prerequisites
- C++17 compatible compiler (Clang, GCC or MSVC)
- CMake 3.16 or newer
- Optional: Python 3 with `numpy`, `matplotlib` and `pillow` to regenerate plots

### macOS / Linux

```bash
cd ChromaTrace
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
cmake --build . -j
```

### Windows (Visual Studio / PowerShell)

```powershell
cd ChromaTrace
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

The compiled executable is created at `./build/chromatrace` (or `build\Release\chromatrace.exe` on Windows).

---

## Usage & CLI Reference

Run commands from the `ChromaTrace/` root directory so the default `assets/` and `results/` paths resolve cleanly.

### Render Showcase Scenes

```bash
# Customized Cornell Box (1280x720, 64 SPP, Stratified, SAH BVH)
./build/chromatrace --scene cornell --width 1280 --height 720 --spp 64 --depth 8 --shadow-spp 2 \
  --sampler stratified --bvh sah --output results/showcase_cornell_box_1280x720.png

# Multi-Material High-Poly Mesh Studio (Bunny + Spot, Thin-Lens DoF, Dual Area Lights)
./build/chromatrace --scene studio --width 1280 --height 720 --spp 64 --depth 8 --shadow-spp 2 \
  --sampler stratified --bvh sah --output results/showcase_mesh_studio_1280x720.png

# Optical Material Verification (Glass n=1.5, Hollow TIR Bubble, Water n=1.33, Metal Fuzz 0..1)
./build/chromatrace --scene optics --width 1280 --height 720 --spp 48 --depth 10 --shadow-spp 2 \
  --output results/optics_refraction_roughness.png

# Depth of Field & Soft Area Shadow Comparison
./build/chromatrace --scene dof --width 1024 --height 576 --spp 64 --aperture 0.28 \
  --output results/optics_dof_soft_shadows.png
./build/chromatrace --scene dof --width 1024 --height 576 --spp 32 --aperture 0.0 \
  --output results/optics_pinhole_no_dof.png
```

### Reproduce Quantitative Benchmarks & Plots

```bash
# 1. Anti-Aliasing Convergence Study (1, 4, 16, 64 SPP vs 1024-SPP ground truth)
./build/chromatrace --benchmark-aa --results-dir results

# 2. BVH Acceleration Benchmark (Naive vs Midpoint vs SAH across 1.3k to 19.9k triangles)
./build/chromatrace --benchmark-bvh --assets assets --results-dir results

# 3. CPU Thread Scaling Benchmark (1, 2, 4 and 8 threads at 800x600)
./build/chromatrace --benchmark-threads --assets assets --results-dir results

# 4. Generate benchmark charts and zoomed comparison panels
python3 scripts/run_benchmarks_and_plots.py
```

---

## Key Measured Results (Apple Silicon 8-Core CPU)

### BVH Speedup at 800x600 (1 SPP)

| Scene Tier | Primitives | Naive Time | Midpoint BVH | Midpoint Speedup | SAH BVH | SAH Speedup |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| Icosphere (Low-Poly) | 1,281 | 2,761.8 ms | 56.4 ms | 48.95x | 34.9 ms | 79.25x |
| Stanford Bunny | 4,969 | 8,886.0 ms | 63.0 ms | 141.03x | 41.2 ms | 215.55x |
| Bunny + Spot (>10k goal) | 10,825 | 21,478.6 ms | 69.7 ms | 308.39x | 55.0 ms | 390.89x |
| Subdivided Bunny HD | 19,873 | 42,278.7 ms | 53.0 ms | 798.17x | 37.9 ms | 1,116.59x |

### Anti-Aliasing Convergence (PSNR vs 1024-SPP Ground Truth)

| Sampler | 1 SPP | 4 SPP | 16 SPP | 64 SPP |
| :--- | ---: | ---: | ---: | ---: |
| Uniform Grid | 22.54 dB | 29.30 dB | 35.91 dB | 42.33 dB |
| Random (5-seed avg) | 20.85 dB | 26.94 dB | 33.24 dB | 39.28 dB |
| Stratified Jittered (5-seed avg) | 20.85 dB | 29.06 dB | 37.82 dB | 46.31 dB |

### Multi-Thread Preview Performance (800x600 Cornell Box + Bunny)
- 1-SPP Preview (8 threads): 0.18 seconds (178.7 ms, well under the 15-second proposal target).
- 16-SPP Render (8 threads): 4.09 seconds (5.51x speedup over single-threaded 22.52 s).
