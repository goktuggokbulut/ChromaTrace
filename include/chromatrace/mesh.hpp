#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "chromatrace/triangle.hpp"

namespace ct {

struct MeshTransform {
    double scale = 1.0;
    double yaw_deg = 0.0;
    Vec3 translate{0.0, 0.0, 0.0};
    bool normalize_to_unit_height = true;
    bool seat_on_y_zero = true;
};

struct RawMeshData {
    std::vector<Point3> positions;
    std::vector<Vec3> normals;
    std::vector<std::array<int, 3>> tri_v;
    std::vector<std::array<int, 3>> tri_vn;
};

class ObjMeshLoader {
public:
    static RawMeshData load_raw(const std::string& filepath) {
        std::ifstream in(filepath);
        if (!in.is_open()) {
            throw std::runtime_error("Failed to open OBJ file: " + filepath);
        }

        RawMeshData data;
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream iss(line);
            std::string prefix;
            iss >> prefix;

            if (prefix == "v") {
                double x = 0.0, y = 0.0, z = 0.0;
                iss >> x >> y >> z;
                data.positions.emplace_back(x, y, z);
            } else if (prefix == "vn") {
                double x = 0.0, y = 0.0, z = 0.0;
                iss >> x >> y >> z;
                data.normals.emplace_back(x, y, z);
            } else if (prefix == "f") {
                std::vector<int> v_indices;
                std::vector<int> vn_indices;
                std::string token;
                while (iss >> token) {
                    int vi = 0;
                    int vni = 0;
                    parse_face_token(token, vi, vni);
                    if (vi < 0) vi = static_cast<int>(data.positions.size()) + vi + 1;
                    if (vni < 0) vni = static_cast<int>(data.normals.size()) + vni + 1;
                    v_indices.push_back(vi - 1);
                    vn_indices.push_back(vni - 1);
                }
                // Triangulate polygon fan
                for (size_t i = 1; i + 1 < v_indices.size(); ++i) {
                    data.tri_v.push_back({v_indices[0], v_indices[i], v_indices[i + 1]});
                    data.tri_vn.push_back({vn_indices[0], vn_indices[i], vn_indices[i + 1]});
                }
            }
        }
        return data;
    }

    // 1-to-4 midpoint triangle subdivision for generating high-poly (>10k-20k) benchmark meshes
    static RawMeshData subdivide_once(const RawMeshData& src) {
        RawMeshData dst;
        dst.positions = src.positions;
        dst.normals.clear();  // Recompute smooth area-weighted vertex normals cleanly

        std::map<std::pair<int, int>, int> midpoint_cache;
        auto get_midpoint = [&](int a, int b) -> int {
            auto key = (a < b) ? std::make_pair(a, b) : std::make_pair(b, a);
            auto it = midpoint_cache.find(key);
            if (it != midpoint_cache.end()) return it->second;
            Point3 mid = 0.5 * (dst.positions[a] + dst.positions[b]);
            int idx = static_cast<int>(dst.positions.size());
            dst.positions.push_back(mid);
            midpoint_cache[key] = idx;
            return idx;
        };

        dst.tri_v.reserve(src.tri_v.size() * 4);
        dst.tri_vn.reserve(src.tri_v.size() * 4);

        for (const auto& tri : src.tri_v) {
            int i0 = tri[0], i1 = tri[1], i2 = tri[2];
            int m01 = get_midpoint(i0, i1);
            int m12 = get_midpoint(i1, i2);
            int m20 = get_midpoint(i2, i0);

            std::array<std::array<int, 3>, 4> sub = {{
                {i0, m01, m20},
                {m01, i1, m12},
                {m20, m12, i2},
                {m01, m12, m20}
            }};
            for (const auto& st : sub) {
                dst.tri_v.push_back(st);
                dst.tri_vn.push_back({-1, -1, -1});
            }
        }
        return dst;
    }

    static size_t append_mesh(const RawMeshData& raw,
                              const MeshTransform& xform,
                              const std::shared_ptr<Material>& mat,
                              std::vector<HittablePtr>& out_primitives,
                              bool smooth_normals = true) {
        if (raw.positions.empty() || raw.tri_v.empty()) return 0;

        // Compute raw bounding box for optional unit normalization
        AABB raw_box;
        for (const auto& p : raw.positions) raw_box.expand(p);
        Vec3 ext = raw_box.extent();
        double max_dim = std::fmax(ext.x, std::fmax(ext.y, ext.z));
        double norm_scale = (xform.normalize_to_unit_height && max_dim > 1e-12) ? (1.0 / max_dim) : 1.0;
        Point3 raw_center = raw_box.centroid();

        double rad = deg_to_rad(xform.yaw_deg);
        double cs = std::cos(rad);
        double sn = std::sin(rad);

        auto rot_y = [cs, sn](const Vec3& v) {
            return Vec3(cs * v.x + sn * v.z, v.y, -sn * v.x + cs * v.z);
        };

        std::vector<Point3> world_pos(raw.positions.size());
        double min_y = kInf;
        for (size_t i = 0; i < raw.positions.size(); ++i) {
            Vec3 p = (raw.positions[i] - raw_center) * (norm_scale * xform.scale);
            p = rot_y(p);
            world_pos[i] = p;
            min_y = std::fmin(min_y, p.y);
        }

        Vec3 offset = xform.translate;
        if (xform.seat_on_y_zero) {
            offset.y -= min_y;
        }
        for (auto& p : world_pos) {
            p += offset;
        }

        // Check whether file supplied valid vertex normals
        bool has_file_normals = !raw.normals.empty() && raw.tri_vn.size() == raw.tri_v.size();
        if (has_file_normals) {
            for (const auto& vn : raw.tri_vn) {
                if (vn[0] < 0 || vn[1] < 0 || vn[2] < 0 ||
                    vn[0] >= static_cast<int>(raw.normals.size()) ||
                    vn[1] >= static_cast<int>(raw.normals.size()) ||
                    vn[2] >= static_cast<int>(raw.normals.size())) {
                    has_file_normals = false;
                    break;
                }
            }
        }

        // Accumulate area-weighted smooth vertex normals when OBJ lacks vn entries
        std::vector<Vec3> computed_vnormals;
        if (smooth_normals && !has_file_normals) {
            computed_vnormals.assign(world_pos.size(), Vec3(0.0));
            for (const auto& f : raw.tri_v) {
                const Point3& a = world_pos[f[0]];
                const Point3& b = world_pos[f[1]];
                const Point3& c = world_pos[f[2]];
                Vec3 face_area_n = cross(b - a, c - a);  // magnitude = 2 * area
                computed_vnormals[f[0]] += face_area_n;
                computed_vnormals[f[1]] += face_area_n;
                computed_vnormals[f[2]] += face_area_n;
            }
            for (auto& n : computed_vnormals) {
                n = normalize(n);
            }
        }

        size_t added = 0;
        out_primitives.reserve(out_primitives.size() + raw.tri_v.size());
        for (size_t i = 0; i < raw.tri_v.size(); ++i) {
            const auto& f = raw.tri_v[i];
            if (f[0] < 0 || f[1] < 0 || f[2] < 0 ||
                f[0] >= static_cast<int>(world_pos.size()) ||
                f[1] >= static_cast<int>(world_pos.size()) ||
                f[2] >= static_cast<int>(world_pos.size())) {
                continue;
            }
            const Point3& p0 = world_pos[f[0]];
            const Point3& p1 = world_pos[f[1]];
            const Point3& p2 = world_pos[f[2]];

            // Skip degenerate zero-area triangles
            if (cross(p1 - p0, p2 - p0).length_sq() < 1e-18) continue;

            if (smooth_normals && has_file_normals) {
                const auto& vn = raw.tri_vn[i];
                Vec3 n0 = normalize(rot_y(raw.normals[vn[0]]));
                Vec3 n1 = normalize(rot_y(raw.normals[vn[1]]));
                Vec3 n2 = normalize(rot_y(raw.normals[vn[2]]));
                out_primitives.push_back(std::make_shared<Triangle>(p0, p1, p2, n0, n1, n2, mat, true));
            } else if (smooth_normals) {
                out_primitives.push_back(std::make_shared<Triangle>(
                    p0, p1, p2,
                    computed_vnormals[f[0]], computed_vnormals[f[1]], computed_vnormals[f[2]],
                    mat, true));
            } else {
                out_primitives.push_back(std::make_shared<Triangle>(p0, p1, p2, mat));
            }
            ++added;
        }
        return added;
    }

    static size_t load_into(const std::string& filepath,
                            const MeshTransform& xform,
                            const std::shared_ptr<Material>& mat,
                            std::vector<HittablePtr>& out_primitives,
                            bool smooth_normals = true,
                            int subdivide_levels = 0) {
        RawMeshData raw = load_raw(filepath);
        for (int lv = 0; lv < subdivide_levels; ++lv) {
            raw = subdivide_once(raw);
        }
        return append_mesh(raw, xform, mat, out_primitives, smooth_normals);
    }

    // Procedural icosphere generator for controlled low-poly triangle counts (e.g. 1280 tris)
    static RawMeshData generate_icosphere(int subdivisions) {
        RawMeshData mesh;
        const double phi = (1.0 + std::sqrt(5.0)) * 0.5;
        std::vector<Point3> verts = {
            {-1, phi, 0}, {1, phi, 0}, {-1, -phi, 0}, {1, -phi, 0},
            {0, -1, phi}, {0, 1, phi}, {0, -1, -phi}, {0, 1, -phi},
            {phi, 0, -1}, {phi, 0, 1}, {-phi, 0, -1}, {-phi, 0, 1}
        };
        for (auto& v : verts) v = normalize(v);
        mesh.positions = verts;

        mesh.tri_v = {
            {0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11},
            {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
            {3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9},
            {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1}
        };
        mesh.tri_vn.assign(mesh.tri_v.size(), {-1, -1, -1});

        for (int s = 0; s < subdivisions; ++s) {
            mesh = subdivide_once(mesh);
            for (auto& p : mesh.positions) p = normalize(p);
        }
        return mesh;
    }

private:
    static void parse_face_token(const std::string& token, int& vi, int& vni) {
        vi = 0;
        vni = 0;
        size_t s1 = token.find('/');
        if (s1 == std::string::npos) {
            vi = std::stoi(token);
            return;
        }
        vi = std::stoi(token.substr(0, s1));
        size_t s2 = token.find('/', s1 + 1);
        if (s2 != std::string::npos && s2 + 1 < token.size()) {
            vni = std::stoi(token.substr(s2 + 1));
        }
    }
};

}  // namespace ct
