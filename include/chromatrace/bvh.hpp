#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include "chromatrace/aabb.hpp"
#include "chromatrace/hittable.hpp"

namespace ct {

enum class BVHMode {
    NAIVE,
    MIDPOINT,
    SAH
};

inline std::string bvh_mode_name(BVHMode mode) {
    switch (mode) {
        case BVHMode::NAIVE: return "naive";
        case BVHMode::MIDPOINT: return "midpoint";
        case BVHMode::SAH: return "sah";
    }
    return "midpoint";
}

struct BVHBuildMetrics {
    BVHMode mode = BVHMode::MIDPOINT;
    size_t primitive_count = 0;
    size_t node_count = 0;
    size_t leaf_count = 0;
    size_t max_depth = 0;
    size_t memory_bytes = 0;
    double build_time_ms = 0.0;
};

// Compact flat BVH node stored in contiguous vector for cache locality
struct FlatBVHNode {
    AABB bbox;
    uint32_t left_child = 0;
    uint32_t right_child = 0;
    uint32_t first_prim = 0;
    uint32_t prim_count = 0;

    bool is_leaf() const { return prim_count > 0; }
};

class BVHAccelerator final : public Hittable {
public:
    BVHAccelerator() = default;

    void build(std::vector<HittablePtr> primitives, BVHMode mode, uint32_t max_leaf_size = 2) {
        auto t0 = std::chrono::steady_clock::now();

        mode_ = mode;
        max_leaf_size_ = std::max<uint32_t>(1, max_leaf_size);
        primitives_ = std::move(primitives);
        nodes_.clear();

        metrics_ = BVHBuildMetrics{};
        metrics_.mode = mode_;
        metrics_.primitive_count = primitives_.size();

        if (primitives_.empty()) {
            world_bbox_ = AABB(Point3(0.0), Point3(0.0));
            return;
        }

        // Precompute primitive bounding boxes and centroids
        prim_boxes_.resize(primitives_.size());
        prim_centroids_.resize(primitives_.size());
        world_bbox_ = AABB();
        for (size_t i = 0; i < primitives_.size(); ++i) {
            prim_boxes_[i] = primitives_[i]->bounding_box();
            prim_centroids_[i] = prim_boxes_[i].centroid();
            world_bbox_.expand(prim_boxes_[i]);
        }

        if (mode_ != BVHMode::NAIVE) {
            nodes_.reserve(2 * primitives_.size());
            build_recursive(0, static_cast<uint32_t>(primitives_.size()), 1);
        }

        auto t1 = std::chrono::steady_clock::now();
        metrics_.build_time_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        metrics_.node_count = nodes_.size();
        metrics_.memory_bytes = nodes_.capacity() * sizeof(FlatBVHNode) +
                                primitives_.capacity() * sizeof(HittablePtr);
    }

    bool hit(const Ray& ray, double t_min, double t_max,
             HitRecord& rec, TraversalCounters* counters = nullptr) const override {
        if (primitives_.empty()) return false;

        if (mode_ == BVHMode::NAIVE) {
            bool hit_any = false;
            double closest = t_max;
            HitRecord temp;
            for (const auto& prim : primitives_) {
                if (prim->hit(ray, t_min, closest, temp, counters)) {
                    hit_any = true;
                    closest = temp.t;
                    rec = temp;
                }
            }
            return hit_any;
        }

        // Iterative stack-based BVH traversal (avoids recursion overhead)
        uint32_t stack[64];
        int sp = 0;
        stack[sp++] = 0;

        bool hit_any = false;
        double closest = t_max;
        HitRecord temp;

        while (sp > 0) {
            const FlatBVHNode& node = nodes_[stack[--sp]];
            if (counters) ++counters->aabb_tests;
            if (!node.bbox.hit(ray, t_min, closest)) continue;

            if (node.is_leaf()) {
                for (uint32_t i = 0; i < node.prim_count; ++i) {
                    if (primitives_[node.first_prim + i]->hit(ray, t_min, closest, temp, counters)) {
                        hit_any = true;
                        closest = temp.t;
                        rec = temp;
                    }
                }
            } else {
                // Push children (visit nearer child first using centroid/box distance heuristic)
                const FlatBVHNode& left = nodes_[node.left_child];
                const FlatBVHNode& right = nodes_[node.right_child];
                double d_left = dot(left.bbox.centroid() - ray.origin, ray.dir);
                double d_right = dot(right.bbox.centroid() - ray.origin, ray.dir);
                if (d_left < d_right) {
                    stack[sp++] = node.right_child;
                    stack[sp++] = node.left_child;
                } else {
                    stack[sp++] = node.left_child;
                    stack[sp++] = node.right_child;
                }
            }
        }
        return hit_any;
    }

    // Fast shadow ray occlusion query (exits on first hit)
    bool hit_any(const Ray& ray, double t_min, double t_max,
                 TraversalCounters* counters = nullptr) const {
        if (primitives_.empty()) return false;
        HitRecord dummy;

        if (mode_ == BVHMode::NAIVE) {
            for (const auto& prim : primitives_) {
                if (prim->hit(ray, t_min, t_max, dummy, counters)) return true;
            }
            return false;
        }

        uint32_t stack[64];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const FlatBVHNode& node = nodes_[stack[--sp]];
            if (counters) ++counters->aabb_tests;
            if (!node.bbox.hit(ray, t_min, t_max)) continue;

            if (node.is_leaf()) {
                for (uint32_t i = 0; i < node.prim_count; ++i) {
                    if (primitives_[node.first_prim + i]->hit(ray, t_min, t_max, dummy, counters)) {
                        return true;
                    }
                }
            } else {
                stack[sp++] = node.right_child;
                stack[sp++] = node.left_child;
            }
        }
        return false;
    }

    AABB bounding_box() const override { return world_bbox_; }
    size_t primitive_count() const override { return primitives_.size(); }
    const BVHBuildMetrics& metrics() const { return metrics_; }

private:
    uint32_t build_recursive(uint32_t start, uint32_t end, size_t depth) {
        if (depth > metrics_.max_depth) metrics_.max_depth = depth;

        uint32_t node_idx = static_cast<uint32_t>(nodes_.size());
        nodes_.emplace_back();

        AABB bounds;
        AABB centroid_bounds;
        for (uint32_t i = start; i < end; ++i) {
            bounds.expand(prim_boxes_[i]);
            centroid_bounds.expand(prim_centroids_[i]);
        }
        nodes_[node_idx].bbox = bounds;

        uint32_t count = end - start;
        if (count <= max_leaf_size_ || depth >= 60) {
            nodes_[node_idx].first_prim = start;
            nodes_[node_idx].prim_count = count;
            ++metrics_.leaf_count;
            return node_idx;
        }

        uint32_t mid = start + count / 2;
        if (mode_ == BVHMode::MIDPOINT) {
            mid = partition_midpoint(start, end, centroid_bounds);
        } else if (mode_ == BVHMode::SAH) {
            mid = partition_sah(start, end, bounds, centroid_bounds);
        }

        // Guard against degenerate partition
        if (mid == start || mid == end) {
            mid = start + count / 2;
        }

        uint32_t left_idx = build_recursive(start, mid, depth + 1);
        uint32_t right_idx = build_recursive(mid, end, depth + 1);
        nodes_[node_idx].left_child = left_idx;
        nodes_[node_idx].right_child = right_idx;
        nodes_[node_idx].prim_count = 0;
        return node_idx;
    }

    void swap_prim(uint32_t a, uint32_t b) {
        std::swap(primitives_[a], primitives_[b]);
        std::swap(prim_boxes_[a], prim_boxes_[b]);
        std::swap(prim_centroids_[a], prim_centroids_[b]);
    }

    uint32_t partition_midpoint(uint32_t start, uint32_t end, const AABB& centroid_bounds) {
        int axis = centroid_bounds.longest_axis();
        double min_c = centroid_bounds.min_pt[axis];
        double max_c = centroid_bounds.max_pt[axis];

        if (max_c - min_c < 1e-8) {
            return start + (end - start) / 2;
        }

        double split_pos = 0.5 * (min_c + max_c);
        uint32_t i = start;
        uint32_t j = end;
        while (i < j) {
            if (prim_centroids_[i][axis] < split_pos) {
                ++i;
            } else {
                --j;
                swap_prim(i, j);
            }
        }
        return i;
    }

    uint32_t partition_sah(uint32_t start, uint32_t end, const AABB&, const AABB& centroid_bounds) {
        // TODO: implement binned SAH split
        return partition_midpoint(start, end, centroid_bounds);
    }

    BVHMode mode_ = BVHMode::MIDPOINT;
    uint32_t max_leaf_size_ = 2;
    std::vector<HittablePtr> primitives_;
    std::vector<AABB> prim_boxes_;
    std::vector<Point3> prim_centroids_;
    std::vector<FlatBVHNode> nodes_;
    AABB world_bbox_;
    BVHBuildMetrics metrics_;
};

}  // namespace ct
