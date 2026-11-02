#pragma once

#include <cmath>
#include <string>
#include <utility>
#include "chromatrace/vec3.hpp"

namespace ct {

enum class SamplerType {
    UNIFORM,
    RANDOM,
    STRATIFIED
};

inline std::string sampler_name(SamplerType type) {
    switch (type) {
        case SamplerType::UNIFORM: return "uniform";
        case SamplerType::RANDOM: return "random";
        case SamplerType::STRATIFIED: return "stratified";
    }
    return "stratified";
}

class PixelSampler {
public:
    PixelSampler(SamplerType type, int spp) : type_(type), spp_(std::max(1, spp)) {
        grid_n_ = static_cast<int>(std::round(std::sqrt(static_cast<double>(spp_))));
        if (grid_n_ * grid_n_ < spp_) ++grid_n_;
    }

    // Returns subpixel offset (du, dv) in [0, 1)^2 for sample index s
    std::pair<double, double> sample_offset(int s, RNG& rng) const {
        if (type_ == SamplerType::RANDOM) {
            return {rng.uniform01(), rng.uniform01()};
        }
        int sx = s % grid_n_;
        int sy = (s / grid_n_) % grid_n_;
        double inv_n = 1.0 / static_cast<double>(grid_n_);

        if (type_ == SamplerType::UNIFORM) {
            return {(static_cast<double>(sx) + 0.5) * inv_n,
                    (static_cast<double>(sy) + 0.5) * inv_n};
        }
        // STRATIFIED jittered
        return {(static_cast<double>(sx) + rng.uniform01()) * inv_n,
                (static_cast<double>(sy) + rng.uniform01()) * inv_n};
    }

private:
    SamplerType type_;
    int spp_;
    int grid_n_ = 1;
};

}  // namespace ct
