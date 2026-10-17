#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>

namespace ct {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEps = 1e-8;

inline double deg_to_rad(double degrees) {
    return degrees * kPi / 180.0;
}

class RNG {
public:
    explicit RNG(uint64_t seed = 42) : engine_(static_cast<uint32_t>(seed)) {}

    double uniform01() {
        return dist_(engine_);
    }

    double range(double lo, double hi) {
        return lo + (hi - lo) * uniform01();
    }

private:
    std::mt19937 engine_;
    std::uniform_real_distribution<double> dist_{0.0, 1.0};
};

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    explicit constexpr Vec3(double v) : x(v), y(v), z(v) {}

    constexpr Vec3 operator-() const { return Vec3(-x, -y, -z); }

    double operator[](int idx) const {
        return idx == 0 ? x : (idx == 1 ? y : z);
    }

    double& operator[](int idx) {
        return idx == 0 ? x : (idx == 1 ? y : z);
    }

    Vec3& operator+=(const Vec3& o) {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }

    Vec3& operator-=(const Vec3& o) {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }

    Vec3& operator*=(double s) {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }

    Vec3& operator*=(const Vec3& o) {
        x *= o.x;
        y *= o.y;
        z *= o.z;
        return *this;
    }

    Vec3& operator/=(double s) {
        return (*this) *= (1.0 / s);
    }

    double length_sq() const { return x * x + y * y + z * z; }
    double length() const { return std::sqrt(length_sq()); }

    bool near_zero() const {
        return std::fabs(x) < kEps && std::fabs(y) < kEps && std::fabs(z) < kEps;
    }

    bool is_finite() const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
};

using Point3 = Vec3;
using Color = Vec3;

inline Vec3 operator+(const Vec3& a, const Vec3& b) {
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

inline Vec3 operator-(const Vec3& a, const Vec3& b) {
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}

inline Vec3 operator*(const Vec3& a, const Vec3& b) {
    return Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
}

inline Vec3 operator*(double s, const Vec3& v) {
    return Vec3(s * v.x, s * v.y, s * v.z);
}

inline Vec3 operator*(const Vec3& v, double s) {
    return s * v;
}

inline Vec3 operator/(const Vec3& v, double s) {
    return (1.0 / s) * v;
}

inline double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

inline Vec3 normalize(const Vec3& v) {
    double len = v.length();
    if (len < 1e-12) return Vec3(0.0, 1.0, 0.0);
    return v / len;
}

inline Vec3 reflect(const Vec3& incident, const Vec3& normal) {
    return incident - 2.0 * dot(incident, normal) * normal;
}

inline Vec3 refract(const Vec3& unit_in, const Vec3& normal, double eta_ratio) {
    double cos_theta = std::fmin(dot(-unit_in, normal), 1.0);
    Vec3 r_perp = eta_ratio * (unit_in + cos_theta * normal);
    double perp_len_sq = r_perp.length_sq();
    Vec3 r_parallel = -std::sqrt(std::fabs(1.0 - perp_len_sq)) * normal;
    return r_perp + r_parallel;
}

inline double schlick_fresnel(double cosine, double ref_idx) {
    double r0 = (1.0 - ref_idx) / (1.0 + ref_idx);
    r0 = r0 * r0;
    return r0 + (1.0 - r0) * std::pow(1.0 - cosine, 5.0);
}

inline Vec3 random_in_unit_sphere(RNG& rng) {
    while (true) {
        Vec3 p(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0));
        if (p.length_sq() < 1.0) return p;
    }
}

inline Vec3 random_unit_vector(RNG& rng) {
    return normalize(random_in_unit_sphere(rng));
}

inline Vec3 random_in_unit_disk(RNG& rng) {
    while (true) {
        Vec3 p(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), 0.0);
        if (p.length_sq() < 1.0) return p;
    }
}

inline Vec3 clamp_vec(const Vec3& v, double lo, double hi) {
    return Vec3(
        std::clamp(v.x, lo, hi),
        std::clamp(v.y, lo, hi),
        std::clamp(v.z, lo, hi)
    );
}

inline Vec3 min_vec(const Vec3& a, const Vec3& b) {
    return Vec3(std::fmin(a.x, b.x), std::fmin(a.y, b.y), std::fmin(a.z, b.z));
}

inline Vec3 max_vec(const Vec3& a, const Vec3& b) {
    return Vec3(std::fmax(a.x, b.x), std::fmax(a.y, b.y), std::fmax(a.z, b.z));
}

}  // namespace ct
