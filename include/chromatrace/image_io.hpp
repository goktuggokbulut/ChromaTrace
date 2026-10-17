#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "chromatrace/vec3.hpp"

namespace ct {

struct ImageBuffer {
    int width = 0;
    int height = 0;
    std::vector<Color> pixels;  // Row-major, top-to-bottom (y = 0 is top row)

    ImageBuffer() = default;
    ImageBuffer(int w, int h) : width(w), height(h), pixels(static_cast<size_t>(w) * h) {}

    Color& at(int x, int y) {
        return pixels[static_cast<size_t>(y) * width + x];
    }

    const Color& at(int x, int y) const {
        return pixels[static_cast<size_t>(y) * width + x];
    }
};

struct QualityMetrics {
    double mse = 0.0;
    double psnr_db = 0.0;
};

inline uint8_t linear_to_srgb_u8(double linear_val, bool reinhard_tonemap = true) {
    if (!std::isfinite(linear_val) || linear_val < 0.0) linear_val = 0.0;
    double mapped = reinhard_tonemap ? (linear_val / (1.0 + linear_val)) : linear_val;
    mapped = std::clamp(mapped, 0.0, 1.0);
    double gamma_val = std::pow(mapped, 1.0 / 2.2);
    return static_cast<uint8_t>(std::clamp(gamma_val * 255.0 + 0.5, 0.0, 255.0));
}

inline std::vector<uint8_t> convert_to_rgb8(const ImageBuffer& img, bool reinhard_tonemap = true) {
    std::vector<uint8_t> rgb(static_cast<size_t>(img.width) * img.height * 3);
    for (size_t i = 0; i < img.pixels.size(); ++i) {
        rgb[i * 3 + 0] = linear_to_srgb_u8(img.pixels[i].x, reinhard_tonemap);
        rgb[i * 3 + 1] = linear_to_srgb_u8(img.pixels[i].y, reinhard_tonemap);
        rgb[i * 3 + 2] = linear_to_srgb_u8(img.pixels[i].z, reinhard_tonemap);
    }
    return rgb;
}

inline QualityMetrics compute_mse_psnr(const ImageBuffer& test_img,
                                       const ImageBuffer& ref_img,
                                       bool reinhard_tonemap = false) {
    if (test_img.width != ref_img.width || test_img.height != ref_img.height) {
        throw std::runtime_error("Image dimensions do not match for PSNR calculation.");
    }
    auto a = convert_to_rgb8(test_img, reinhard_tonemap);
    auto b = convert_to_rgb8(ref_img, reinhard_tonemap);

    double sum_sq = 0.0;
    for (size_t i = 0; i < a.size(); ++i) {
        double diff = (static_cast<double>(a[i]) - static_cast<double>(b[i])) / 255.0;
        sum_sq += diff * diff;
    }
    double mse = sum_sq / static_cast<double>(a.size());
    double psnr = (mse <= 1e-15) ? 99.99 : (10.0 * std::log10(1.0 / mse));
    return QualityMetrics{mse, psnr};
}

namespace detail {

inline void push_u32_be(std::vector<uint8_t>& buf, uint32_t v) {
    buf.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    buf.push_back(static_cast<uint8_t>(v & 0xFF));
}

inline uint32_t crc32_bytes(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

inline uint32_t adler32_bytes(const uint8_t* data, size_t len) {
    uint32_t s1 = 1;
    uint32_t s2 = 0;
    constexpr uint32_t kMod = 65521;
    for (size_t i = 0; i < len; ++i) {
        s1 = (s1 + data[i]) % kMod;
        s2 = (s2 + s1) % kMod;
    }
    return (s2 << 16) | s1;
}

inline void write_png_chunk(std::vector<uint8_t>& out, const char type[4],
                            const std::vector<uint8_t>& payload) {
    push_u32_be(out, static_cast<uint32_t>(payload.size()));
    size_t type_offset = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), payload.begin(), payload.end());
    uint32_t crc = crc32_bytes(out.data() + type_offset, 4 + payload.size());
    push_u32_be(out, crc);
}

}  // namespace detail

inline void save_ppm(const std::string& path, const ImageBuffer& img, bool reinhard_tonemap = true) {
    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) {
        throw std::runtime_error("Cannot open output PPM file: " + path);
    }
    out << "P6\n" << img.width << " " << img.height << "\n255\n";
    auto rgb = convert_to_rgb8(img, reinhard_tonemap);
    out.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
}

// Self-contained PNG encoder using valid uncompressed DEFLATE stored blocks (zero external deps)
inline void save_png(const std::string& path, const ImageBuffer& img, bool reinhard_tonemap = true) {
    auto rgb = convert_to_rgb8(img, reinhard_tonemap);
    size_t stride = static_cast<size_t>(img.width) * 3;
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(img.height) * (stride + 1));
    for (int y = 0; y < img.height; ++y) {
        raw.push_back(0);  // Filter type 0 (None)
        const uint8_t* row = rgb.data() + static_cast<size_t>(y) * stride;
        raw.insert(raw.end(), row, row + stride);
    }

    // Wrap raw scanlines in zlib container with uncompressed stored blocks (max 65535 bytes each)
    std::vector<uint8_t> zlib_stream;
    zlib_stream.push_back(0x78);  // CMF
    zlib_stream.push_back(0x01);  // FLG (no dict, low compression)

    size_t offset = 0;
    while (offset < raw.size()) {
        size_t chunk = std::min<size_t>(65535, raw.size() - offset);
        bool is_final = (offset + chunk == raw.size());
        zlib_stream.push_back(is_final ? 0x01 : 0x00);
        uint16_t len16 = static_cast<uint16_t>(chunk);
        uint16_t nlen16 = static_cast<uint16_t>(~len16);
        zlib_stream.push_back(static_cast<uint8_t>(len16 & 0xFF));
        zlib_stream.push_back(static_cast<uint8_t>((len16 >> 8) & 0xFF));
        zlib_stream.push_back(static_cast<uint8_t>(nlen16 & 0xFF));
        zlib_stream.push_back(static_cast<uint8_t>((nlen16 >> 8) & 0xFF));
        zlib_stream.insert(zlib_stream.end(), raw.begin() + offset, raw.begin() + offset + chunk);
        offset += chunk;
    }
    detail::push_u32_be(zlib_stream, detail::adler32_bytes(raw.data(), raw.size()));

    std::vector<uint8_t> png;
    static constexpr uint8_t kSig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    png.insert(png.end(), kSig, kSig + 8);

    std::vector<uint8_t> ihdr;
    detail::push_u32_be(ihdr, static_cast<uint32_t>(img.width));
    detail::push_u32_be(ihdr, static_cast<uint32_t>(img.height));
    ihdr.push_back(8);  // Bit depth
    ihdr.push_back(2);  // Color type: Truecolor RGB
    ihdr.push_back(0);  // Compression
    ihdr.push_back(0);  // Filter
    ihdr.push_back(0);  // Interlace
    detail::write_png_chunk(png, "IHDR", ihdr);
    detail::write_png_chunk(png, "IDAT", zlib_stream);
    detail::write_png_chunk(png, "IEND", {});

    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) {
        throw std::runtime_error("Cannot open output PNG file: " + path);
    }
    out.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
}

inline void save_image(const std::string& path, const ImageBuffer& img, bool reinhard_tonemap = true) {
    if (path.size() >= 4 && path.substr(path.size() - 4) == ".ppm") {
        save_ppm(path, img, reinhard_tonemap);
    } else {
        save_png(path, img, reinhard_tonemap);
    }
}

}  // namespace ct
