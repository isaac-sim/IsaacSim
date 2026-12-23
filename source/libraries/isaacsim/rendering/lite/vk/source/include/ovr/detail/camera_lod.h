// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/geometry_lod.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace ovr::detail {
// Camera geometry LOD policy shared by the backends: Vulkan selects on the GPU (camera_lod.glsl),
// WebGPU per instance on the CPU (LodProjection below).
//
// Whole-range candidate preparation. Selection still requires the projected
// error to stay below OVR_GEOMETRY_LOD_PIXELS (0.8 px, large scenes 1.5), so
// a larger relative error only defers use of the candidate to greater
// distances. OVR_GEOMETRY_LOD_ERROR (default 0.001),
// OVR_GEOMETRY_LOD_RATIO (default 0.1) and OVR_GEOMETRY_LOD_SLOPPY=1 tune it.
// Large scenes default to error 0.01, a two-level chain (5% and 0.25%,
// OVR_GEOMETRY_LOD_LEVELS / _RATIO) and clustering fallback.
inline geometry::LodOptions cameraLodOptions(bool largeScene) {
  const auto make = [](bool large) {
    // Large scenes keep two levels, 5% and 0.25% of the source triangles,
    // each simplified from the original: the 5% level is the former single
    // candidate, and distant instances can take the coarser one.
    geometry::LodOptions result{large ? 0.0025f : 0.1f, large ? 0.01f : 0.001f, true};
    // OVR_GEOMETRY_LOD_LEVELS: chain length (1..7); large scenes default 2.
    // Level k of n keeps OVR_GEOMETRY_LOD_RATIO^(k/n) of the triangles.
    result.levels = large ? 2u : 1u;
    if (const char *levels = std::getenv("OVR_GEOMETRY_LOD_LEVELS"); levels && *levels) {
      const long parsed = std::strtol(levels, nullptr, 10);
      if (parsed >= 1 && parsed <= 7) result.levels = uint32_t(parsed);
    }
    const auto number = [](const char *name, float minimum, float maximum, float fallback) {
      const char *value = std::getenv(name);
      if (!value || !*value) return fallback;
      char *end = nullptr;
      const float parsed = std::strtof(value, &end);
      return end != value && parsed > minimum && parsed <= maximum ? parsed : fallback;
    };
    result.relativeError = number("OVR_GEOMETRY_LOD_ERROR", 0.f, .5f, result.relativeError);
    result.triangleRatio = number("OVR_GEOMETRY_LOD_RATIO", 0.f, .99f, result.triangleRatio);
    const char *sloppy = std::getenv("OVR_GEOMETRY_LOD_SLOPPY");
    result.sloppyFallback = sloppy ? std::strcmp(sloppy, "1") == 0 : large;
    return result;
  };
  static const geometry::LodOptions ordinary = make(false), large = make(true);
  return largeScene ? large : ordinary;
}

// OVR_GEOMETRY_LOD_PIXELS: whole-range LOD projected-error threshold
// (default 0.8 pixels, large scenes 1.5; the current level is kept up to
// 1.5x for hysteresis). On DSX 1.5 saves about 1 ms per frame for about 1.5%
// of pixels above 16/255 against exact renders.
inline float cameraLodPixels(bool largeScene) {
  const float fallback = largeScene ? 1.5f : .8f;
  const char *value = std::getenv("OVR_GEOMETRY_LOD_PIXELS");
  if (!value || !*value) return fallback;
  char *end = nullptr;
  const float pixels = std::strtof(value, &end);
  return end != value && pixels > 0.f && pixels < 1e3f ? pixels : fallback;
}

// The projection of one instance's object-space bounds that LOD selection measures an error under,
// as camera_lod.glsl computes it: a level is usable when pixels(error) stays within the threshold.
// Matrices are column major (element 4 * column + row) and clip depth spans [0, w]. Invalid when a
// bounds corner is not finite, lies behind the camera or outside the depth range, or the bounds are
// empty: such an instance keeps its source geometry.
class LodProjection {
public:
  LodProjection(const std::array<float, 16> &viewProjection, const std::array<float, 16> &transform,
                const std::array<float, 3> &lower, const std::array<float, 3> &upper,
                uint32_t width, uint32_t height)
      : width_(width), height_(height) {
    if (!width || !height) return;
    for (int c = 0; c < 3; ++c)
      if (!std::isfinite(lower[c]) || !std::isfinite(upper[c]) || lower[c] > upper[c]) return;
    double projection[4][4]; // [column][row] of viewProjection * transform
    for (int c = 0; c < 4; ++c)
      for (int r = 0; r < 4; ++r) {
        double sum = 0;
        for (int k = 0; k < 4; ++k) sum += double(viewProjection[4 * k + r]) * transform[4 * c + k];
        projection[c][r] = sum;
      }
    nearestW_ = 1e30;
    for (int i = 0; i < 8; ++i) {
      const double p[3]{(i & 1) ? upper[0] : lower[0], (i & 2) ? upper[1] : lower[1],
                        (i & 4) ? upper[2] : lower[2]};
      double clip[4];
      for (int r = 0; r < 4; ++r)
        clip[r] = projection[0][r] * p[0] + projection[1][r] * p[1] + projection[2][r] * p[2] +
                  projection[3][r];
      if (!std::isfinite(clip[0]) || !std::isfinite(clip[1]) || !std::isfinite(clip[2]) ||
          !std::isfinite(clip[3]))
        return;
      if (clip[3] <= 1e-5 || clip[2] <= 0 || clip[2] >= clip[3]) return;
      nearestW_ = std::min(nearestW_, clip[3]);
      largestNdc_[0] = std::max(largestNdc_[0], std::abs(clip[0] / clip[3]));
      largestNdc_[1] = std::max(largestNdc_[1], std::abs(clip[1] / clip[3]));
    }
    const auto length = [&](int row) {
      return std::sqrt(projection[0][row] * projection[0][row] +
                       projection[1][row] * projection[1][row] +
                       projection[2][row] * projection[2][row]);
    };
    wSlope_ = length(3);
    slope_[0] = length(0);
    slope_[1] = length(1);
    valid_ = true;
  }
  bool valid() const { return valid_; }
  // Largest axis extent, in pixels, of an object-space error (infinite when not measurable).
  double pixels(float error) const {
    const double denominator = nearestW_ - double(error) * wSlope_;
    if (!valid_ || !std::isfinite(error) || error < 0 || denominator <= 1e-5)
      return std::numeric_limits<double>::infinity();
    const double x = .5 * width_ * error * (slope_[0] + largestNdc_[0] * wSlope_) / denominator;
    const double y = .5 * height_ * error * (slope_[1] + largestNdc_[1] * wSlope_) / denominator;
    const double result = std::max(x, y);
    return std::isfinite(result) ? result : std::numeric_limits<double>::infinity();
  }

private:
  uint32_t width_{}, height_{};
  double nearestW_{}, wSlope_{};
  std::array<double, 2> slope_{}, largestNdc_{};
  bool valid_{};
};
} // namespace ovr::detail
