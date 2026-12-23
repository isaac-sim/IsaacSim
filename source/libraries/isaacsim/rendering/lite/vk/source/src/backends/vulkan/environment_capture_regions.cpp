// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment_capture_regions.h"
#include <algorithm>
#include <cmath>

namespace ovr::detail {
VkRect2D environmentCaptureRegion(const ShadowMatrix &matrix,
                                 std::span<const ShadowBounds> changed,
                                 const std::array<float, 4> &origin,
                                 uint32_t resolution, float subpixelGuard) {
  const VkRect2D full{{0, 0}, {resolution, resolution}};
  for (float value : matrix)
    if (!std::isfinite(value)) return full;
  if (matrix[3] != 0 || matrix[7] != 0 || matrix[11] != 0 || matrix[15] != 1)
    return full; // Perspective projections need a different conservative bound.
  if (!std::isfinite(subpixelGuard) || subpixelGuard < 0) return full;
  double left = resolution, top = resolution, right = 0, bottom = 0;
  for (const auto &box : changed) {
    if (!box.valid()) return full;
    double lo[3]{INFINITY, INFINITY, INFINITY};
    double hi[3]{-INFINITY, -INFINITY, -INFINITY};
    double rounding[2]{};
    for (unsigned corner = 0; corner < 8; ++corner) {
      auto p = box.corner(corner);
      for (unsigned c = 0; c < 3; ++c) p[c] -= origin[c];
      for (unsigned row = 0; row < 3; ++row) {
        double q = matrix[12 + row], magnitude = std::abs(q);
        for (unsigned c = 0; c < 3; ++c) {
          const double term = matrix[4 * c + row] * p[c];
          q += term; magnitude += std::abs(term);
        }
        if (!std::isfinite(q) || !std::isfinite(magnitude)) return full;
        lo[row] = std::min(lo[row], q); hi[row] = std::max(hi[row], q);
        if (row < 2)
          rounding[row] = std::max(rounding[row], 2e-5 * std::max(1., magnitude));
      }
    }
    // Expand before rejecting near boundaries. Matches capture sample-grid
    // guards and adds a full pixel for raster/transform bound rounding.
    const double gx = rounding[0] * resolution * .5 + subpixelGuard + 1;
    const double gy = rounding[1] * resolution * .5 + subpixelGuard + 1;
    const double a = (lo[0] * .5 + .5) * resolution - gx;
    const double b = (-hi[1] * .5 + .5) * resolution - gy;
    const double c = (hi[0] * .5 + .5) * resolution + gx;
    const double d = (-lo[1] * .5 + .5) * resolution + gy;
    if (c <= 0 || d <= 0 || a >= resolution || b >= resolution) continue;
    left = std::min(left, std::clamp(std::floor(a), 0., double(resolution)));
    top = std::min(top, std::clamp(std::floor(b), 0., double(resolution)));
    right = std::max(right, std::clamp(std::ceil(c), 0., double(resolution)));
    bottom = std::max(bottom, std::clamp(std::ceil(d), 0., double(resolution)));
  }
  if (left >= right || top >= bottom) return {};
  return {{int32_t(left), int32_t(top)}, {uint32_t(right - left), uint32_t(bottom - top)}};
}
} // namespace ovr::detail
