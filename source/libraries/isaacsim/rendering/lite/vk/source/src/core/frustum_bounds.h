// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Shared conservative homogeneous frustum bounds for CPU profiling and Vulkan work.
#pragma once
#include <ovr/scene.h>
#include <ovr/instance_view.h>
#include <algorithm>
#include <array>
#include <cmath>

namespace ovr::detail {
inline bool bounded(const Draw &draw) {
  for (int c = 0; c < 3; ++c)
    if (!std::isfinite(draw.boundsMin[c]) ||
        !std::isfinite(draw.boundsMax[c]) ||
        draw.boundsMin[c] > draw.boundsMax[c])
      return false;
  return true;
}
struct WorldBounds {
  double center[4]{}, radius[4]{};
  bool valid;
  explicit WorldBounds(const std::array<float, 4> &sphere) : valid(true) {
    center[3] = 1;
    for (unsigned i = 0; i < 3; ++i) {
      center[i] = sphere[i];
      radius[i] = sphere[3];
      valid &= std::isfinite(center[i]) && std::isfinite(radius[i]) &&
               radius[i] >= 0;
    }
  }
  WorldBounds(const Draw& draw, const Instance& instance) : WorldBounds(draw, instance.transform) {}
  WorldBounds(const Draw& draw, InstanceView instances, size_t i) : WorldBounds(draw, instances.transform(i)) {}
  WorldBounds(const Draw &draw, const std::array<float,16>& transform)
      : valid(bounded(draw)) {
    if (!valid)
      return;
    // Keep homogeneous w as an interval too, so projective model matrices are
    // conservative without dividing by w. Affine transforms have w=[1,1].
    for (int k = 0; k < 4; ++k) {
      center[k] = transform[12 + k];
      double magnitude = std::abs(center[k]);
      for (int c = 0; c < 3; ++c) {
        const double lo = draw.boundsMin[c], hi = draw.boundsMax[c];
        const double scale = transform[4 * c + k];
        center[k] += scale * ((lo + hi) * .5);
        radius[k] += std::abs(scale) * ((hi - lo) * .5);
        magnitude += std::abs(scale) * std::max(std::abs(lo), std::abs(hi));
      }
      radius[k] += 1e-5 * std::max(1.0, magnitude);
      valid &= std::isfinite(center[k]) && std::isfinite(radius[k]);
    }
  }
};
struct Frustum {
  double planes[6][4]{};
  double absolutePlanes[6][4]{};
  bool finite = true;
  explicit Frustum(const std::array<float, 16> &matrix) {
    for (float value : matrix)
      finite &= std::isfinite(value);
    // Vulkan's homogeneous clip inequalities: -w <= x,y <= w; 0 <= z <= w.
    for (int c = 0; c < 4; ++c) {
      const double w = matrix[4 * c + 3];
      planes[0][c] = w + matrix[4 * c];
      planes[1][c] = w - matrix[4 * c];
      planes[2][c] = w + matrix[4 * c + 1];
      planes[3][c] = w - matrix[4 * c + 1];
      planes[4][c] = matrix[4 * c + 2];
      planes[5][c] = w - matrix[4 * c + 2];
      absolutePlanes[0][c] = absolutePlanes[1][c] =
          std::abs(w) + std::abs(double(matrix[4 * c]));
      absolutePlanes[2][c] = absolutePlanes[3][c] =
          std::abs(w) + std::abs(double(matrix[4 * c + 1]));
      absolutePlanes[4][c] = std::abs(double(matrix[4 * c + 2]));
      absolutePlanes[5][c] = std::abs(w) + absolutePlanes[4][c];
    }
  }
  bool outside(const WorldBounds &bounds) const {
    if (!finite || !bounds.valid)
      return false;
    for (int p = 0; p < 6; ++p) {
      const auto &plane = planes[p];
      double maximum = 0, magnitude = 0;
      for (int c = 0; c < 4; ++c) {
        maximum +=
            plane[c] * bounds.center[c] + std::abs(plane[c]) * bounds.radius[c];
        // Include cancellation when forming w +/- x,y,z from large values.
        magnitude += absolutePlanes[p][c] *
                     (std::abs(bounds.center[c]) + bounds.radius[c]);
      }
      // A generous float-roundoff margin retains marginal geometry. Non-finite
      // transforms/projections are conservatively kept for the GPU to handle.
      if (std::isfinite(maximum) && std::isfinite(magnitude) &&
          maximum < -1e-5 * std::max(1.0, magnitude))
        return true;
    }
    return false;
  }
};
} // namespace ovr::detail
