// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <ovr/detail/shadow_atlas.h>

namespace ovr::detail {
// Snap the current scene to a deterministic world lattice. A half-cell guard
// retains room for sub-cell motion without inheriting a previous scene fit.
inline ShadowBounds environmentCaptureBounds(const ShadowBounds &bounds) {
  ShadowBounds result;
  for (unsigned c = 0; c < 3; ++c) {
    // Preserve a representable guard even for a flat surface far from zero.
    const double precision =
        std::max(std::abs(bounds.lo[c]), std::abs(bounds.hi[c])) *
        (64 * std::numeric_limits<double>::epsilon());
    const double extent = std::max({bounds.hi[c] - bounds.lo[c], .001, precision});
    int exponent;
    const double fraction = std::frexp(extent, &exponent);
    const double cell = std::ldexp(1., exponent - (fraction == .5 ? 1 : 0) - 4);
    result.lo[c] = std::floor(bounds.lo[c] / cell - .5) * cell;
    result.hi[c] = std::ceil(bounds.hi[c] / cell + .5) * cell;
  }
  return result;
}
} // namespace ovr::detail
