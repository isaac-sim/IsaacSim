// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <bit>
#include <cmath>
#include <ovr/area_shadows.h>
#include <stdexcept>

namespace ovr::detail {
inline void validateAreaShadows(const AreaShadowOptions &options) {
  if (options.mode != AreaShadowMode::Raster &&
      options.mode != AreaShadowMode::RetainedExperimental)
    throw std::invalid_argument("Unknown area shadow mode");
  if (!std::has_single_bit(options.entries) || options.entries < 64 ||
      options.entries > (1u << 20) || !options.samplesPerUpdate ||
      options.samplesPerUpdate > 64 ||
      options.samplesPerPatch < options.samplesPerUpdate ||
      options.samplesPerPatch > 4096 || !options.freshConnectionsPerFrame ||
      options.freshConnectionsPerFrame >
          uint64_t(options.entries) * options.samplesPerPatch ||
      !std::isfinite(options.patchSize) || options.patchSize <= 0 ||
      !std::isfinite(options.maxVisibilityUncertainty) ||
      options.maxVisibilityUncertainty < 0 ||
      options.maxVisibilityUncertainty > .25f)
    throw std::invalid_argument("Invalid finite-emitter shadow configuration");
}
} // namespace ovr::detail
