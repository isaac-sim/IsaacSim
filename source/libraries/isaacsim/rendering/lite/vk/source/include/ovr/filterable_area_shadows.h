// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>

namespace ovr {
// Light-space EVSM visibility multiplied by analytical area-light shading.
// Visibility is shared across material lobes. Vulkan 1x; no ray-tracing support
// is required. Resource selection is fixed for the renderer's lifetime.
struct FilterableAreaShadowOptions {
  bool enabled{};
  uint32_t captureOrigins{1}; // 1 or 4; four improves spatial coverage.
  float exponent{5};        // [1,5.5], bounded for fp16 moment storage.
  bool operator==(const FilterableAreaShadowOptions&) const = default;
};
// Per-frame evaluation controls. Changes refresh receiver visibility without
// rebuilding unchanged shadow maps, preparing geometry or compiling shaders.
struct FilterableAreaShadowEvaluation {
  uint32_t taps{5};             // 1 or 5 filtered visibility lookups.
  float bleedReduction{.2f};    // [0,.9]; stronger reduction darkens penumbrae.
  float softness{1};            // [0,8]; scale for the estimated penumbra.
  bool operator==(const FilterableAreaShadowEvaluation&) const = default;
};
struct FilterableAreaShadowSettings {
  FilterableAreaShadowOptions resources{};
  FilterableAreaShadowEvaluation evaluation{};
};
}
