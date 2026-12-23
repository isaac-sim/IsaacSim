// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>

namespace ovr {
enum class AreaShadowMode : uint32_t {
  Raster,
  // Candidate finite-emitter integration; Vulkan 1x. Application quality and
  // physical iGPU performance remain unqualified. Defaults are unchanged.
  RetainedExperimental
};
struct AreaShadowOptions {
  AreaShadowMode mode{AreaShadowMode::Raster};
  uint32_t entries{262144};                 // Power of two, 64..2^20.
  uint32_t samplesPerPatch{64};             // 1..4096.
  uint32_t samplesPerUpdate{16};            // 1..64, at most samplesPerPatch.
  uint32_t freshConnectionsPerFrame{16384}; // Independent hard proposal budget.
  float patchSize{.25f}; // World units; source/receiver chart approximation.
  // Maximum width of a current finite-sample visibility interval, 0..0.25.
  // Zero requires complete nodes. This bounds missing-sample visibility, not
  // display error, spatial approximation, or error against continuous transport.
  float maxVisibilityUncertainty{0};
};
} // namespace ovr
