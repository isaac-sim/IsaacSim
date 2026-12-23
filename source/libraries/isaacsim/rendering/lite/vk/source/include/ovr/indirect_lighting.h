// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>

namespace ovr {
enum class IndirectLightingMode : uint32_t {
  // Environment illumination and its visibility approximation; no light
  // bounced from scene surfaces. RenderEffects::globalIllumination enables
  // the selected indirect diffuse path, without changing this resource choice.
  Environment,
  // Runtime scene irradiance plus occluded sky, with three finite diffuse
  // transport orders through retained visible surface connections. Vulkan 1x.
  SceneProbes,
  // Same runtime irradiance field, filtered-distance visibility and bounded
  // captured-mesh witnesses instead of complete receiver connectivity.
  // May lose local GI contact/occlusion accuracy; Vulkan 1x only.
  SceneProbesFast
};
constexpr bool usesSceneProbes(IndirectLightingMode mode) {
  return mode==IndirectLightingMode::SceneProbes || mode==IndirectLightingMode::SceneProbesFast;
}
struct IndirectLightingOptions {
  IndirectLightingMode mode{IndirectLightingMode::Environment};
  // Longest grid axis; shorter axes fit scene bounds. Construction choice.
  uint32_t probeAxis{16}; // 4..32
                          // Fresh probe work per frame; does not limit retained or gathered probes.
  uint32_t probeUpdates{8}; // 1..probeAxis^3
  // SceneProbes uses bounded secondary light sampling in the Fast preset;
  // Quality evaluates every contributing light. Both retain primary rays.
};
} // namespace ovr
