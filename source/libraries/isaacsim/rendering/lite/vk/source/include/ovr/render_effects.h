// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>

namespace ovr {
enum class ShadingMode : uint32_t { Lit, Unlit, Diffuse, FlatDiffuse };
// Display tone curve applied to lit radiance after camera exposure and before
// the display transfer (sRGB or the configured exponent). Aces is the fitted
// filmic curve. None clamps to [0,1] instead, so the encoded image is linear in
// scene radiance below 1: for comparisons with linear references.
enum class ToneCurve : uint32_t { Aces, None };
// Per-frame controls. Unlit, Diffuse and FlatDiffuse override these switches
// without changing them. Diffuse modes use base color, a cheap dome-tint
// approximation and direct Lambert illumination; FlatDiffuse shades with each
// triangle's geometric normal.
struct RenderEffects {
  ShadingMode shading{ShadingMode::Lit};
  // Enable the configured indirect diffuse path. This does not select or
  // allocate scene-probe GI; IndirectLightingOptions controls that choice.
  bool globalIllumination{true};
  bool shadows{true};           // Direct and environment visibility.
  bool reflections{true};        // Environment specular and clearcoat.
  bool screenSpaceReflections{true}; // SSR evaluation when its resources were selected.
  ToneCurve toneCurve{ToneCurve::Aces}; // Every shading mode; unlit output has no curve.
};
} // namespace ovr
