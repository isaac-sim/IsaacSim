// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/render_effects.h>
#include <ovr/scene.h>
#include <stdexcept>

namespace ovr::detail {
inline bool lit(const RenderEffects &effects) {
  if (effects.shading != ShadingMode::Lit && effects.shading != ShadingMode::Unlit &&
      effects.shading != ShadingMode::Diffuse &&
      effects.shading != ShadingMode::FlatDiffuse)
    throw std::invalid_argument("Unknown shading mode");
  if (effects.toneCurve != ToneCurve::Aces && effects.toneCurve != ToneCurve::None)
    throw std::invalid_argument("Unknown tone curve");
  return effects.shading != ShadingMode::Unlit;
}
inline bool environmentVisibilityEnabled(const RenderEffects &effects) {
  return lit(effects) && effects.shading == ShadingMode::Lit && effects.shadows &&
         (effects.globalIllumination || effects.reflections);
}
inline bool usesEnvironmentLighting(const RenderEffects &effects) {
  return effects.shading == ShadingMode::Lit &&
         (effects.globalIllumination || effects.reflections);
}
// Environment diffuse lighting and screen-space AO need only camera geometry.
// Scene-probe GI, motion, selection and optional ray-query consumers must still
// qualify separately before using GPU-authored instance transforms.
inline bool cameraOnlyRenderEffects(const RenderEffects &effects) {
  return effects.shading != ShadingMode::Lit ||
         (!effects.shadows && !effects.reflections);
}
inline Lighting applyRenderEffects(Lighting lighting, const RenderEffects &effects) {
  lit(effects); // Validate the mode before producing GPU data.
  const bool enabled = effects.shading == ShadingMode::Lit;
  lighting.renderControl = {float(effects.shading), effects.reflections ? 1.f : 0.f,
                           effects.globalIllumination ? 1.f : 0.f,
                           enabled && effects.shadows ? 1.f : 0.f};
  lighting.displayControl = {effects.toneCurve == ToneCurve::None ? 1.f : 0.f, 0, 0, 0};
  if (!enabled || !effects.shadows) lighting.shadowParams[2] = 0;
  if (!enabled || !effects.globalIllumination) {
    lighting.environmentLobes[0] = 0;
    lighting.ambient[0] = 0;
  }
  if (!enabled || !effects.reflections) lighting.environmentLobes[1] = 0;
  if (!usesEnvironmentLighting(effects)) {
    lighting.environmentControl[3] = 0;
    lighting.ssao[0] = 0;
  }
  return lighting;
}
} // namespace ovr::detail
