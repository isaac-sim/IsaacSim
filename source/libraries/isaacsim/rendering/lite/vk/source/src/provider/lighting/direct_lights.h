// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/light.h>
#include <string>
#include <vector>
namespace ovr::lighting {
// Authored properties before transform-dependent photometry. Retain these
// values so repeated affine edits never accumulate error or normalize twice.
struct LightDefinition {
  std::string path;
  Light light;
  float scale{1}, width{1}, height{1}, radius{.5f};
  // DistantLight inputs:angle in degrees (sun penumbra).
  float angle{.53f};
  // Camera-visible emitters: authored radiance (color * intensity * 2^exposure,
  // before normalization) and the texture mean folded into light.intensity.
  std::array<float,3> cameraRadiance{0,0,0}, cameraMean{1,1,1};
  // UsdLux ShapingAPI: focus and its tint; a cone on rectangles (cosines).
  float focus{0};
  std::array<float,3> focusTint{0,0,0};
  float areaOuterConeCos{-1}, areaInnerConeCos{-1};
  bool normalize{}, enabled{true};
  // An open regular prism approximates a cylindrical emitter without caps.
  // Each facet retains the authored owner/shape so affine refresh can normalize
  // against the whole emitter, not independently against each rectangle.
  static constexpr int cylinderFacets = 8;
  int cylinderFacet{-1};
  bool finiteSphere{};
  bool diskSpot{};
};
// Scene-collector scratch, copied while holding the provider scene mutex.
const std::vector<Light>& sceneDirectLights();
const std::vector<LightDefinition>& sceneLightDefinitions();
} // namespace ovr::lighting
