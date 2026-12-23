// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <memory>

namespace ovr::lighting { class PhotometricLookup; }
namespace ovr {
enum class LightType : uint32_t { Directional, Point, Spot, Rectangle };
// Direct illumination, independent of camera/environment state. Local lights
// fade smoothly to zero at range. Direction points away from the emitter.
// Intensity is normal illuminance for directional lights, radiant intensity
// for point/spot lights, and radiance for rectangles. Distances use world units.
struct Light {
  LightType type{LightType::Point};
  std::array<float, 3> position{};
  std::array<float, 3> direction{0, 0, -1};
  std::array<float, 3> intensity{1, 1, 1};
  float range{10};
  // Caps the inverse-square singularity; this is not an area-light model.
  float radius{.01f};
  float innerConeCos{.9f}, outerConeCos{.8f};
  // Rectangle half-edges in world space. Direction is its emitting normal.
  // Rectangle intensity is emitted radiance; range still controls smooth fade.
  std::array<float, 3> axisU{.5f, 0, 0}, axisV{0, .5f, 0};
  float diffuse{1}, specular{1};
  // UsdLux ShapingAPI about `direction`: focus (an off-axis cosine power) with
  // focusTint, and a cone for rectangles (points and spots use the cone
  // fields above). Off by default: focus 0, cone cos -1.
  float focus{0};
  std::array<float, 3> focusTint{0, 0, 0};
  float areaOuterConeCos{-1}, areaInnerConeCos{-1};
  // The cone limits every emitting point (UsdLux; RectLight). Cylinder
  // facets keep the centre-based cone: HdEmbree and RTX disagree there
  // (luxtest cylinder frame 25) and the clip moved Lite away from RTX.
  bool areaConePerPoint{true};
  // Photometric (IES) azimuth axis, perpendicular to `direction`. Zero uses
  // a rectangle's axisU.
  std::array<float, 3> photometricAxis{0, 0, 0};
  // Photometric (IES) polar axis. Zero uses `direction`. A cylinder's facets
  // keep the cylinder's emission axis, not their own normals.
  std::array<float, 3> photometricPolar{0, 0, 0};
  // Opt into the bounded shadow atlas. Rectangles filter depth by emitter size.
  bool castShadows{false};
  // Rectangles drawn to the camera (visibleInPrimaryRay): their emitted
  // radiance is intensity * cameraScale, times texel / texture mean when
  // cameraTexture (a renderer texture index) is set. cameraTextureSource is
  // the provider's scene texture index it is remapped from.
  bool cameraVisible{false};
  int32_t cameraTexture{-1}, cameraTextureSource{-1};
  float cameraScale{1};
  // Optional immutable angular multiplier. Currently supported for diffuse
  // Vulkan rectangles; unsupported rendering modes fail explicitly.
  // Local azimuth uses axisU/axisV; polar zero is direction. Samples retain
  // their authored amplitude (normalization belongs to the importer).
  std::shared_ptr<const lighting::PhotometricLookup> photometry;

};
} // namespace ovr
