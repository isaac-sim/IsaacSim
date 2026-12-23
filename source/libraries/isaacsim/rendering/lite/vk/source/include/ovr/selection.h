// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/scene.h>
#include <ovr/instance_view.h>
#include <vector>
namespace ovr {
struct SelectionRectangle { uint32_t x{}, y{}, width{}, height{}; };
struct SelectionHit {
  // firstIndex identifies the owning draw range, not a triangle within it.
  uint32_t instance{}, firstIndex{}, pixelX{}, pixelY{};
  std::array<float,3> position{};
  float depth{}; // Public forward NDC depth in [0,1].
};
// Explicit synchronous authoring query against resident geometry and these
// consumed input spans. Does not submit a color frame or retire its tokens.
// Coordinates are top-down output pixels, half-open. Raster coverage is 1x at
// the requested extent, independent of color AA/render scale. Nearest surviving
// coverage wins (including nonzero blended alpha). Ineligible surfaces still
// occlude; eligibility filters results rather than revealing hidden geometry.
// One representative hit per instance, ordered by instance index; representative
// is the first covered pixel in row-major order. Empty spans follow FrameRequest.
struct SelectionRequest {
  uint32_t width{}, height{};
  SelectionRectangle rectangle{};
  std::array<float,16> viewProjection{1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
  std::span<const Instance> instances{};
  std::span<const Draw> draws{};
  // Empty means all eligible; otherwise exactly one 0/1 per instance.
  std::span<const uint32_t> eligible{};
  std::span<const InstanceTransform> instanceTransforms{};
  const InstanceTransformSource* instanceTransformSource{};
  InstanceView instanceView() const {
    return {instances, nullptr, instanceTransforms, nullptr, instanceTransformSource};
  }
};
}
