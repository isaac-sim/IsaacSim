// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <vulkan/vulkan.h>

#include <array>
#include <cstdint>
#include <memory>

namespace ovr::detail {
// Denoising of ray-traced rectangle visibility (shaders/area_shadow_temporal.comp): after the
// visibility pass writes each frame's raw estimate and penumbra width, filter it spatially over
// that penumbra, reproject, validate, clamp and blend it with the previous frames' and write the
// result back where shading reads it. History is dropped when the extent or light count changes.
struct AreaShadowTemporalOptions {
  uint32_t maximumSamples{
      32}; // Frames a still receiver averages (the blend weight's floor is 1/this).
  float positionTolerance{
      .02f}; // World units a reprojected receiver may move and keep its history.
  float relativeTolerance{.002f}; // ... plus this fraction of its view depth.
  // Rays behind each raw estimate: the spatial filter skips taps whose raw value differs by much more than their
  // noise (about 1/sqrt(rays)).
  uint32_t raySamples{1};
  // Rays behind each specular plane's estimate, or 0 without specular planes (they are then the odd planes).
  uint32_t specularRaySamples{0};
};
class AreaShadowTemporal {
public:
  AreaShadowTemporal(VkPhysicalDevice, VkDevice, uint32_t frameCount, AreaShadowTemporalOptions);
  ~AreaShadowTemporal();
  AreaShadowTemporal(const AreaShadowTemporal &) = delete;
  AreaShadowTemporal &operator=(const AreaShadowTemporal &) = delete;
  struct Frame {
    uint32_t slot{};
    VkDescriptorBufferInfo visibility{}; // The lighting-table buffer the visibility pass wrote.
    uint32_t firstVisibilityFloat{};     // Its first per-light plane.
    VkImageView receiverPosition{}, receiverNormal{};
    VkSampler sampler{};
    uint32_t width{}, height{}, lights{};
    uint32_t serial{}; // The frame serial, which rotates the filter's taps.
    // The renderer's instance buffer, which starts with instanceCount transforms (mat4), for moving
    // receivers.
    VkBuffer instances{};
    uint32_t instanceCount{};
    std::array<float, 16> viewProjection{};
    // Planes (bit per plane below 64) that keep no history: each frame resolves from its spatial
    // filter alone.
    uint64_t freshPlanes{};
    // The environment plane (renderer_state.h environmentRayPlane), denoised at the specular
    // planes' noise scale, or ~0u.
    uint32_t environmentPlane{~0u};
  };
  // Records the resolve and write-back after the visibility pass; the result is visible to fragment
  // and compute shading afterwards.
  void record(VkCommandBuffer, const Frame &);
  // Whether the last recorded frame resolved this extent and plane count: its results, written back
  // over the raw planes, then mean the same pixels and planes (sparse tracing reads them;
  // visibility.comp areaRaySkip).
  bool continues(uint32_t width, uint32_t height, uint32_t lights) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
