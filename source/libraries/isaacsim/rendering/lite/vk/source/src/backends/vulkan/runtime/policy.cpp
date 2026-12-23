// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::pageLookupRequested() const -> bool {
  return diffuseIrradianceOptions && diffuseIrradianceOptions->receiverCache &&
         diffuseIrradianceOptions->receiverCache->pageLookup;
}

auto VulkanBackend::Impl::gpuPassProfiling() -> bool {
  const char *value = std::getenv("OVR_PROFILE_GPU_PASSES");
  return value && std::strcmp(value, "0") != 0;
}

auto VulkanBackend::Impl::visibilityColumns() const -> uint32_t {
  if (!areaShadowBatched)
    return 8;
  return areaShadowRaySamples <= 2    ? 8
         : areaShadowRaySamples <= 8  ? 4
         : areaShadowRaySamples <= 32 ? 2
                                      : 1;
}

auto VulkanBackend::Impl::visibilityRows() const -> uint32_t {
  return areaShadowBatched
             ? 64 / (visibilityColumns() *
                     std::max(1u, std::min(areaShadowRaySamples, 64u)))
             : 8;
}

auto VulkanBackend::Impl::directSamples() const -> unsigned {
  return directRasterSamples ? directRasterSamples : directLightRays;
}

auto VulkanBackend::Impl::preferDeferredDiffuse() const -> bool {
  // Area integration is expensive enough to justify material targets. The
  // dome/key/fill and ordinary point-light path avoid their bandwidth cost.
  return diffusePath == DiffusePath::Deferred ||
         (diffusePath == DiffusePath::Automatic && lights.rectangles > 0);
}

auto VulkanBackend::Impl::preferVisibility(uint32_t rectangles) const -> bool {
  if (visibilityMode == VisibilityMode::Forced || areaShadowRaySamples)
    return rectangles > 0;
  if (visibilityMode == VisibilityMode::Disabled)
    return false;
  // Empirical crossover with a margin: the multisample receiver pass needs
  // substantially more work to amortize its bandwidth. Resource limits below
  // remain independent of this performance heuristic.
  return samples == VK_SAMPLE_COUNT_1_BIT
             ? rectangles >= 4 && uint64_t(width) * height >= 57'600
             : rectangles >= 7 &&
                   uint64_t(width) * height * rectangles >= 14'000'000;
}

} // namespace ovr
