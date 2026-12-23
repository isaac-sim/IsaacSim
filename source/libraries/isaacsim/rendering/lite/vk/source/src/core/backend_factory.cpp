// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/backend.h>
#include <ovr/detail/indirect_lighting.h>
#include <ovr/detail/area_shadows.h>
#include <ovr/detail/filterable_area_shadows.h>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace ovr {
RasterPreset resolveRasterPreset(RasterPreset preset) {
  if (preset == RasterPreset::Fast || preset == RasterPreset::Quality)
    return preset;
  if (preset != RasterPreset::Automatic)
    throw std::invalid_argument("Unknown raster preset");
  const char *value = std::getenv("OVR_RASTER_PRESET");
  if (!value || !std::strcmp(value, "fast")) return RasterPreset::Fast;
  if (!std::strcmp(value, "quality")) return RasterPreset::Quality;
  throw std::invalid_argument("OVR_RASTER_PRESET must be fast or quality");
}
#if defined(OVR_BACKEND_VULKAN)
std::unique_ptr<RenderBackend> createVulkanBackend(const RendererOptions &);
#elif defined(OVR_BACKEND_METAL)
std::unique_ptr<RenderBackend> createMetalBackend(const RendererOptions &);
#elif defined(OVR_BACKEND_WEBGPU)
std::unique_ptr<RenderBackend> createWebGpuBackend(const RendererOptions &);
#endif
const char *backendName(BackendKind kind) noexcept {
  switch (kind) {
  case BackendKind::Vulkan:
    return "vulkan";
  case BackendKind::Metal:
    return "metal";
  case BackendKind::WebGPU:
    return "webgpu";
  case BackendKind::Default:
    return "default";
  }
  return "unknown";
}
BackendKind defaultBackend() noexcept {
#if defined(OVR_BACKEND_VULKAN)
  return BackendKind::Vulkan;
#elif defined(OVR_BACKEND_METAL)
  return BackendKind::Metal;
#elif defined(OVR_BACKEND_WEBGPU)
  return BackendKind::WebGPU;
#else
  return BackendKind::Default; // Interface-only build: no device factory.
#endif
}
bool backendAvailable(BackendKind kind) noexcept {
  if (kind == BackendKind::Default)
    kind = defaultBackend();
  return kind != BackendKind::Default && kind == defaultBackend();
}
std::unique_ptr<RenderBackend> createBackend(const RendererOptions &options) {
  detail::validateIndirectLighting(options.indirectLighting);
  detail::validateAreaShadows(options.areaShadows);
  detail::validateFilterableAreaShadows(options.filterableAreaShadows);
  if(options.filterableAreaShadows.enabled &&
     (options.samples!=1 || options.areaShadows.mode!=AreaShadowMode::Raster))
    throw std::invalid_argument("Filterable area shadows require 1x raster area-shadow resources");
  auto resolved = options;
  resolved.preset = resolveRasterPreset(options.preset);
  const auto kind = options.backend == BackendKind::Default ? defaultBackend()
                                                            : options.backend;
  // WebGPU runs the fast scene-probe mode: WGSL cannot express the full mode's connectivity cell
  // builders.
  if (usesSceneProbes(options.indirectLighting.mode) && kind != BackendKind::Vulkan &&
      !(kind == BackendKind::WebGPU &&
        options.indirectLighting.mode == IndirectLightingMode::SceneProbesFast))
    throw std::invalid_argument("Scene probe GI is not implemented by this backend");
  if(options.giVisibilityReuse.enabled &&
     (kind!=BackendKind::Vulkan || options.samples!=1 ||
      options.indirectLighting.mode!=IndirectLightingMode::SceneProbes))
    throw std::invalid_argument("GI visibility reuse requires Vulkan 1x SceneProbes resources");
  if(options.filterableAreaShadows.enabled && kind!=BackendKind::Vulkan)
    throw std::invalid_argument("Filterable area shadows are not implemented by this backend");
  if (!backendAvailable(kind))
    throw std::runtime_error(std::string("Render backend is not built: ") +
                             backendName(kind));
#if defined(OVR_BACKEND_VULKAN)
  return createVulkanBackend(resolved);
#elif defined(OVR_BACKEND_METAL)
  return createMetalBackend(resolved);
#elif defined(OVR_BACKEND_WEBGPU)
  return createWebGpuBackend(resolved);
#else
  throw std::runtime_error("No render backend is built");
#endif
}
} // namespace ovr
