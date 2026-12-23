// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <initializer_list>
#include <vulkan/vulkan.h>

namespace ovr {
// Shader specialization belongs to the pipeline cache key. Keep ordinary
// instance materials and fixed records independent, including background jobs.
// Minimal and general shading also have separate keys. Impl explicitly
// releases all families after retiring the device's work.
struct SceneMaterialPipelines {
  explicit SceneMaterialPipelines(bool common = false, bool minimal = false)
      : commonRecords(common), minimalShading(minimal) {}
  bool commonRecords{}, minimalShading{};
  bool regionalPipelineDisabled{}, regionalAoDisabled{};
  std::array<bool,32> panelResolve{};
  struct LitPipelines {
    VkPipeline opaque{}, opacity{}, transparent{};
  };
  std::array<VkPipeline, 2> surfaceIdPipelines{}, selectionIdPipelines{};
  // Distinct cache identities for the AO identity and dense resolve variants.
  enum : unsigned { surfaceIdAoMode = 10, denseResolveMode };
  std::array<VkPipeline, 2> surfaceIdAoPipelines{};
  std::array<VkPipeline, 2> surfaceIdRegionalPipelines{};
  std::array<VkPipeline, 32> surfaceResolveRegionalPipelines{};
  VkPipeline aoRegionalPrepass{}, aoRegionalOpacityPrepass{};
  VkPipeline shadowPipeline{}, shadowOpacityPipeline{}, reverseShadowPipeline{},
      reverseShadowOpacityPipeline{}, aoPrepass{}, aoOpacityPrepass{},
      visibilityPrepass{}, visibilityOpacityPrepass{};
  std::array<LitPipelines, 2> depthPipelines{};
  LitPipelines captureDepthPipelines, environmentSourcePipelines;
  VkPipeline pipeline{}, opacityPipeline{}, transparentPipeline{};
  VkPipeline areaPipeline{}, areaOpacityPipeline{}, areaTransparentPipeline{};
  LitPipelines cachedPipelines;
  std::array<LitPipelines, 2> shadowedPipelines{}, environmentCachedPipelines{};
  std::array<LitPipelines, 8> environmentPipelines{};
  std::array<VkPipeline, 32> directCapturePipelines{},
      surfaceResolvePipelines{}, surfaceSkyPipelines{}, denseResolvePipelines{};
  std::array<VkPipeline, 2> surfaceClassifyPipelines{},
      surfaceEvaluatePipelines{}, surfaceVisibilityPipelines{};
  VkPipeline surfaceMaterialPipeline{}, surfacePreviewPipeline{},
      transparentPreviewPipeline{};

  void clearVisibility(VkDevice device) {
    const auto clear = [device](LitPipelines &entry) {
      for (auto *handle : {&entry.opaque, &entry.opacity, &entry.transparent}) {
        if (*handle)
          vkDestroyPipeline(device, *handle, nullptr);
        *handle = VK_NULL_HANDLE;
      }
    };
    for (auto *handle : {&visibilityPrepass, &visibilityOpacityPrepass}) {
      if (*handle)
        vkDestroyPipeline(device, *handle, nullptr);
      *handle = VK_NULL_HANDLE;
    }
    clear(cachedPipelines);
    for (auto &entry : environmentCachedPipelines)
      clear(entry);
  }
  void destroy(VkDevice device) {
    clearVisibility(device);
    for (auto *handle :
         {&pipeline, &opacityPipeline, &transparentPipeline, &areaPipeline,
          &areaOpacityPipeline, &areaTransparentPipeline,
          &surfaceMaterialPipeline, &surfacePreviewPipeline,
          &transparentPreviewPipeline, &shadowPipeline,
          &shadowOpacityPipeline, &reverseShadowPipeline,
          &reverseShadowOpacityPipeline, &aoPrepass, &aoOpacityPrepass,
          &aoRegionalPrepass, &aoRegionalOpacityPrepass}) {
      if (*handle)
        vkDestroyPipeline(device, *handle, nullptr);
      *handle = VK_NULL_HANDLE;
    }
    const auto clear = [device](auto &entries) {
      for (auto &entry : entries) {
        if (entry)
          vkDestroyPipeline(device, entry, nullptr);
        entry = VK_NULL_HANDLE;
      }
    };
    for (auto &entry : environmentPipelines) {
      std::array<VkPipeline, 3> values{entry.opaque, entry.opacity,
                                       entry.transparent};
      clear(values);
      entry = {};
    }
    for (auto &entry : shadowedPipelines) {
      std::array<VkPipeline, 3> values{entry.opaque, entry.opacity,
                                       entry.transparent};
      clear(values);
      entry = {};
    }
    for (auto &entry : depthPipelines) {
      std::array<VkPipeline, 3> values{entry.opaque, entry.opacity,
                                       entry.transparent};
      clear(values);
      entry = {};
    }
    std::array<VkPipeline, 3> capture{captureDepthPipelines.opaque,
                                      captureDepthPipelines.opacity,
                                      captureDepthPipelines.transparent};
    clear(capture);
    captureDepthPipelines = {};
    std::array<VkPipeline, 3> source{environmentSourcePipelines.opaque,
                                     environmentSourcePipelines.opacity,
                                     environmentSourcePipelines.transparent};
    clear(source);
    environmentSourcePipelines = {};
    clear(surfaceIdPipelines);
    clear(surfaceIdAoPipelines);
    clear(surfaceIdRegionalPipelines);
    clear(surfaceResolveRegionalPipelines);
    clear(selectionIdPipelines);
    clear(directCapturePipelines);
    clear(surfaceResolvePipelines);
    clear(denseResolvePipelines);
    clear(surfaceSkyPipelines);
    clear(surfaceClassifyPipelines);
    clear(surfaceEvaluatePipelines);
    clear(surfaceVisibilityPipelines);
  }
};
} // namespace ovr
