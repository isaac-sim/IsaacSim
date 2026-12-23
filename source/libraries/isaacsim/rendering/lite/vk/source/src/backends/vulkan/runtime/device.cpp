// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "geometry/regional_scene.h"
#include "geometry/coverage/scene.h"
#include "renderer_state.h"
#include "surface_motion_comp.h"
#include "surface_motion_regional_comp.h"
#include "surface_receiver_comp.h"

namespace ovr {

VulkanBackend::Impl::Impl(
    const RendererOptions &options, bool linearSceneColor, bool finalHdrDisplay,
    bool screenReflections,
    std::optional<detail::DiffuseIrradianceOptions> diffuseIrradiance,
    uint32_t reflectionSamples,
    std::optional<detail::AreaVisibilityOptions> areaVisibility,
    std::optional<geometry::RegionalLodOptions> regionalPreparation)
    : preset(resolveRasterPreset(options.preset)),
      fastPreset(preset == RasterPreset::Fast && options.samples == 1),
      largeScene(options.largeScene),
      filterableShadowOptions(options.filterableAreaShadows),
      linearSceneColorRequested(linearSceneColor || coverageRequested),
      finalHdrDisplayRequested(finalHdrDisplay),
      screenReflectionsRequested(screenReflections),
      diffuseIrradianceOptions(diffuseIrradiance),
      stochasticReflectionSamples(reflectionSamples),
      areaVisibilityOptions(areaVisibility),
      regionalPreparationOptions(regionalPreparation) {
  if (regionalPreparation && !regionalGeometry)
    throw std::invalid_argument("Regional preparation requires regional geometry mode");
  // The fast preset can use sparse software depth for ordinary opaque
  // scenes. Keep the capture-region switch independent for diagnostics and
  // for consumers that explicitly disable this policy.
  if (softwareDepthCaptureRequested &&
      !std::getenv("OVR_ENVIRONMENT_CAPTURE_REGIONS"))
    environmentField.selective = true;
  detail::validateFilterableAreaShadows(filterableShadowOptions);
  if (reflectionSamples > 4096 || (reflectionSamples && !screenReflections))
    throw std::invalid_argument("Diagnostic sampled reflections require "
                                "configured SSR and at most 4096 samples");
  if (diffuseIrradiance && (!linearSceneColor || options.samples != 1))
    throw std::invalid_argument(
        "Diffuse irradiance requires linear 1x shading");
  if (diffuseIrradiance && diffuseIrradiance->receiverCache &&
      screenReflections)
    throw std::invalid_argument("Experimental diffuse receiver caches do not "
                                "support screen reflections");
  if (screenReflections && !finalHdrDisplay)
    throw std::invalid_argument(
        "Screen reflections require the final HDR display boundary");
  if (finalHdrDisplay && (!linearSceneColor || options.samples != 1))
    throw std::invalid_argument(
        "Final HDR display requires linear color and 1x samples");
  if (pageLookupRequested() &&
      diffuseIrradiance->receiverCache->resolveStride != 1)
    throw std::invalid_argument(
        "Private page lookup currently requires direct receiver gathering");
  if (areaVisibility &&
      (options.samples != 1 || adaptiveShadingMode || directSamples() ||
       surfaceVisibilityStride || surfaceMaterialPrepared ||
       surfaceHistoryRequested || surfaceResultReuseRequested ||
       rayVisibilityRequested || areaShadowRaySamples ||
       (diffuseIrradiance && diffuseIrradiance->receiverCache)))
    throw std::invalid_argument("Retained area visibility requires ordinary 1x "
                                "surface shading and portable geometry");
  if (fastPreset && !std::getenv("OVR_ENVIRONMENT_SOURCE_STATIC_DEPTH"))
    environmentField.reuseSourceStatic = true;
}

VulkanBackend::Impl::~Impl() {
  if (hostBytePool) hostBytePool->close();
  if (pendingMaterialCancel)
    pendingMaterialCancel->store(true, std::memory_order_relaxed);
  materialWorker.request_stop();
  materialJobReady.notify_all();
  if (materialWorker.joinable())
    materialWorker.join();
  queuedMaterialJob.reset();
  auto retire = [](auto &job) {
    if (!job.valid())
      return;
    try {
      (void)job.get();
    } catch (...) {
    }
  };
  retire(pendingMaterialPrograms);
  // This job returns an owning object, so retirement also destroys its
  // unpublished pipelines while the device and cache are still alive.
  retire(deferredDiffuseWarmup);
  // The worker uses this device and its immutable pipeline layouts. Join it
  // before destroying either, even when the warmed variant was never drawn.
  if (transparentWarmup.valid()) {
    try {
      const VkPipeline pending = transparentWarmup.get();
      if (pending)
        vkDestroyPipeline(device, pending, nullptr);
    } catch (...) {
      // Background prewarming is optional; the foreground creation path
      // reports an error if this variant is subsequently needed.
    }
  }
  if (transparentPreviewWarmup.valid()) {
    try {
      const VkPipeline pending = transparentPreviewWarmup.get();
      if (pending)
        vkDestroyPipeline(device, pending, nullptr);
    } catch (...) {
      // Its producing worker was joined above; no device work can outlive us.
    }
  }
  if (surfaceWarmup.valid()) {
    try {
      const VkPipeline pending = surfaceWarmup.get();
      if (pending)
        vkDestroyPipeline(device, pending, nullptr);
    } catch (...) {
      // The foreground path owns errors if a full pipeline is needed.
    }
  }
  if (device) {
    if (waitDeviceIdle() == VK_SUCCESS) {
      try {
        flushGpuTimings();
      } catch (const std::exception &error) {
        std::fprintf(stderr, "OVR GPU timing flush failed: %s\n", error.what());
      }
    }
    savedViews.clear();
    motionState.clear();
    motionPreparation.reset();
    spatialResolve.reset();
    spatialLineResolve.reset();
    screenReflections.reset();
    areaVisibility.reset();
    areaTemporal.reset();
    diffuseIrradiance.reset();
    diffuseVisibility.reset();
    diffuseReceiverResolve.reset();
    diffuseReceivers.reset();
    hdrDisplay.reset();
    domeBackground.reset();
    hdrSceneColor.reset();
    adaptiveShading.reset();
    rayScene.reset();
    softwareDepthCapture.reset();
    softwareScene.reset();
    destroyEnvironmentCaptureChanges();
    environmentProbes.reset();
    environmentMoments.reset();
    destroyEnvironmentField();
    while (failedOutputs) {
      auto *output = failedOutputs;
      failedOutputs = output->retiredNext;
      destroy(output->buffer);
      delete output;
    }
    SceneMaterialPipelines::destroy(device);
    commonMaterialPipelines.destroy(device);
    minimalPipelines.destroy(device);
    minimalCommonPipelines.destroy(device);
    destroyVisibleDepth();
    destroyEdgeAa();
    destroyShadowRanges();
    for (auto pipeline : {visibilityPipeline, denseVisibilityPipeline,
                          visibilityBoundsPipeline})
      if (pipeline)
        vkDestroyPipeline(device, pipeline, nullptr);
    if (surfaceDispatchPipeline)
      vkDestroyPipeline(device, surfaceDispatchPipeline, nullptr);
    if (surfaceMotionPipeline)
      vkDestroyPipeline(device, surfaceMotionPipeline, nullptr);
    if (surfaceMotionRegionalPipeline)
      vkDestroyPipeline(device, surfaceMotionRegionalPipeline, nullptr);
    if (surfaceReceiverPipeline)
      vkDestroyPipeline(device, surfaceReceiverPipeline, nullptr);
    if (surfaceHistoryPipeline)
      vkDestroyPipeline(device, surfaceHistoryPipeline, nullptr);
    destroyPanels();
    directLighting.reset();
    deferredDiffuse.reset();
    areaMoments.reset();
    shadowTileWork.reset();
    shadowReuseAudit.reset();
    surfaceHistory.reset();
    surfaceVisibility.reset();
    surfaceGroupProfile.reset();
    skyVisibility.reset();
    meshEdgeWork.reset();
    edgeCompact.reset();
    wireframeWork.reset();
    cameraWork.reset();
    instanceFactorUploads.reset();
    packedInstanceUploads.reset();
#ifdef OVR_VULKAN_MESH
    meshRaster.reset();
    meshScene.reset();
#endif
    resetCoverage();
    regionalScene.reset();
    cameraOcclusion.reset();
    captureWork.reset();
    shadowWork.reset();
    surfaceBuffer.reset();
    selectionQuery.reset();
    outlinePass.reset();
    debugLinePass.reset();
    wireframePass.reset();
    destroy(selection.ids);
    destroy(selection.depth);
    destroy(selection.instances);
    destroy(selection.eligible);
    destroy(selection.representatives);
    destroy(selection.results);
    if (selection.pool)
      vkDestroyDescriptorPool(device, selection.pool, nullptr);
    if (selection.fence)
      vkDestroyFence(device, selection.fence, nullptr);
    destroy(depthCapture.instances);
    destroy(depthCapture.readback);
    destroy(depthCapture.indirect);
    destroy(colorReadback.staging);
    if (pendingTextureUploadCommand)
      vkFreeCommandBuffers(device, pool, 1, &pendingTextureUploadCommand);
    destroy(textureUploadStaging);
    destroy(fallbackMaterials);
    if (textureUploadFence)
      vkDestroyFence(device, textureUploadFence, nullptr);
    if (colorReadback.fence)
      vkDestroyFence(device, colorReadback.fence, nullptr);
    if (colorReadback.pool)
      vkDestroyCommandPool(device, colorReadback.pool, nullptr);
    for (auto &target : depthPool)
      destroyDepthTarget(target);
    if (depthCapture.fence)
      vkDestroyFence(device, depthCapture.fence, nullptr);
    if (depthCapture.queries)
      vkDestroyQueryPool(device, depthCapture.queries, nullptr);
    destroy(staticShadowAtlas);
    destroy(lightingData);
    destroy(visibilityData);
    visibilityTargets.clear();
    destroy(vertices);
    destroy(indices);
    destroy(rasterIndices);
    for (auto &buffer : outputPool)
      destroy(buffer.buffer);
    for (auto &s : slots) {
      destroyOutlines(s.outline);
      destroyDebugLines(s.debugLines);
      destroyDebugLines(s.wireframe);
      destroyDebugLines(s.meshEdges);
      destroy(s.compactEdges);
      destroy(s.compactEdgeCounts);
      destroy(s.compactEdgeScratch);
      destroy(s.color);
      destroy(s.lineColor);
      destroy(s.depth);
      destroy(s.shadow);
      destroy(s.lightAtlas);
      destroy(s.shadowParameters);
      destroy(s.aoDepth);
      destroy(s.aoNormal);
      destroy(s.aoRaw);
      destroy(s.aoBlur);
      destroy(s.multisampleColor);
      destroy(s.multisampleDepth);
      destroy(s.readback);
      destroy(s.shadowWorkReadback);
      destroy(s.shadowReuseParameters);
      destroy(s.shadowReuseReadback);
      destroy(s.gpuColor);
      destroy(s.depthReadback);
      destroy(s.motionTransforms);
      destroy(s.motionOutput);
      destroy(s.motionReadback);
      destroy(s.instances);
      destroy(s.instanceStaging);
      destroy(s.lighting);
      destroy(s.environmentParameters);
      destroy(s.environmentCapture.instances);
      destroy(s.environmentCapture.indirect);
      destroy(s.environmentOcclusionBounds);
      destroy(s.environmentStaticCapture.instances);
      destroy(s.environmentStaticCapture.indirect);
      destroy(s.lights);
      destroy(s.clusterCounts);
      destroy(s.clusterIndices);
      destroy(s.clusterTotal);
      destroy(s.visibleDepth);
      destroy(s.clusterParams);
      if (s.fence)
        vkDestroyFence(device, s.fence, nullptr);
    }
    for (auto &slot : slots) {
      slot.materials.reset();
      slot.textures.reset();
    }
    materialSnapshot.reset();
    materialPrograms.reset();
    textureResources.reset();
    pendingTextureUploadResources.reset();
    if (materialLayout)
      vkDestroyPipelineLayout(device, materialLayout, nullptr);
    if (materialCameraLayout)
      vkDestroyPipelineLayout(device, materialCameraLayout, nullptr);
    if (materialSetLayout)
      vkDestroyDescriptorSetLayout(device, materialSetLayout, nullptr);
    if (depthSampler)
      vkDestroySampler(device, depthSampler, nullptr);
    if (aoSampler)
      vkDestroySampler(device, aoSampler, nullptr);
    if (shadowSampler)
      vkDestroySampler(device, shadowSampler, nullptr);
    for (auto policy : materialSamplers)
      if (policy) vkDestroySampler(device, policy, nullptr);
    if (sampler)
      vkDestroySampler(device, sampler, nullptr);
    if (textureLayout)
      vkDestroyDescriptorSetLayout(device, textureLayout, nullptr);
    if (aoPipeline)
      vkDestroyPipeline(device, aoPipeline, nullptr);
    for (auto pipeline :
         {clusterPipeline, clusterCountPipeline, clusterBoundsPipeline, clusterPrefixPipeline,
          clusterGroupsPipeline, clusterSortPipeline})
      if (pipeline)
        vkDestroyPipeline(device, pipeline, nullptr);
    if (aoBlurPipeline)
      vkDestroyPipeline(device, aoBlurPipeline, nullptr);
    if (layout)
      vkDestroyPipelineLayout(device, layout, nullptr);
    if (surfaceReceiverLayout)
      vkDestroyPipelineLayout(device, surfaceReceiverLayout, nullptr);
    if (areaRayLayout) vkDestroyPipelineLayout(device, areaRayLayout, nullptr);
    if (descriptorPool) vkDestroyDescriptorPool(device, descriptorPool, nullptr);
    if (lightingLayout)
      vkDestroyDescriptorSetLayout(device, lightingLayout, nullptr);
    if (queries)
      vkDestroyQueryPool(device, queries, nullptr);
    if (rasterQueries)
      vkDestroyQueryPool(device, rasterQueries, nullptr);
    if (areaRayQueries) vkDestroyQueryPool(device, areaRayQueries, nullptr);
    if (pool)
      vkDestroyCommandPool(device, pool, nullptr);
    if (completionTimeline)
      vkDestroySemaphore(device, completionTimeline, nullptr);
    pipelineCache.reset();
  }
  // Escaped immutable host storage may still be CPU-readable. Its independent
  // device owner destroys the device/instance after the last allocation lease.
}

auto VulkanBackend::Impl::init(uint32_t w, uint32_t h, bool validation,
                               uint32_t sampleCount) -> void {
  const char *initProfileSetting = std::getenv("OVR_PROFILE_VK_INIT");
  const bool initProfile =
      initProfileSetting && std::strcmp(initProfileSetting, "0") != 0;
  auto initStart = std::chrono::steady_clock::now();
  auto initMark = [&](const char *name) {
    if (!initProfile)
      return;
    const auto now = std::chrono::steady_clock::now();
    std::fprintf(
        stderr, "OVRVKINIT %s=%.3f\n", name,
        std::chrono::duration<double, std::milli>(now - initStart).count());
    initStart = now;
  };
  if (sampleCount != 1 && sampleCount != 4)
    throw std::invalid_argument("Sample count must be 1 or 4");
  samples = static_cast<VkSampleCountFlagBits>(sampleCount);
  if (!w || !h)
    throw std::invalid_argument("Image dimensions must be positive");
  outputWidth = w;
  outputHeight = h;
  width = detail::renderExtent(w, scalePercent);
  height = detail::renderExtent(h, scalePercent);

  VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
  app.pApplicationName = "lite.vk";
  app.apiVersion = VK_API_VERSION_1_3;
  const char *layer = "VK_LAYER_KHRONOS_validation";
  VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
  ici.pApplicationInfo = &app;
  ici.enabledLayerCount = validation ? 1 : 0;
  ici.ppEnabledLayerNames = &layer;
  const char *debugExtension = VK_EXT_DEBUG_UTILS_EXTENSION_NAME;
  if (std::getenv("OVR_PROFILE_GPU_LABELS")) {
    uint32_t extensionCount = 0;
    check(vkEnumerateInstanceExtensionProperties(nullptr, &extensionCount,
                                                 nullptr));
    std::vector<VkExtensionProperties> extensions(extensionCount);
    check(vkEnumerateInstanceExtensionProperties(nullptr, &extensionCount,
                                                 extensions.data()));
    if (std::any_of(extensions.begin(), extensions.end(), [&](const auto &e) {
          return std::strcmp(e.extensionName, debugExtension) == 0;
        })) {
      ici.enabledExtensionCount = 1;
      ici.ppEnabledExtensionNames = &debugExtension;
    } else {
      std::fprintf(stderr,
                   "OVR GPU debug labels unsupported on this instance\n");
    }
  }
  check(vkCreateInstance(&ici, nullptr, &instance));
  deviceLifetime->instance = instance;
  if (ici.enabledExtensionCount) {
    beginDebugLabel = reinterpret_cast<PFN_vkCmdBeginDebugUtilsLabelEXT>(
        vkGetInstanceProcAddr(instance, "vkCmdBeginDebugUtilsLabelEXT"));
    endDebugLabel = reinterpret_cast<PFN_vkCmdEndDebugUtilsLabelEXT>(
        vkGetInstanceProcAddr(instance, "vkCmdEndDebugUtilsLabelEXT"));
    if (!endDebugLabel)
      beginDebugLabel = nullptr;
  }
  uint32_t count = 0;
  check(vkEnumeratePhysicalDevices(instance, &count, nullptr));
  std::vector<VkPhysicalDevice> devices(count);
  check(vkEnumeratePhysicalDevices(instance, &count, devices.data()));
  // Device indices depend on loader/ICD enumeration order. Select an explicit
  // adapter by Vulkan deviceUUID instead, and never substitute another GPU.
  std::optional<std::array<uint8_t, VK_UUID_SIZE>> requestedDevice;
  if (const char *value = std::getenv("OVR_VULKAN_DEVICE_UUID")) {
    if (std::strlen(value) != VK_UUID_SIZE * 2)
      throw std::invalid_argument(
          "OVR_VULKAN_DEVICE_UUID must contain exactly 32 hexadecimal digits");
    auto digit = [](char c) -> uint8_t {
      if (c >= '0' && c <= '9')
        return uint8_t(c - '0');
      if (c >= 'a' && c <= 'f')
        return uint8_t(c - 'a' + 10);
      if (c >= 'A' && c <= 'F')
        return uint8_t(c - 'A' + 10);
      throw std::invalid_argument(
          "OVR_VULKAN_DEVICE_UUID must contain exactly 32 hexadecimal digits");
    };
    requestedDevice.emplace();
    for (size_t i = 0; i < requestedDevice->size(); ++i)
      (*requestedDevice)[i] =
          uint8_t((digit(value[2 * i]) << 4) | digit(value[2 * i + 1]));
  }
  bool requestedDeviceSeen = false;
  uint32_t graphicsQueueCount = 0;
  int best = -1;
  // Also exercises the timestamp-free path on otherwise capable devices.
  const char *disableTimestampsEnv =
      std::getenv("OVR_VULKAN_DISABLE_TIMESTAMPS");
  const bool disableTimestamps =
      disableTimestampsEnv && std::strcmp(disableTimestampsEnv, "0") != 0;
  for (auto pd : devices) {
    if (requestedDevice) {
      VkPhysicalDeviceIDProperties id{
          VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES};
      VkPhysicalDeviceProperties2 properties{
          VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
      properties.pNext = &id;
      vkGetPhysicalDeviceProperties2(pd, &properties);
      if (!std::equal(requestedDevice->begin(), requestedDevice->end(),
                      id.deviceUUID))
        continue;
      if (requestedDeviceSeen)
        throw std::runtime_error(
            "OVR_VULKAN_DEVICE_UUID matches multiple enumerated devices; "
            "isolate the intended ICD");
      requestedDeviceSeen = true;
    }
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(pd, &props);
    if (props.apiVersion < VK_API_VERSION_1_3)
      continue;
    VkPhysicalDeviceVulkan13Features f13{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
    VkPhysicalDeviceFeatures2 f{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    VkPhysicalDeviceVulkan12Features f12{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    f12.pNext = &f13;
    f.pNext = &f12;
    vkGetPhysicalDeviceFeatures2(pd, &f);
    if (!f13.dynamicRendering || !f13.synchronization2 || !f13.maintenance4 ||
        !f12.shaderSampledImageArrayNonUniformIndexing ||
        !f12.runtimeDescriptorArray || !f12.descriptorBindingPartiallyBound ||
        !f12.descriptorBindingVariableDescriptorCount)
      continue;
    uint32_t n = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, nullptr);
    std::vector<VkQueueFamilyProperties> families(n);
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, families.data());
    for (uint32_t j = 0; j < n; ++j) {
      if (!(families[j].queueFlags & VK_QUEUE_GRAPHICS_BIT) ||
          !(families[j].queueFlags & VK_QUEUE_COMPUTE_BIT))
        continue;
      // A software Vulkan ICD can coexist with an integrated GPU. Prefer
      // every hardware GPU class over a CPU device when no UUID is pinned.
      int score = 1;
      switch (props.deviceType) {
      case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
        score = 4;
        break;
      case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
        score = 3;
        break;
      case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
        score = 2;
        break;
      case VK_PHYSICAL_DEVICE_TYPE_CPU:
        score = 0;
        break;
      default:
        break;
      }
      // Prefer a timing-capable queue within the same device class, while
      // accepting a queue without timestamps for ordinary rendering.
      score = score * 2 + bool(families[j].timestampValidBits);
      if (score <= best)
        continue;
      best = score;
      physical = pd;
      timelineAvailable = f12.timelineSemaphore;
      family = j;
      graphicsQueueCount = families[j].queueCount;
      name = props.deviceName;
      timestampBits = disableTimestamps ? 0 : families[j].timestampValidBits;
      timestampPeriod = props.limits.timestampPeriod;
    }
  }
  if (!physical) {
    if (requestedDevice && !requestedDeviceSeen)
      throw std::runtime_error("OVR_VULKAN_DEVICE_UUID was not found among the "
                               "visible Vulkan devices");
    throw std::runtime_error(
        requestedDevice
            ? "OVR_VULKAN_DEVICE_UUID selects a device without required Vulkan "
              "1.3 graphics/compute or descriptor indexing"
            : "No Vulkan 1.3 graphics/compute device with descriptor indexing");
  }
  if (!timestampBits &&
      (gpuPassProfiling() ||
       (areaVisibilityOptions && areaVisibilityOptions->profile)))
    throw std::runtime_error("GPU pass and retained area-visibility profiling "
                             "require queue timestamps");
  VkPhysicalDeviceProperties props;
  vkGetPhysicalDeviceProperties(physical, &props);
  // Four raster subpixel steps: an empirical receiver-plane guard, scaled
  // to the device's advertised XY raster precision rather than world units.
  shadowSubpixelGuard =
      std::ldexp(4.f, -int(std::min(props.limits.subPixelPrecisionBits, 24u)));
  if (w > props.limits.maxImageDimension2D ||
      h > props.limits.maxImageDimension2D)
    throw std::invalid_argument("Image dimensions exceed device limit");
  if (visibilityRequested) {
    VkImageFormatProperties receiver{};
    const auto supported = vkGetPhysicalDeviceImageFormatProperties(
        physical, VK_FORMAT_R32G32B32A32_SFLOAT, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
        &receiver);
    if (supported != VK_ERROR_FORMAT_NOT_SUPPORTED)
      check(supported);
    if (supported == VK_ERROR_FORMAT_NOT_SUPPORTED ||
        !(receiver.sampleCounts & samples)) {
      if (visibilityMode == VisibilityMode::Forced)
        throw std::runtime_error(
            "Shadow visibility receiver format unsupported");
      visibilityRequested = false;
    } else
      visibilityMaxExtent = receiver.maxExtent;
  }
  // Lighting plus environment visibility: ten sampled images (twelve with
  // area visibility), eight visible to fragments, four fragment UBOs and
  // four fragment SSBOs.
  textureLimit = std::min(
      {4096u,
       descriptorRoom(props.limits.maxDescriptorSetSampledImages,
                      visibilityRequested ? 12u : 10u),
       descriptorRoom(props.limits.maxDescriptorSetSamplers,
                      visibilityRequested ? 12u : 10u),
       descriptorRoom(
           props.limits.maxPerStageDescriptorSampledImages,
           visibilityRequested && samples != VK_SAMPLE_COUNT_1_BIT ? 10u : 8u),
       descriptorRoom(
           props.limits.maxPerStageDescriptorSamplers,
           visibilityRequested && samples != VK_SAMPLE_COUNT_1_BIT ? 10u : 8u),
       descriptorRoom(props.limits.maxPerStageResources,
                      visibilityRequested && samples != VK_SAMPLE_COUNT_1_BIT
                          ? 18u
                          : 16u)});
  vkGetPhysicalDeviceMemoryProperties(physical, &memoryProperties);
  // Bound the optional shared visibility resources by device capacity. Keep
  // the original 256 MiB floor and cap at 512 MiB; this is a
  // retained-allocation budget, not a promise about available memory or
  // transient replacements.
  uint64_t localHeapBytes = 0;
  for (uint32_t i = 0; i < memoryProperties.memoryHeapCount; ++i)
    if (memoryProperties.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)
      localHeapBytes = std::max<uint64_t>(localHeapBytes,
                                          memoryProperties.memoryHeaps[i].size);
  visibilityResourceBudget = std::clamp<uint64_t>(
      localHeapBytes / 32, 256ull * 1024 * 1024, 512ull * 1024 * 1024);
  const char *singleQueue = std::getenv("OVR_VULKAN_DISABLE_READBACK_QUEUE");
  const bool separateReadback =
      timelineAvailable && graphicsQueueCount > 1 &&
      !(singleQueue && std::strcmp(singleQueue, "0") != 0);
  const float priorities[]{1.f, 1.f};
  VkDeviceQueueCreateInfo qi{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
  qi.queueFamilyIndex = family;
  qi.queueCount = separateReadback ? 2 : 1;
  qi.pQueuePriorities = priorities;
  VkPhysicalDeviceVulkan13Features f13{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
  f13.dynamicRendering = VK_TRUE;
  f13.synchronization2 = VK_TRUE;
  // SPIR-V 1.6 compute shaders use LocalSizeId execution modes.
  f13.maintenance4 = VK_TRUE;
  VkPhysicalDeviceFeatures available{}, enabled{};
  vkGetPhysicalDeviceFeatures(physical, &available);
  // Regional raster indices encode published cluster/vertex addresses. Enable
  // the full range when supported; publication still obeys the device's index
  // limit so devices with a smaller range retain the original geometry.
  enabled.fullDrawIndexUint32 = available.fullDrawIndexUint32;
  if (profileRasterCounters && !available.pipelineStatisticsQuery)
    throw std::runtime_error("Raster profiling requires pipelineStatisticsQuery");
  enabled.pipelineStatisticsQuery = profileRasterCounters;
  enabled.samplerAnisotropy = available.samplerAnisotropy;
  // The blended shadow fragment shader also reads PrimitiveId when
  // surface resolve is off. Enable its SPIR-V capability when available.
  enabled.geometryShader = available.geometryShader;
  // The Lit pass writes each pixel's roughness for the next frame's specular lobe rays (mesh.frag
  // areaStoreRoughness): its lighting buffer is writable in every variant, which Vulkan admits only with
  // fragment stores (universal on desktop GPUs).
  if (!available.fragmentStoresAndAtomics)
    throw std::runtime_error("Lit shading requires fragmentStoresAndAtomics");
  enabled.fragmentStoresAndAtomics = VK_TRUE;
  // Preset choices are optional capabilities. Explicit diagnostic choices
  // retain the errors below instead of silently selecting another path.
  const uint32_t multisampleSurfaceImages =
      samples == VK_SAMPLE_COUNT_4_BIT ? 1u : 0u;
  const uint32_t automaticExtraImages = (surfaceVisibilityStride ? 5u : 1u) +
                                        multisampleSurfaceImages +
                                        (surfaceResultReuseRequested ? 7u
                                         : surfaceHistoryRequested   ? 3u
                                                                     : 0u) +
                                        (environmentProbeRequested ? 1u : 0u);
  const uint32_t automaticSetImages =
      (visibilityRequested ? 12u : 10u) + automaticExtraImages;
  const uint32_t automaticStageImages =
      (visibilityRequested && samples != VK_SAMPLE_COUNT_1_BIT ? 10u : 8u) +
      automaticExtraImages;
  if (surfaceResolveRequested && !std::getenv("OVR_SURFACE_RESOLVE") &&
      (!available.geometryShader || props.limits.maxBoundDescriptorSets < 5 ||
       props.limits.maxDescriptorSetSampledImages <= automaticSetImages ||
       props.limits.maxDescriptorSetSamplers <= automaticSetImages ||
       props.limits.maxPerStageDescriptorSampledImages <=
           automaticStageImages ||
       props.limits.maxPerStageDescriptorSamplers <= automaticStageImages)) {
    surfaceResolveRequested = false;
  }
  if (surfaceResolveRequested) {
    VkImageFormatProperties identities{};
    const auto support = vkGetPhysicalDeviceImageFormatProperties(
        physical, VK_FORMAT_R32G32_UINT, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
        &identities);
    if (support != VK_SUCCESS && support != VK_ERROR_FORMAT_NOT_SUPPORTED)
      check(support);
    if (support != VK_SUCCESS || !(identities.sampleCounts & samples)) {
      if (std::getenv("OVR_SURFACE_RESOLVE"))
        throw std::runtime_error(
            "Surface identity image sample count unsupported");
      surfaceResolveRequested = false;
    }
    if (surfaceResolveRequested && samples == VK_SAMPLE_COUNT_4_BIT) {
      // The nearest-covered identity resolve samples the original depth
      // samples. Framebuffer sample-count limits alone do not guarantee this
      // combined D32 sampled/attachment usage on every device.
      VkImageFormatProperties depth{};
      const auto depthSupport = vkGetPhysicalDeviceImageFormatProperties(
          physical, VK_FORMAT_D32_SFLOAT, VK_IMAGE_TYPE_2D,
          VK_IMAGE_TILING_OPTIMAL,
          VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
              VK_IMAGE_USAGE_SAMPLED_BIT,
          0, &depth);
      if (depthSupport != VK_SUCCESS &&
          depthSupport != VK_ERROR_FORMAT_NOT_SUPPORTED)
        check(depthSupport);
      if (depthSupport != VK_SUCCESS || !(depth.sampleCounts & samples)) {
        if (std::getenv("OVR_SURFACE_RESOLVE"))
          throw std::runtime_error(
              "Surface resolve requires sampled 4x D32 depth attachments");
        surfaceResolveRequested = false;
      }
    }
  }
  if (surfaceResolveRequested && visibilityRequested &&
      samples == VK_SAMPLE_COUNT_1_BIT) {
    VkImageFormatProperties receiver{};
    const auto support = vkGetPhysicalDeviceImageFormatProperties(
        physical, VK_FORMAT_R32G32B32A32_SFLOAT, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
            VK_IMAGE_USAGE_STORAGE_BIT,
        0, &receiver);
    if (support != VK_SUCCESS && support != VK_ERROR_FORMAT_NOT_SUPPORTED)
      check(support);
    if (support != VK_SUCCESS ||
        !(receiver.sampleCounts & VK_SAMPLE_COUNT_1_BIT) ||
        props.limits.maxPerStageDescriptorStorageImages < 4 ||
        props.limits.maxDescriptorSetStorageImages < 4) {
      if (std::getenv("OVR_SURFACE_RESOLVE"))
        throw std::runtime_error(
            "Surface shadow receivers require RGBA32F storage images and four "
            "storage-image descriptors");
      surfaceResolveRequested = false;
    }
  }
  if (environmentProbeRequested && !std::getenv("OVR_ENVIRONMENT_PROBES")) {
    VkFormatProperties format;
    vkGetPhysicalDeviceFormatProperties(physical, VK_FORMAT_R16G16B16A16_SFLOAT,
                                        &format);
    const VkFormatFeatureFlags required =
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT |
        VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT;
    VkImageFormatProperties image{};
    const auto support = vkGetPhysicalDeviceImageFormatProperties(
        physical, VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TYPE_3D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT, 0, &image);
    if (support != VK_SUCCESS && support != VK_ERROR_FORMAT_NOT_SUPPORTED)
      check(support);
    const uint32_t depth =
        (environmentProbeAxis + OVR_ENVIRONMENT_PROBE_GUARDS) *
        OVR_ENVIRONMENT_PROBE_COEFFICIENTS * OVR_ENVIRONMENT_PROBE_SOURCES;
    const uint32_t storageImages =
        3u + (visibilityRequested && surfaceResolveRequested &&
                      samples == VK_SAMPLE_COUNT_1_BIT ? 4u : 2u);
    if (textureLimit <= 3 ||
        props.limits.maxPerStageDescriptorStorageImages < storageImages ||
        props.limits.maxDescriptorSetStorageImages < storageImages ||
        (format.optimalTilingFeatures & required) != required ||
        support != VK_SUCCESS || environmentProbeAxis > image.maxExtent.width ||
        environmentProbeAxis > image.maxExtent.height ||
        depth > image.maxExtent.depth) {
      environmentProbeRequested = false;
      if (!std::getenv("OVR_ENVIRONMENT_PROBE_RADIANCE"))
        environmentProbeRadianceRequested = false;
    }
  }
  if (profileShadowSamples && (!boundedVisibility || !profileShadowWork ||
                               timestampsPerFrame != profileTimestampCount))
    throw std::invalid_argument("Shadow sample diagnostics require bounded "
                                "shadow work and GPU/work profiling");
  if (profileShadowReuse &&
      (!boundedVisibility || !visibilityRequested ||
       samples != VK_SAMPLE_COUNT_1_BIT || areaShadowRaySamples ||
       directSamples() || profileShadowSamples))
    throw std::invalid_argument(
        "Shadow reuse diagnostics require bounded 1x cached PCSS visibility "
        "without ray/direct sampling or sample counters");
  if (reuseShadowTiles &&
      (!visibilityRequested || samples != VK_SAMPLE_COUNT_1_BIT ||
       areaShadowRaySamples || directSamples() || areaMultiview ||
       profileShadowSamples || profileShadowReuse))
    throw std::invalid_argument(
        "Shadow tile reuse requires 1x single-origin cached PCSS without "
        "ray/direct sampling or sample diagnostics");
  if (profileShadowTiles && !reuseShadowTiles)
    throw std::invalid_argument(
        "Shadow tile counters require shadow tile reuse");
  if (areaShadowPcf &&
      (samples != VK_SAMPLE_COUNT_1_BIT || reuseShadowTiles ||
       profileShadowReuse || areaShadowRaySamples || directSamples()))
    throw std::invalid_argument(
        "Sampled PCF area shadows require 1x ordinary raster lighting without "
        "tile reuse, reuse diagnostics or ray/direct sampling");
  if (areaShadowMoments &&
      (samples != VK_SAMPLE_COUNT_1_BIT || !visibilityRequested ||
       reuseShadowTiles || profileShadowReuse || profileShadowSamples ||
       areaShadowRaySamples || directSamples() || areaVisibilityOptions))
    throw std::invalid_argument(
        "Filterable area shadows require ordinary 1x cached raster visibility");
  if (directRasterSamples && directLightRays)
    throw std::invalid_argument(
        "Choose raster or ray direct sampling, not both");
  if (directLightSeparate &&
      (!directSamples() || props.limits.maxBoundDescriptorSets < 7))
    throw std::invalid_argument("Separate direct lighting requires sampled "
                                "direct lighting and seven descriptor sets");
  if (profileAreaLobes != 7u && directSamples())
    throw std::invalid_argument(
        "Area-lobe profiling requires analytic rectangular lighting");
  if (directSamples() &&
      (!surfaceResolveRequested || samples != VK_SAMPLE_COUNT_1_BIT ||
       rayVisibilityRequested ||
       areaShadowRaySamples || areaMultiview || profileShadowSamples ||
       (surfaceVisibilityStride && !surfaceMaterialPrepared)))
    throw std::invalid_argument(
        "Direct light sampling requires Vulkan 1x surface resolve, raster "
        "environment, and either combined or prepared queued environment "
        "shading; incompatible with per-light ray shadows, multiview and PCSS "
        "counters");
  if (areaShadowRaySamples &&
      ((profileShadowSamples && !areaShadowSoftware) || areaMultiview))
    throw std::invalid_argument(
        "Hardware ray shadows cannot use PCSS counters; finite connections "
        "cannot use four-origin shadow mode");
  if (areaShadowBatched &&
      (!areaShadowSoftware || samples != VK_SAMPLE_COUNT_1_BIT))
    throw std::invalid_argument("Private batched software shadows require "
                                "software connections and 1x samples");
  if (areaShadowRaySamples && !visibilityRequested)
    throw std::invalid_argument(
        "Ray area shadows require supported, enabled compute visibility");
  if (areaShadowSoftware && (rayVisibilityRequested || directLightRays))
    throw std::invalid_argument(
        "Software area visibility cannot share the hardware query backend");
  if (areaSolidAngleProposal && !areaShadowRaySamples)
    throw std::invalid_argument(
        "Solid-angle area proposal requires OVR_AREA_SHADOW_RAY_SAMPLES");
  if (surfaceHistoryRequested &&
      (!surfaceMotion || !surfaceMaterialPrepared || rayDiffuseSamples == 0))
    throw std::invalid_argument("Surface history requires motion, prepared "
                                "materials and nonzero ray diffuse samples");
  if (surfaceResultReuseRequested &&
      (!surfaceMotion || !surfaceMaterialPrepared || rayVisibilityRequested ||
       surfaceHistoryRequested || directLightSeparate))
    throw std::invalid_argument(
        "Exact environment reuse requires prepared queued raster visibility, "
        "motion, and a dedicated history descriptor set");
  if (environmentProbeRequested &&
      (rayVisibilityRequested || surfaceVisibilityStride ||
       surfaceVisibilityQueued || surfaceMaterialPrepared ||
       surfaceHistoryRequested || surfaceResultReuseRequested ||
       directSamples() || samples != VK_SAMPLE_COUNT_1_BIT))
    throw std::invalid_argument(
        "Environment probes require combined raster shading without queued "
        "visibility, prepared materials, ray queries or per-pixel history");
  if (environmentProbeRadianceRequested &&
      (!environmentProbeRequested || profileEnvironmentLobes != 7u))
    throw std::invalid_argument("Environment probe radiance requires probes "
                                "and all lobe diagnostics enabled");
  const uint32_t skySetImages = (visibilityRequested ? 12u : 10u) +
                                (surfaceVisibilityStride ? 5u : 1u) +
                                (surfaceResultReuseRequested ? 7u
                                 : surfaceHistoryRequested   ? 3u
                                                             : 0u) +
                                (environmentProbeRequested ? 1u : 0u) + 2u;
  const uint32_t skyStageImages =
      (visibilityRequested && samples != VK_SAMPLE_COUNT_1_BIT ? 10u : 8u) +
      (surfaceVisibilityStride ? 5u : 1u) +
      (surfaceResultReuseRequested ? 7u
       : surfaceHistoryRequested   ? 3u
                                   : 0u) +
      (environmentProbeRequested ? 1u : 0u) + 2u;
  if (skyVisibilityRequested &&
      (!environmentProbeRequested || !surfaceResolveRequested ||
       environmentProbeRadianceRequested || adaptiveShadingMode ||
       diffuseIrradianceOptions || areaShadowSoftware ||
       areaVisibilityOptions || surfaceVisibilityStride ||
       directLightSeparate || samples != VK_SAMPLE_COUNT_1_BIT ||
       props.limits.maxBoundDescriptorSets < 6 ||
       props.limits.maxPerStageDescriptorStorageBuffers < 6 ||
       props.limits.maxDescriptorSetStorageBuffers < 6 ||
       props.limits.maxDescriptorSetSampledImages <= skySetImages ||
       props.limits.maxDescriptorSetSamplers <= skySetImages ||
       props.limits.maxPerStageDescriptorSampledImages <= skyStageImages ||
       props.limits.maxPerStageDescriptorSamplers <= skyStageImages)) {
    if (std::getenv("OVR_DIFFUSE_SKY_VISIBILITY"))
      throw std::invalid_argument(
          "Diffuse sky visibility requires combined 1x surface-probe shading "
          "and adequate descriptor capacity");
    skyVisibilityRequested = false;
  }
  if (skyVisibilityRequested) {
    VkImageFormatProperties sky{};
    const auto supported = vkGetPhysicalDeviceImageFormatProperties(
        physical, VK_FORMAT_R32G32B32A32_SFLOAT, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT, 0, &sky);
    if (supported != VK_SUCCESS ||
        !(sky.sampleCounts & VK_SAMPLE_COUNT_1_BIT)) {
      if (std::getenv("OVR_DIFFUSE_SKY_VISIBILITY"))
        throw std::runtime_error(
            "Diffuse sky visibility image format unsupported");
      skyVisibilityRequested = false;
    }
  }
  if (environmentPlaneMomentsRequested &&
      (!environmentProbeRequested || environmentProbeRadianceRequested ||
       adaptiveShadingMode))
    throw std::invalid_argument(
        "Experimental environment plane moments require prepared-source probes "
        "and ordinary shading");
  if ((surfaceHistoryRequested || surfaceResultReuseRequested) &&
      props.limits.maxBoundDescriptorSets < 7)
    throw std::runtime_error("Surface history requires seven descriptor sets");
  if (surfaceMotion && !surfaceResolveRequested)
    throw std::invalid_argument(
        "Surface motion requires OVR_SURFACE_RESOLVE=1");
  // These private caches contain one material/visibility result per pixel.
  // A 4x pixel can contain several unrelated winners; until the cache stores
  // that identity explicitly, do not broadcast its representative to them.
  if (samples != VK_SAMPLE_COUNT_1_BIT &&
      (surfaceVisibilityStride || surfaceVisibilityQueued ||
       surfaceMaterialPrepared || surfaceHistoryRequested ||
       surfaceResultReuseRequested))
    throw std::invalid_argument(
        "Prepared surface materials, visibility and history require 1x samples");
  if (surfaceMaterialPrepared && !surfaceVisibilityQueued)
    throw std::invalid_argument(
        "Material preparation requires queued surface visibility");
  if (surfaceVisibilityQueued && !surfaceVisibilityStride)
    throw std::invalid_argument(
        "Queued visibility requires separated visibility");
  if (surfaceVisibilityStride && !surfaceResolveRequested)
    throw std::invalid_argument(
        "Separated surface visibility requires OVR_SURFACE_RESOLVE=1");
  if (profileSurfaceVisibility && !surfaceVisibilityStride)
    throw std::invalid_argument("Surface visibility counters require "
                                "separated visibility");
  if (screenReflectionsRequested) {
    if (!available.fragmentStoresAndAtomics || !surfaceResolveRequested ||
        adaptiveShadingMode)
      throw std::invalid_argument("Screen reflections require fragment stores "
                                  "and non-adaptive surface resolve");
    enabled.fragmentStoresAndAtomics = VK_TRUE;
    if (textureLimit <= 1)
      throw std::runtime_error(
          "Screen reflection descriptor resources unsupported");
    --textureLimit;
  }
  if (diffuseIrradianceOptions) {
    if (diffuseIrradianceOptions->visibilityHistory &&
        !diffuseIrradianceOptions->visibilityPreparation)
      throw std::invalid_argument(
          "GI visibility history requires prepared cell connectivity");
    if (diffuseIrradianceOptions->visibilityPreparation &&
        (diffuseIrradianceOptions->receiverCache ||
         diffuseIrradianceOptions->connectivity !=
             detail::DiffuseConnectivity::CellCandidates))
      throw std::invalid_argument(
          "Visibility preparation requires uncached cell connectivity");
    if (!surfaceResolveRequested || adaptiveShadingMode || surfaceVisibilityStride ||
        directSamples() || rayVisibilityRequested ||
        (areaShadowRaySamples && !areaRaysBesideGi()) || directLightRays ||
        samples != VK_SAMPLE_COUNT_1_BIT)
      throw std::invalid_argument("Private diffuse irradiance requires "
                                  "combined portable 1x surface shading");
    const char *giProfile = std::getenv("OVR_PROFILE_DIFFUSE_GI");
    if (diffuseIrradianceOptions->connectivity ==
            detail::DiffuseConnectivity::CellCandidates &&
        giProfile && std::strcmp(giProfile, "1") == 0) {
      if (!available.fragmentStoresAndAtomics)
        throw std::runtime_error(
            "Diffuse cell counters require fragment stores and atomics");
      enabled.fragmentStoresAndAtomics = VK_TRUE;
    }
    const bool receivers = diffuseIrradianceOptions->receiverCache.has_value();
    if (receivers) {
      if (!available.fragmentStoresAndAtomics)
        throw std::runtime_error(
            "Diffuse receivers require fragment stores and atomics");
      enabled.fragmentStoresAndAtomics = VK_TRUE;
    }
    const bool receiverResolve =
        receivers && diffuseIrradianceOptions->receiverCache->resolveStride > 1;
    const uint32_t pages = uint32_t(pageLookupRequested());
    const uint32_t history =
        uint32_t(diffuseIrradianceOptions->visibilityHistory);
    if (history &&
        (props.limits.maxBoundDescriptorSets < 6 ||
         props.limits.maxPerStageDescriptorUniformBuffers <
             4u + history + uint32_t(areaVisibilityOptions.has_value()) +
                 uint32_t(areaShadowMoments)))
      throw std::runtime_error(
          "GI visibility history descriptor resources unsupported");
    const uint32_t storageBindings =
        17u + (surfaceMotion ? 2u : 0u) + (receivers ? 1u : 0u) +
        uint32_t(receiverResolve) + pages +
        uint32_t(diffuseIrradianceOptions->visibilityPreparation) +
        3u * history;
    if (props.limits.maxPerStageDescriptorStorageBuffers < storageBindings ||
        props.limits.maxDescriptorSetStorageBuffers < storageBindings + 1u ||
        props.limits.maxPerStageResources <=
            27u + 3u * uint32_t(receivers) + 6u * uint32_t(receiverResolve) +
                pages +
                uint32_t(diffuseIrradianceOptions->visibilityPreparation) +
                4u * history ||
        (receiverResolve &&
         (props.limits.maxPerStageDescriptorStorageImages < 7u ||
          props.limits.maxDescriptorSetStorageImages < 7u)))
      throw std::runtime_error(
          "Diffuse irradiance descriptor resources unsupported");
    textureLimit = std::min(
        textureLimit,
        descriptorRoom(
            props.limits.maxPerStageResources,
            27u + 3u * uint32_t(receivers) + 6u * uint32_t(receiverResolve) +
                pages +
                uint32_t(diffuseIrradianceOptions->visibilityPreparation) +
                4u * history));
  }
  if (surfaceVisibilityStride) {
    if (props.limits.maxBoundDescriptorSets < 6 ||
        !available.fragmentStoresAndAtomics ||
        props.limits.maxColorAttachments < 4)
      throw std::runtime_error(
          "Separated visibility requires six descriptor sets, fragment "
          "storage writes and four color attachments");
    enabled.fragmentStoresAndAtomics = VK_TRUE;
    textureLimit =
        std::min(textureLimit, descriptorRoom(props.limits.maxPerStageResources,
                                              surfaceMaterialPrepared   ? 34u
                                              : surfaceVisibilityQueued ? 33u
                                                                        : 31u));
  }
  if (areaVisibilityOptions) {
    if (!available.fragmentStoresAndAtomics || !surfaceResolveRequested)
      throw std::runtime_error("Retained area visibility requires fragment "
                               "storage atomics and surface resolve");
    enabled.fragmentStoresAndAtomics = VK_TRUE;
  }
  if (surfaceResolveRequested) {
    if (surfaceResultReuseRequested)
      textureLimit = std::min(
          textureLimit, descriptorRoom(props.limits.maxPerStageResources, 51));
    if (surfaceHistoryRequested)
      textureLimit = std::min(
          textureLimit, descriptorRoom(props.limits.maxPerStageResources, 46));
    if (surfaceMotion)
      textureLimit = std::min(
          textureLimit, descriptorRoom(props.limits.maxPerStageResources,
                                       36u + multisampleSurfaceImages));
    if (!available.geometryShader || props.limits.maxBoundDescriptorSets < 5)
      throw std::runtime_error(
          "Surface resolve requires primitive IDs and five descriptor sets");
    textureLimit = std::min(textureLimit,
                            descriptorRoom(props.limits.maxPerStageResources,
                                           (skyVisibilityRequested ? 27u : 26u) +
                                               multisampleSurfaceImages));
    // The ID image and optional four visibility images are additional to
    // the lighting/environment descriptors counted above.
    const uint32_t extraImages = (surfaceVisibilityStride ? 5u : 1u) +
                                 multisampleSurfaceImages +
                                 (surfaceResultReuseRequested ? 7u
                                  : surfaceHistoryRequested   ? 3u
                                                              : 0u) +
                                 (environmentProbeRequested ? 1u : 0u) +
                                 (skyVisibilityRequested ? 1u : 0u);
    const uint32_t setImages = (visibilityRequested ? 12u : 10u) + extraImages;
    const uint32_t stageImages =
        (visibilityRequested && samples != VK_SAMPLE_COUNT_1_BIT ? 10u : 8u) +
        extraImages;
    if (props.limits.maxDescriptorSetSampledImages <= setImages ||
        props.limits.maxDescriptorSetSamplers <= setImages ||
        props.limits.maxPerStageDescriptorSampledImages <= stageImages ||
        props.limits.maxPerStageDescriptorSamplers <= stageImages)
      throw std::runtime_error(
          "Insufficient sampled-image capacity for surface resolve");
    textureLimit = std::min(
        {textureLimit, props.limits.maxDescriptorSetSampledImages - setImages,
         props.limits.maxDescriptorSetSamplers - setImages,
         props.limits.maxPerStageDescriptorSampledImages - stageImages,
         props.limits.maxPerStageDescriptorSamplers - stageImages});
  }
  if (available.multiDrawIndirect && available.drawIndirectFirstInstance) {
    enabled.multiDrawIndirect = enabled.drawIndirectFirstInstance = VK_TRUE;
    maxCaptureIndirectDraws = props.limits.maxDrawIndirectCount;
  }
  VkPhysicalDeviceVulkan11Features f11{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES};
  if (geometryLod && !gpuCameraCull && !geometryLodExplicit) geometryLod = false;
  if ((gpuMeshletCull || geometryLod) && !gpuCameraCull)
    throw std::invalid_argument(
        "GPU geometry culling/LOD requires OVR_GPU_CAMERA_CULL=1");
  gpuShadowRequested |= gpuShadowDependenciesRequested;
  if (gpuCameraCull || gpuCaptureRequested || gpuShadowRequested) {
    VkPhysicalDeviceVulkan12Features available12{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceVulkan11Features available11{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES};
    VkPhysicalDeviceFeatures2 features{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    features.pNext = &available11;
    available11.pNext = &available12;
    vkGetPhysicalDeviceFeatures2(physical, &features);
    if (gpuCaptureRequested &&
        (!maxCaptureIndirectDraws || !available12.drawIndirectCount)) {
      if (gpuCaptureExplicit)
        throw std::runtime_error(
            "GPU capture work requires multi-draw indirect and indirect count");
      gpuCaptureRequested = false;
    }
    if (!maxCaptureIndirectDraws || !available12.drawIndirectCount)
      gpuShadowRequested = false;
    const uint32_t cameraStorageBindings =
        geometryLod && (!regionalGeometry || regionalWholeRangeLod) ? 8u
        : gpuMeshletCull                 ? 7u
        : cameraOccluderIndices && !automaticCameraOcclusion ? 6u
                                        : 5u;
    const bool supported =
        maxCaptureIndirectDraws >= detail::CameraWork::blockSize &&
        available11.shaderDrawParameters && available12.drawIndirectCount &&
        props.limits.maxPerStageDescriptorStorageBuffers >=
            cameraStorageBindings &&
        props.limits.maxDescriptorSetStorageBuffers >= cameraStorageBindings;
    if (gpuCameraCull && !supported && !std::getenv("OVR_GPU_CAMERA_CULL"))
      gpuCameraCull = false;
    else if (gpuCameraCull && !supported)
      throw std::runtime_error(
          "GPU camera culling requires multi-draw indirect, shader draw "
          "parameters, indirect count and sufficient storage descriptors");
    f11.shaderDrawParameters = gpuCameraCull;
  }
  if (automaticCameraOcclusion && cameraOccluderIndices) {
    // Preserve ordinary GPU culling on devices that cannot support its optional
    // sixth storage binding or the sampled depth/min-max hierarchy formats.
    if (!gpuCameraCull || props.limits.maxPerStageDescriptorStorageBuffers < 6 ||
        props.limits.maxDescriptorSetStorageBuffers < 6)
      cameraOccluderIndices = 0;
    else {
      try {
        if (!detail::CameraOcclusion::supported(physical, samples))
          cameraOccluderIndices = 0;
      } catch (const detail::CameraOcclusion::Unavailable&) {
        cameraOccluderIndices = 0;
      }
    }
  }
  VkDeviceCreateInfo di{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
  di.pEnabledFeatures = &enabled;
  VkPhysicalDeviceVulkan12Features f12{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
  f12.pNext = &f13;
  f12.drawIndirectCount =
      gpuCameraCull || gpuCaptureRequested || gpuShadowRequested;
  f11.pNext = &f12;
  f12.timelineSemaphore = timelineAvailable;
  f12.shaderSampledImageArrayNonUniformIndexing = VK_TRUE;
  f12.runtimeDescriptorArray = VK_TRUE;
  f12.descriptorBindingPartiallyBound = VK_TRUE;
  f12.descriptorBindingVariableDescriptorCount = VK_TRUE;
  di.pNext = &f11;
  di.queueCreateInfoCount = 1;
  di.pQueueCreateInfos = &qi;
  uint32_t extensionCount = 0;
  check(vkEnumerateDeviceExtensionProperties(physical, nullptr, &extensionCount,
                                             nullptr));
  std::vector<VkExtensionProperties> extensions(extensionCount);
  check(vkEnumerateDeviceExtensionProperties(physical, nullptr, &extensionCount,
                                             extensions.data()));
  const auto hasExtension = [&](const char *name) {
    return std::any_of(extensions.begin(), extensions.end(),
                       [name](const auto &extension) {
                         return std::strcmp(extension.extensionName, name) == 0;
                       });
  };
  const bool externalFd =
      hasExtension(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME);
  externalMemory = externalFd;
  dmaBufMemory =
      externalFd && hasExtension(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME);
  VkPhysicalDeviceExternalBufferInfo externalInfo{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_BUFFER_INFO};
  externalInfo.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                       VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                       VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
  externalInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
  VkExternalBufferProperties externalProperties{
      VK_STRUCTURE_TYPE_EXTERNAL_BUFFER_PROPERTIES};
  vkGetPhysicalDeviceExternalBufferProperties(physical, &externalInfo,
                                              &externalProperties);
  externalMemory &=
      (externalProperties.externalMemoryProperties.externalMemoryFeatures &
       VK_EXTERNAL_MEMORY_FEATURE_EXPORTABLE_BIT) != 0;
  externalInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
  externalProperties = {VK_STRUCTURE_TYPE_EXTERNAL_BUFFER_PROPERTIES};
  vkGetPhysicalDeviceExternalBufferProperties(physical, &externalInfo,
                                              &externalProperties);
  dmaBufMemory &=
      (externalProperties.externalMemoryProperties.externalMemoryFeatures &
       VK_EXTERNAL_MEMORY_FEATURE_EXPORTABLE_BIT) != 0;
  std::vector<const char *> enabledExtensions;
  if (externalMemory || dmaBufMemory)
    enabledExtensions.push_back(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME);
  if (dmaBufMemory)
    enabledExtensions.push_back(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME);
  drmModifierImages = dmaBufMemory &&
      hasExtension(VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME);
  if (drmModifierImages)
    enabledExtensions.push_back(VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME);
  VkPhysicalDevicePipelineExecutablePropertiesFeaturesKHR executableFeatures{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PIPELINE_EXECUTABLE_PROPERTIES_FEATURES_KHR};
  if (std::getenv("OVR_PROFILE_PIPELINES")) {
    const bool supported = std::any_of(
        extensions.begin(), extensions.end(), [](const auto &extension) {
          return std::strcmp(
                     extension.extensionName,
                     VK_KHR_PIPELINE_EXECUTABLE_PROPERTIES_EXTENSION_NAME) == 0;
        });
    if (supported) {
      VkPhysicalDeviceFeatures2 query{
          VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
      query.pNext = &executableFeatures;
      vkGetPhysicalDeviceFeatures2(physical, &query);
      pipelineStatistics = executableFeatures.pipelineExecutableInfo;
    }
    if (pipelineStatistics) {
      enabledExtensions.push_back(
          VK_KHR_PIPELINE_EXECUTABLE_PROPERTIES_EXTENSION_NAME);
      f13.pNext = &executableFeatures;
    } else {
      std::fprintf(stderr,
                   "OVRPIPELINE statistics unsupported on this device\n");
    }
  }
  VkPhysicalDeviceRayQueryFeaturesKHR rayQuery{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
  VkPhysicalDeviceAccelerationStructureFeaturesKHR acceleration{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
  if (rayVisibilityRequested || (areaShadowRaySamples && !areaShadowSoftware) ||
      directLightRays || giRayQueryRequested) {
    for (const char *extension :
         {VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME,
          VK_KHR_RAY_QUERY_EXTENSION_NAME,
          VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME}) {
      if (std::none_of(extensions.begin(), extensions.end(),
                       [&](const auto &e) {
                         return std::strcmp(e.extensionName, extension) == 0;
                       }))
        throw std::runtime_error(
            std::string("Experimental ray visibility requires ") + extension);
      enabledExtensions.push_back(extension);
    }
    VkPhysicalDeviceVulkan12Features query12{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceFeatures2 query{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    query.pNext = &query12;
    query12.pNext = &rayQuery;
    rayQuery.pNext = &acceleration;
    vkGetPhysicalDeviceFeatures2(physical, &query);
    if (!query12.bufferDeviceAddress || !rayQuery.rayQuery ||
        !acceleration.accelerationStructure)
      throw std::runtime_error(
          "Experimental ray visibility features unsupported");
    rayQuery = {VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
    acceleration = {
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    rayQuery.rayQuery = VK_TRUE;
    acceleration.accelerationStructure = VK_TRUE;
    f12.bufferDeviceAddress = VK_TRUE;
    acceleration.pNext = f13.pNext;
    rayQuery.pNext = &acceleration;
    f13.pNext = &rayQuery;
    textureLimit = std::min(
        textureLimit, descriptorRoom(props.limits.maxPerStageResources, 22));
  }
  if (profileAdaptiveShading && !adaptiveShadingMode)
    throw std::invalid_argument(
        "Adaptive shading profiling requires OVR_ADAPTIVE_SHADING");
  if (areaShadowSoftware || areaVisibilityOptions) {
    if (props.limits.maxPerStageResources <= 24)
      throw std::runtime_error(
          "Software visibility descriptor resources unsupported");
    textureLimit = std::min(
        textureLimit, descriptorRoom(props.limits.maxPerStageResources, 24));
  }
  if (adaptiveShadingMode) {
    if (!surfaceResolveRequested || samples != VK_SAMPLE_COUNT_1_BIT ||
        surfaceVisibilityStride || surfaceMaterialPrepared || directSamples() ||
        surfaceHistoryRequested || surfaceResultReuseRequested ||
        rayVisibilityRequested || props.limits.maxBoundDescriptorSets < 6)
      throw std::invalid_argument(
          "Adaptive shading requires combined 1x raster surface resolve and "
          "six descriptor sets");
    VkImageFormatProperties imageProperties{};
    check(vkGetPhysicalDeviceImageFormatProperties(
        physical, VK_FORMAT_R8G8B8A8_UNORM, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
            VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
        0, &imageProperties));
    if (linearSceneColorRequested) {
      if (props.limits.maxPerStageDescriptorStorageImages < 2 ||
          props.limits.maxDescriptorSetStorageImages < 2 || textureLimit <= 1)
        throw std::runtime_error(
            "Adaptive linear HDR descriptor limits unsupported");
      --textureLimit;
    }
  }
#ifdef OVR_VULKAN_MESH
  VkPhysicalDeviceMeshShaderFeaturesEXT meshFeatures{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MESH_SHADER_FEATURES_EXT};
  if (regionalMeshRequested && regionalGeometry && surfaceResolveRequested) {
    const auto mesh = detail::MeshCapabilities::query(physical);
    if (const auto reason = mesh.unavailable(); !reason.empty())
      std::fprintf(stderr,
                   "OVRMESH unavailable=%.*s; retaining indexed rendering\n",
                   int(reason.size()), reason.data());
    else {
      meshMaxGroups = std::min(mesh.properties.maxMeshWorkGroupCount[0],
                               mesh.properties.maxMeshWorkGroupTotalCount);
      meshFeatures.meshShader = VK_TRUE;
      // Mesh invocation queries can radically change execution cost (over 80x
      // in the Intel scene on the A6000). Keep ordinary pass profiling on the
      // compatible fragment-only mask; opt in explicitly for attribution.
      const char *meshQueries = std::getenv("OVR_PROFILE_MESH_INVOCATIONS");
      if (meshQueries && std::strcmp(meshQueries, "0") != 0 &&
          std::strcmp(meshQueries, "1") != 0)
        throw std::invalid_argument("OVR_PROFILE_MESH_INVOCATIONS must be 0 or 1");
      meshQuerySupported = profileRasterCounters && mesh.features.meshShaderQueries &&
                           meshQueries && std::strcmp(meshQueries, "1") == 0;
      meshFeatures.meshShaderQueries = meshQuerySupported;
      meshFeatures.pNext = f13.pNext;
      f13.pNext = &meshFeatures;
      enabledExtensions.push_back(VK_EXT_MESH_SHADER_EXTENSION_NAME);
    }
  }
#else
  if (regionalMeshRequested)
    std::fprintf(stderr, "OVRMESH unavailable=build-toolchain; retaining indexed rendering\n");
#endif
  di.enabledExtensionCount = uint32_t(enabledExtensions.size());
  if (environmentProbeRequested) {
    const uint32_t storageImages =
        3u + (visibilityRequested && surfaceResolveRequested &&
                      samples == VK_SAMPLE_COUNT_1_BIT ? 4u : 2u);
    if (textureLimit <= 3 ||
        props.limits.maxPerStageDescriptorStorageImages < storageImages ||
        props.limits.maxDescriptorSetStorageImages < storageImages)
      throw std::runtime_error(
          "Environment probe descriptor limits unsupported");
    textureLimit -= 3;
  }
  di.ppEnabledExtensionNames = enabledExtensions.data();
  if (areaShadowMoments) {
    if (textureLimit <= 2)
      throw std::runtime_error(
          "Insufficient descriptor capacity for filterable area shadows");
    textureLimit -= 2; // One sampled moment array and one evaluation UBO.
  }
  // The common arena adds one storage resource beside the image array.
  if (textureLimit)
    --textureLimit;
  if (!textureLimit)
    throw std::runtime_error("Insufficient sampled-image or per-stage "
                             "descriptor capacity for raster rendering");
  // Policy descriptors share the variable image/sampler array. Reserve their
  // complete resource cost before exposing the image capacity to consumers.
  if (textureLimit <= OVR_MATERIAL_NATIVE_SAMPLERS)
    throw std::runtime_error("Insufficient descriptor capacity for material sampling policies");
  textureLimit -= OVR_MATERIAL_NATIVE_SAMPLERS;
  VkPhysicalDeviceIDProperties ids{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES};
  VkPhysicalDeviceDepthStencilResolveProperties resolveProperties{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DEPTH_STENCIL_RESOLVE_PROPERTIES};
  ids.pNext = &resolveProperties;
  VkPhysicalDeviceProperties2 properties{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext = &ids;
  vkGetPhysicalDeviceProperties2(physical, &properties);
  if (!(properties.properties.limits.framebufferColorSampleCounts & samples) ||
      !(properties.properties.limits.framebufferDepthSampleCounts & samples) ||
      (samples != VK_SAMPLE_COUNT_1_BIT &&
       !(resolveProperties.supportedDepthResolveModes &
         VK_RESOLVE_MODE_MAX_BIT)))
    throw std::runtime_error(
        "Requested samples or nearest-depth resolve unsupported");
  std::copy_n(ids.deviceUUID, 16, deviceUUID.begin());
  initMark("instance-and-device-selection");
  check(vkCreateDevice(physical, &di, nullptr, &device));
  deviceLifetime->physical = physical;
  deviceLifetime->device = device;
  hostBytePool = vulkan::HostBytePool::create(deviceLifetime);
  pipelineCache = std::make_unique<detail::PipelineCache>(physical, device);
  if (rayVisibilityRequested || (areaShadowRaySamples && !areaShadowSoftware) ||
      directLightRays || giRayQueryRequested) {
    rayScene = std::make_unique<detail::RayScene>(physical, device, frameCount);
    // GI-only: traversal for connection rays; other ray users keep the
    // material-table scene (and its common-material exclusion).
    rayScene->setGiTraversal(giRayQueryRequested && !rayVisibilityRequested &&
                             !(areaShadowRaySamples && !areaShadowSoftware) && !directLightRays);
  }
  const bool softwareSceneSupported =
      properties.properties.limits.maxPerStageDescriptorStorageBuffers >= 6 &&
      properties.properties.limits.maxDescriptorSetStorageBuffers >= 6;
  if (areaShadowSoftware || diffuseIrradianceOptions || areaVisibilityOptions ||
      (softwareDepthCaptureRequested && !rayScene && softwareSceneSupported)) {
    softwareScene = std::make_unique<detail::SoftwareScene>(
        physical, device, frameCount,
        diffuseIrradianceOptions.has_value() || softwareDepthCaptureRequested,
        areaVisibilityOptions.has_value(), pipelineCache->handle());
    pipelineCache->markDirty();
  }
  initMark("device-and-scenes");
  vkGetDeviceQueue(device, family, 0, &queue);
  vkGetDeviceQueue(device, family, separateReadback ? 1 : 0,
                    &colorReadbackQueue);
  if (initProfile)
    std::fprintf(stderr, "OVRVKINIT color-readback-queue=%u\n",
                 separateReadback ? 1u : 0u);
  if (timelineAvailable) {
    VkSemaphoreTypeCreateInfo type{
        VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO};
    type.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
    VkSemaphoreCreateInfo create{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    create.pNext = &type;
    check(vkCreateSemaphore(device, &create, nullptr, &completionTimeline));
  }
  VkCommandPoolCreateInfo pci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
  pci.queueFamilyIndex = family;
  pci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
  check(vkCreateCommandPool(device, &pci, nullptr, &pool));
  if (timestampBits) {
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_TIMESTAMP;
    qci.queryCount = frameCount * timestampsPerFrame;
    check(vkCreateQueryPool(device, &qci, nullptr, &queries));
    // The area-shadow ms controller's (renderer_state.h areaSparseLevel).
    if (areaShadowRaySamples && !areaShadowSoftware && areaShadowSparse && areaShadowBudgetMs > 0) {
      qci.queryCount = frameCount * 2;
      check(vkCreateQueryPool(device, &qci, nullptr, &areaRayQueries));
    }
  }
  if (profileRasterCounters) {
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_PIPELINE_STATISTICS;
    qci.queryCount = frameCount * rasterQueriesPerFrame();
    qci.pipelineStatistics = VK_QUERY_PIPELINE_STATISTIC_INPUT_ASSEMBLY_VERTICES_BIT |
        VK_QUERY_PIPELINE_STATISTIC_INPUT_ASSEMBLY_PRIMITIVES_BIT |
        VK_QUERY_PIPELINE_STATISTIC_VERTEX_SHADER_INVOCATIONS_BIT |
        VK_QUERY_PIPELINE_STATISTIC_CLIPPING_INVOCATIONS_BIT |
        VK_QUERY_PIPELINE_STATISTIC_CLIPPING_PRIMITIVES_BIT |
        VK_QUERY_PIPELINE_STATISTIC_FRAGMENT_SHADER_INVOCATIONS_BIT;
#ifdef OVR_VULKAN_MESH
    // Vulkan forbids mesh draws inside IA/vertex/clipping statistics queries.
    // A compatible pool still measures all fragment invocations; mesh workgroup
    // queries are enabled independently when supported by the device.
    if (meshMaxGroups)
      qci.pipelineStatistics =
          VK_QUERY_PIPELINE_STATISTIC_FRAGMENT_SHADER_INVOCATIONS_BIT |
          (meshQuerySupported
               ? VK_QUERY_PIPELINE_STATISTIC_MESH_SHADER_INVOCATIONS_BIT_EXT : 0);
#endif
    check(vkCreateQueryPool(device, &qci, nullptr, &rasterQueries));
  }
  for (auto &s : slots) {
    image(s.color, VK_FORMAT_R8G8B8A8_UNORM,
          (scalePercent != 100 ? VK_IMAGE_USAGE_SAMPLED_BIT : 0) |
              VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
              ((adaptiveShadingMode || edgeAaEnabled()) ? VK_IMAGE_USAGE_STORAGE_BIT : 0) |
              VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT);
    image(s.depth, VK_FORMAT_D32_SFLOAT,
          VK_IMAGE_USAGE_SAMPLED_BIT |
              VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
              VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
          VK_IMAGE_ASPECT_DEPTH_BIT);
    multisampleTargets(s.multisampleColor, s.multisampleDepth);
    VkCommandBufferAllocateInfo cai{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    cai.commandPool = pool;
    cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cai.commandBufferCount = 1;
    check(vkAllocateCommandBuffers(device, &cai, &s.cmd));
    VkFenceCreateInfo fi{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    fi.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    check(vkCreateFence(device, &fi, nullptr, &s.fence));
  }
  initMark("frame-targets");
  constexpr VkShaderStageFlags aoStages =
      VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
  VkDescriptorSetLayoutBinding lightingBindings[43]{
      {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, aoStages, nullptr},
      {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       adaptiveShadingMode ? aoStages
                           : VkShaderStageFlags(VK_SHADER_STAGE_FRAGMENT_BIT),
       nullptr},
      {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, aoStages, nullptr},
      {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {5, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {6, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       adaptiveShadingMode ? aoStages
                           : VkShaderStageFlags(VK_SHADER_STAGE_FRAGMENT_BIT),
       nullptr},
      {7, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {8, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      {9, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      {10, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      {11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, aoStages, nullptr},
      {12, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      // The GI update reads the sun cascades at probe hits (H25).
      {13, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1,
       (adaptiveShadingMode || diffuseIrradianceOptions)
           ? aoStages
           : VkShaderStageFlags(VK_SHADER_STAGE_FRAGMENT_BIT),
       nullptr},
      {14, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       (visibilityRequested || adaptiveShadingMode || diffuseIrradianceOptions)
           ? aoStages
           : VkShaderStageFlags(VK_SHADER_STAGE_FRAGMENT_BIT),
       nullptr},
      {15, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       (visibilityRequested || adaptiveShadingMode)
           ? aoStages
           : VkShaderStageFlags(VK_SHADER_STAGE_FRAGMENT_BIT),
       nullptr},
      {16, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       samples != VK_SAMPLE_COUNT_1_BIT
           ? aoStages
           : VkShaderStageFlags(VK_SHADER_STAGE_COMPUTE_BIT),
       nullptr},
      {17, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       samples != VK_SAMPLE_COUNT_1_BIT
           ? aoStages
           : VkShaderStageFlags(VK_SHADER_STAGE_COMPUTE_BIT),
       nullptr},
      {18, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {19, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {20, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
       nullptr},
      {21, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      {22, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      {23, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      {24, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, aoStages, nullptr},
      {25, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {26, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr},
      {27, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, aoStages, nullptr},
      {28, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {29, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {30, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
      {31, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
  VkDescriptorSetLayoutCreateInfo dl{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  const bool receiverAtlas =
      diffuseIrradianceOptions &&
      diffuseIrradianceOptions->receiverCache.has_value();
  const bool receiverResolve =
      receiverAtlas &&
      diffuseIrradianceOptions->receiverCache->resolveStride > 1;
  const bool preparedDiffuseVisibility =
      diffuseIrradianceOptions &&
      diffuseIrradianceOptions->visibilityPreparation;
  dl.bindingCount = diffuseIrradianceOptions
                        ? (receiverAtlas ? (receiverResolve ? 32 : 26)
                           : preparedDiffuseVisibility ? 24
                                                       : 23)
                    : screenReflectionsRequested ? 21
                    : visibilityRequested
                        ? (surfaceResolveRequested &&
                                   samples == VK_SAMPLE_COUNT_1_BIT ? 20 : 18)
                                          : 16;
  if (pageLookupRequested()) {
    lightingBindings[26] = {35, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages,
                            nullptr};
    dl.bindingCount = 27;
  }
  if (areaVisibilityOptions) {
    lightingBindings[dl.bindingCount++] = {
        36, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, aoStages, nullptr};
    lightingBindings[dl.bindingCount++] = {
        37, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, aoStages, nullptr};
  }
  if (areaShadowMoments) {
    lightingBindings[dl.bindingCount++] = {
        38, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, aoStages, nullptr};
    lightingBindings[dl.bindingCount++] = {
        39, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, aoStages, nullptr};
  }
  if (diffuseIrradianceOptions && diffuseIrradianceOptions->lightBounces > 1) {
    lightingBindings[dl.bindingCount++] = {
        40, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
  }
  // Count the complete material pipeline layout, including layouts unused by
  // this particular pass. Its optional matrix input must not displace an
  // otherwise supported renderer on devices with tight descriptor limits.
  uint32_t storageBindings = 0;
  for (uint32_t i = 0; i < dl.bindingCount; ++i)
    if (lightingBindings[i].descriptorType == VK_DESCRIPTOR_TYPE_STORAGE_BUFFER)
      storageBindings += lightingBindings[i].descriptorCount;
  // Sets 1/2: generated material arguments/resources/records, environment field.
  storageBindings += 3u + (environmentProbeRequested ? 2u : 1u);
  storageBindings += rayScene ? 3u : softwareScene ? 5u : 0u;
  if (surfaceResolveRequested || regionalGeometry)
    storageBindings += (regionalGeometry ? 10u : 3u) + (surfaceMotion ? 2u : 0u);
  if (surfaceVisibilityStride)
    storageBindings += surfaceMaterialPrepared ? 4u : surfaceVisibilityQueued ? 3u : 1u;
  else if (skyVisibilityRequested)
    ++storageBindings; // Conservatively include its optional profiling buffer.
  if (surfaceHistoryRequested || surfaceResultReuseRequested)
    storageBindings += surfaceResultReuseRequested ? 5u : 4u;
  const char *panels = std::getenv("OVR_DENSE_RECTANGLES");
  const char *dense = std::getenv("OVR_DENSE_LIGHTS");
  denseLights = dense && std::strcmp(dense, "1") == 0;
  panelReference = !denseLights && (!panels || std::strcmp(panels, "1") != 0);
  // The audit reference needs the same capture pipeline on point-only views.
  if (panelReference && panelAuditPath)
    denseLights = true;
  const char *bricks = std::getenv("OVR_DENSE_BRICKS");
  panelBricks = !panelReference && bricks && std::strcmp(bricks, "1") == 0;
  const unsigned panelBindings = panelBricks ? 3 : 2;
  const bool densePanels =
      (!panelReference || panelAuditPath) && surfaceResolveRequested &&
      samples == VK_SAMPLE_COUNT_1_BIT && !surfaceHistoryRequested &&
      !surfaceResultReuseRequested && !surfaceVisibilityStride &&
      !surfaceMaterialPrepared && !directSamples() && !directLightSeparate &&
      !adaptiveShadingMode && !regionalGeometry &&
      props.limits.maxBoundDescriptorSets >= 7 &&
      storageBindings + panelBindings <=
          props.limits.maxDescriptorSetStorageBuffers &&
      storageBindings + panelBindings <=
          props.limits.maxPerStageDescriptorStorageBuffers;
  if (densePanels)
    storageBindings += panelBindings;
  // Environment sampling and the new input are vertex-visible; the regional
  // layout additionally exposes nine scene buffers. The environment UBO is
  // the one remaining vertex resource.
  const uint32_t vertexStorage = 2u + (regionalGeometry ? 9u : 0u);
  diffuseInstanceTransformRange = props.limits.maxStorageBufferRange;
  diffuseInstancePullingSupported =
      diffuseInstanceTransformRange >= detail::instanceTransformStride &&
      storageBindings < props.limits.maxDescriptorSetStorageBuffers &&
      vertexStorage <= props.limits.maxPerStageDescriptorStorageBuffers &&
      vertexStorage + 1u <= props.limits.maxPerStageResources;
  if (diffuseInstancePullingSupported)
    lightingBindings[dl.bindingCount++] = {
        OVR_DIFFUSE_INSTANCE_TRANSFORMS_BINDING, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
        1, VK_SHADER_STAGE_VERTEX_BIT, nullptr};
  diffuseGeometryPullingSupported = diffuseInstancePullingSupported &&
      diffuseInstanceTransformRange >= sizeof(Vertex) &&
      storageBindings + 2u <= props.limits.maxDescriptorSetStorageBuffers &&
      vertexStorage + 1u <= props.limits.maxPerStageDescriptorStorageBuffers &&
      vertexStorage + 2u <= props.limits.maxPerStageResources;
  if (diffuseGeometryPullingSupported)
    lightingBindings[dl.bindingCount++] = {
        OVR_DIFFUSE_GEOMETRY_BINDING, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
        1, VK_SHADER_STAGE_VERTEX_BIT, nullptr};
  dl.pBindings = lightingBindings;
  for (const auto stage :
       {VK_SHADER_STAGE_FRAGMENT_BIT, VK_SHADER_STAGE_COMPUTE_BIT}) {
    uint32_t storage = 1; // Common material arena in texture set one.
    for (uint32_t i = 0; i < dl.bindingCount; ++i)
      if ((lightingBindings[i].stageFlags & stage) &&
          lightingBindings[i].descriptorType ==
              VK_DESCRIPTOR_TYPE_STORAGE_BUFFER)
        storage += lightingBindings[i].descriptorCount;
    if (storage > props.limits.maxPerStageDescriptorStorageBuffers ||
        storage > props.limits.maxDescriptorSetStorageBuffers)
      throw std::runtime_error(
          "Material and lighting storage descriptors exceed device capacity");
  }
  // The optional work queue adds material inputs, an index image and records.
  // Count the actual lighting layout, including optional feature bindings,
  // rather than assuming every device has the A6000's descriptor limits.
  const auto supportsCompactStage = [&](VkShaderStageFlagBits stage) {
    uint32_t buffers = 2, images = 1, uniforms = 0, sampled = 3, samplers = 3;
    uint32_t resources = 6;
    for (uint32_t i = 0; i < dl.bindingCount; ++i) {
      const auto &binding = lightingBindings[i];
      if (!(binding.stageFlags & stage))
        continue;
      const uint32_t count = binding.descriptorCount;
      resources += count;
      switch (binding.descriptorType) {
      case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER:
        buffers += count;
        break;
      case VK_DESCRIPTOR_TYPE_STORAGE_IMAGE:
        images += count;
        break;
      case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER:
        uniforms += count;
        break;
      case VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER:
        sampled += count;
        samplers += count;
        break;
      default:
        return false;
      }
    }
    const auto &limits = props.limits;
    if (stage == VK_SHADER_STAGE_ALL)
      return buffers <= limits.maxDescriptorSetStorageBuffers &&
             images <= limits.maxDescriptorSetStorageImages &&
             uniforms <= limits.maxDescriptorSetUniformBuffers &&
             sampled <= limits.maxDescriptorSetSampledImages &&
             samplers <= limits.maxDescriptorSetSamplers;
    return buffers <= limits.maxPerStageDescriptorStorageBuffers &&
           images <= limits.maxPerStageDescriptorStorageImages &&
           uniforms <= limits.maxPerStageDescriptorUniformBuffers &&
           sampled <= limits.maxPerStageDescriptorSampledImages &&
           samplers <= limits.maxPerStageDescriptorSamplers &&
           resources <= limits.maxPerStageResources;
  };
  compactLightingSupported =
      supportsCompactStage(VK_SHADER_STAGE_FRAGMENT_BIT) &&
      supportsCompactStage(VK_SHADER_STAGE_COMPUTE_BIT) &&
      supportsCompactStage(VK_SHADER_STAGE_ALL);
  check(vkCreateDescriptorSetLayout(device, &dl, nullptr, &lightingLayout));
  VkDescriptorPoolSize poolSizes[]{
      {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
       frameCount * ((receiverResolve ? 4u : 3u) +
                     uint32_t(areaVisibilityOptions.has_value()) +
                     uint32_t(areaShadowMoments))},
      {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
       frameCount *
           ((receiverAtlas ? 10u : 9u) + 2u * uint32_t(receiverResolve) +
            uint32_t(areaShadowMoments))},
      {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
       frameCount * ((surfaceResolveRequested && samples == VK_SAMPLE_COUNT_1_BIT
                         ? 4u : 2u) +
                     uint32_t(receiverAtlas) + 2u * uint32_t(receiverResolve))},
      {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
       frameCount *
           ((diffuseIrradianceOptions ? (diffuseIrradianceOptions->receiverCache
                                             ? (receiverResolve ? 9u : 8u)
                                             : 7u)
             : screenReflectionsRequested ? 5u
                                          : 4u) +
            uint32_t(pageLookupRequested()) +
            uint32_t(preparedDiffuseVisibility) +
            uint32_t(diffuseIrradianceOptions && diffuseIrradianceOptions->lightBounces > 1) +
            uint32_t(areaVisibilityOptions.has_value()) +
            uint32_t(diffuseInstancePullingSupported) +
            uint32_t(diffuseGeometryPullingSupported))}};
  VkDescriptorPoolCreateInfo dpi{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  dpi.maxSets = frameCount;
  dpi.poolSizeCount = 4;
  dpi.pPoolSizes = poolSizes;
  check(vkCreateDescriptorPool(device, &dpi, nullptr, &descriptorPool));
  if (areaShadowRaySamples && !areaShadowSoftware && areaShadowTemporal &&
      samples == VK_SAMPLE_COUNT_1_BIT)
    areaTemporal = std::make_unique<detail::AreaShadowTemporal>(
        physical, device, frameCount, detail::AreaShadowTemporalOptions{
            .raySamples = areaShadowRaySamples,
            // visibility.comp areaSpecularSamples: lobe rays, a quarter of the diffuse ones in [1, 4].
            .specularRaySamples = !specularAreaShadows() ? 0u
                                  : areaSpecularLobe()   ? std::clamp(areaShadowRaySamples / 4u, 1u, 4u)
                                                         : 1u});
  const auto &tables = detail::lightingTables();
  buffer(lightingData, sizeof(tables),
         VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
         true);
  std::memcpy(lightingData.mapped, &tables, sizeof(tables));
  static_assert(sizeof(FrameLighting) == 656);
  for (auto &slot : slots) {
    buffer(slot.lighting, sizeof(FrameLighting),
           VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
    VkDescriptorSetAllocateInfo dai{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    dai.descriptorPool = descriptorPool;
    dai.descriptorSetCount = 1;
    dai.pSetLayouts = &lightingLayout;
    check(vkAllocateDescriptorSets(device, &dai, &slot.lightingSet));
    VkDescriptorBufferInfo dbi{slot.lighting.handle, 0, sizeof(FrameLighting)};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = slot.lightingSet;
    write.dstBinding = 0;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    write.pBufferInfo = &dbi;
    vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    buffer(slot.shadowParameters, sizeof(slot.shadowMatrices),
           VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
    VkDescriptorBufferInfo shadowInfo{slot.shadowParameters.handle, 0,
                                      sizeof(slot.shadowMatrices)};
    write.dstBinding = 13;
    write.pBufferInfo = &shadowInfo;
    vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    buffer(slot.clusterParams, sizeof(detail::ClusterParams),
           VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
    prepareLightBuffers(slot, 1, false);
    VkDescriptorBufferInfo tableInfo{lightingData.handle, 0,
                                     sizeof(detail::LightingTables)};
    write.dstBinding = 12;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.pBufferInfo = &tableInfo;
    vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
  }
  // One packed material arena and the shared image table. Legacy compiled
  // programs retain their three-view layout independently.
  const VkShaderStageFlags materialStages =
      VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
  const VkDescriptorSetLayoutBinding textureBindings[]{
      {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, materialStages, nullptr},
      {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, textureLimit + OVR_MATERIAL_NATIVE_SAMPLERS,
       materialStages, nullptr}};
  const VkDescriptorBindingFlags textureFlags[]{
      0, VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT |
             VK_DESCRIPTOR_BINDING_VARIABLE_DESCRIPTOR_COUNT_BIT};
  VkDescriptorSetLayoutBindingFlagsCreateInfo flags{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO};
  flags.bindingCount = 2;
  flags.pBindingFlags = textureFlags;
  dl.bindingCount = 2;
  dl.pNext = &flags;
  dl.pBindings = textureBindings;
  check(vkCreateDescriptorSetLayout(device, &dl, nullptr, &textureLayout));
  buffer(fallbackMaterials, 8 * sizeof(uint32_t),
         VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
  std::memset(fallbackMaterials.mapped, 0, 8 * sizeof(uint32_t));
  VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
  sci.magFilter = sci.minFilter = VK_FILTER_LINEAR;
  sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
  sci.addressModeU = sci.addressModeV = sci.addressModeW =
      VK_SAMPLER_ADDRESS_MODE_REPEAT;
  sci.maxLod = VK_LOD_CLAMP_NONE;
  unsigned requestedAnisotropy = 16;
  if (const char *setting = std::getenv("OVR_ANISOTROPY")) {
    char *end = nullptr;
    const unsigned long value = std::strtoul(setting, &end, 10);
    if (end != setting && !*end && value >= 1 && value <= 16)
      requestedAnisotropy = unsigned(value);
  }
  sci.anisotropyEnable = enabled.samplerAnisotropy && requestedAnisotropy > 1;
  sci.maxAnisotropy = sci.anisotropyEnable
                          ? std::min(float(requestedAnisotropy),
                                     props.limits.maxSamplerAnisotropy)
                          : 1.0f;
  check(vkCreateSampler(device, &sci, nullptr, &sampler));
  constexpr std::array addressModes{VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
      VK_SAMPLER_ADDRESS_MODE_REPEAT, VK_SAMPLER_ADDRESS_MODE_MIRRORED_REPEAT,
      VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER};
  sci.borderColor = VK_BORDER_COLOR_FLOAT_TRANSPARENT_BLACK;
  for (uint32_t v=0; v<4; ++v) for (uint32_t u=0; u<4; ++u) {
    sci.addressModeU=addressModes[u]; sci.addressModeV=addressModes[v];
    check(vkCreateSampler(device, &sci, nullptr, &materialSamplers[u+4*v]));
  }
  // Shadow PCF uses explicitly positioned comparison taps, not anisotropy.
  sci.anisotropyEnable = VK_FALSE;
  sci.maxAnisotropy = 1.0f;
  sci.addressModeU = sci.addressModeV = sci.addressModeW =
      VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
  sci.maxLod = 0;
  sci.compareEnable = VK_TRUE;
  sci.compareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
  check(vkCreateSampler(device, &sci, nullptr, &shadowSampler));
  sci.compareEnable = VK_FALSE;
  check(vkCreateSampler(device, &sci, nullptr, &aoSampler));
  sci.magFilter = sci.minFilter = VK_FILTER_NEAREST;
  check(vkCreateSampler(device, &sci, nullptr, &depthSampler));
  for (auto &slot : slots) {
    aoTargets(slot.aoDepth, slot.aoNormal, slot.aoRaw, slot.aoBlur, false);
    updateAoDescriptors(slot);
  }
  initMark("descriptors-and-ao");
  VkPushConstantRange pc[]{{graphicsPushStages, 0, 80},
                           {VK_SHADER_STAGE_COMPUTE_BIT, 80, 48}};
  VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  initEnvironmentField();
  initMark("environment-field");
  if (surfaceResolveRequested || regionalGeometry)
    surfaceBuffer = std::make_unique<detail::VisibilityBuffer>(physical, device,
        surfaceMotion, regionalGeometry,
        surfaceResolveRequested ? samples : VK_SAMPLE_COUNT_1_BIT,
        pipelineCache->handle()
#ifdef OVR_VULKAN_MESH
        ,meshMaxGroups ? VK_SHADER_STAGE_MESH_BIT_EXT : 0
#endif
        );
  if (surfaceVisibilityStride)
    surfaceVisibility = std::make_unique<detail::SurfaceVisibility>(
        physical, device, surfaceVisibilityStride, profileSurfaceVisibility,
        surfaceVisibilityQueued, surfaceMaterialPrepared);
  if (const char *value = std::getenv("OVR_PROFILE_SURFACE_GROUPS")) {
    auto serials = detail::SurfaceGroupProfile::parseSerials(value);
    if (!serials.empty()) {
      if (!surfaceResolveRequested)
        throw std::invalid_argument("OVR_PROFILE_SURFACE_GROUPS requires visibility-buffer rendering");
      surfaceGroupProfile = std::make_unique<detail::SurfaceGroupProfile>(
          physical, device, pipelineCache->handle(), samples, depthSampler,
          [this](VkDeviceSize bytes, VkBufferUsageFlags usage, bool mapped) {
            auto owned = std::shared_ptr<Buffer>(new Buffer, [this](Buffer *b) {
              destroy(*b);
              delete b;
            });
            buffer(*owned, bytes, usage, mapped, mapped);
            return detail::GeometryAllocation{owned, {owned->handle, 0, bytes}, owned->mapped};
          }, std::move(serials));
    }
  }
  if (skyVisibilityRequested) {
    skyVisibility = std::make_unique<detail::SkyVisibility>(
        physical, device, pipelineCache->handle());
  }
  if (surfaceHistoryRequested || surfaceResultReuseRequested) {
    if (surfaceHistoryRequested && !rayVisibilityRequested)
      throw std::invalid_argument(
          "Surface history currently requires OVR_ENVIRONMENT_RAY_QUERY=1");
    surfaceHistory = std::make_unique<detail::SurfaceHistory>(
        physical, device, surfaceResultReuseRequested);
  }
  if (directLightSeparate)
    directLighting = std::make_unique<detail::DirectLighting>(physical, device);
  if(densePanels)initPanels();
  initMark("surface-resources");
  VkDescriptorSetLayout layouts[]{
      lightingLayout, textureLayout, environmentField.layout,
      // A GI traversal ray scene binds at set 5 of the GI drain only; set 3
      // stays the software scene the GI shaders read (a mismatch here
      // crashed the driver's compiler instead of failing validation).
      rayScene && !rayScene->giTraversal() && !areaRaysBesideGi() ? rayScene->layout()
      : softwareScene                                             ? softwareScene->layout()
      : surfaceBuffer                                             ? surfaceBuffer->emptyLayout()
                                                                  : VK_NULL_HANDLE,
      surfaceBuffer ? surfaceBuffer->layout() : VK_NULL_HANDLE,
      surfaceVisibility ? surfaceVisibility->layout()
      : skyVisibility   ? skyVisibility->layout()
      : (directLighting || panelLayout) ? surfaceBuffer->emptyLayout()
                        : VK_NULL_HANDLE,
      surfaceHistory   ? surfaceHistory->layout()
      : panelLayout ? panelLayout
      : directLighting ? directLighting->layout()
                       : VK_NULL_HANDLE};
  lci.setLayoutCount = (surfaceHistory || directLighting || panelLayout)     ? 7
                       : (surfaceVisibility || skyVisibility) ? 6
                       : surfaceBuffer                        ? 5
                       : (rayScene || softwareScene)          ? 4
                                                              : 3;
  lci.pSetLayouts = layouts;
  lci.pushConstantRangeCount = 2;
  lci.pPushConstantRanges = pc;
  check(vkCreatePipelineLayout(device, &lci, nullptr, &layout));
  pipelineSetLayouts.assign(layouts, layouts + lci.setLayoutCount);
  if (areaRaysBesideGi()) {
    // Sets 0-2 and the push ranges match the shared layout, so sets bound
    // through either stay valid across the visibility dispatch.
    const VkDescriptorSetLayout rayLayouts[]{layouts[0], layouts[1], layouts[2],
                                             rayScene->layout()};
    VkPipelineLayoutCreateInfo rayInfo = lci;
    rayInfo.setLayoutCount = 4;
    rayInfo.pSetLayouts = rayLayouts;
    check(vkCreatePipelineLayout(device, &rayInfo, nullptr, &areaRayLayout));
  }
  domeBackground = std::make_unique<detail::DomeBackground>(
      device, pipelineSetLayouts[0], pipelineSetLayouts[1]);
  initMark("auxiliary-layouts");
  if (areaVisibilityOptions) {
    areaVisibility = std::make_unique<detail::AreaVisibilityCache>(
        physical, device, layout, *areaVisibilityOptions, frameCount, layouts);
    for (uint32_t slot = 0; slot < frameCount; ++slot)
      areaVisibility->bind(slot, slots[slot].lightingSet);
  }
  if (diffuseIrradianceOptions) {
    diffuseIrradiance = std::make_unique<detail::DiffuseIrradianceField>(
        physical, device, layout, pipelineCache->handle(),
        *diffuseIrradianceOptions, frameCount);
    initMark("diffuse-field-resources");
    pipelineCache->markDirty();
    for (auto &slot : slots)
      diffuseIrradiance->bind(slot.lightingSet);
    if (diffuseIrradianceOptions->visibilityPreparation) {
      diffuseVisibility = std::make_unique<detail::DiffuseVisibilityPass>(
          physical, device, pipelineCache->handle(), std::span(layouts, 5),
          frameCount, diffuseIrradiance->profiling(),
          diffuseIrradianceOptions->hierarchicalCandidates,
          diffuseIrradianceOptions->visibilityHistory,
          timestampsPerFrame == profileTimestampCount, timestampPeriod,
          timestampBits,
          rayScene && rayScene->giTraversal() ? rayScene->layout() : VK_NULL_HANDLE);
      for (uint32_t slot = 0; slot < frameCount; ++slot)
        diffuseVisibility->bind(slot, slots[slot].lightingSet);
    }
    if (diffuseIrradianceOptions->receiverCache) {
      diffuseReceivers = std::make_unique<detail::DiffuseReceiverCache>(
          physical, device, layout, *diffuseIrradianceOptions->receiverCache,
          frameCount);
      for (auto &slot : slots)
        diffuseReceivers->bind(slot.lightingSet);
      if (receiverResolve)
        diffuseReceiverResolve =
            std::make_unique<detail::DiffuseReceiverResolve>(
                physical, device, layout,
                diffuseIrradianceOptions->receiverCache->resolveStride,
                frameCount);
    }
  }
  initMark("diffuse-irradiance");
  if (linearSceneColorRequested)
    hdrSceneColor = std::make_unique<detail::HdrSceneColor>(
        physical, device, samples, bool(adaptiveShadingMode));
  if (finalHdrDisplayRequested) {
    if (!surfaceBuffer)
      throw std::invalid_argument("Final HDR display requires surface resolve");
    hdrDisplay = std::make_unique<detail::HdrDisplay>(
        device, lightingLayout, screenReflectionsRequested ? detail::HdrDisplay::Input::Reflections : detail::HdrDisplay::Input::Surface,
        stochasticReflectionSamples != 0);
    if (screenReflectionsRequested)
      screenReflections = std::make_unique<detail::ScreenReflectionPass>(
          physical, device, stochasticReflectionSamples);
  }
  initMark("hdr-and-reflections");
  if (adaptiveShadingMode)
    adaptiveShading = std::make_unique<detail::AdaptiveShading>(
        physical, device, std::span(layouts, 5),
        environmentProbeRadianceRequested ? 2
        : environmentProbeRequested       ? 1
                                          : 0,
        profileAdaptiveShading, areaShadowPcf, areaMultiview,
        pipelineStatistics, profileAreaLobes, bool(hdrSceneColor));
  if (cameraOccluderIndices) {
    if(!gpuCameraCull)
      throw std::invalid_argument("Camera occlusion requires GPU camera culling");
    try {
      cameraOcclusion=std::make_unique<detail::CameraOcclusion>(physical,device,samples);
    } catch (const detail::CameraOcclusion::Unavailable&) {
      if (!automaticCameraOcclusion) throw;
      cameraOccluderIndices = 0;
    } catch (const std::bad_alloc&) {
      if (!automaticCameraOcclusion) throw;
      cameraOccluderIndices = 0;
    }
  }
  if (gpuCameraCull) {
    const auto createCameraWork = [&] {
      return std::make_unique<detail::CameraWork>(
          physical, device, textureLayout, profileCull, gpuMeshletCull,
          detail::CameraWork::Mode::Indexed,
          cameraOcclusion ? cameraOcclusion->layout() : VK_NULL_HANDLE,
          cameraOccluderIndices, geometryLod && (!regionalGeometry || regionalWholeRangeLod), largeScene);
    };
    const auto retryWithoutOcclusion = [&] {
      // The failed constructor already released all dependent pipelines and
      // layouts. Nothing has published its graphics layout or submitted work.
      cameraOcclusion.reset();
      cameraOccluderIndices = 0;
      cameraWork = createCameraWork();
    };
    try {
      cameraWork = createCameraWork();
    } catch (const detail::CameraWork::Unavailable&) {
      if (!automaticCameraOcclusion || !cameraOcclusion) throw;
      retryWithoutOcclusion();
    } catch (const std::bad_alloc&) {
      if (!automaticCameraOcclusion || !cameraOcclusion) throw;
      retryWithoutOcclusion();
    }
  }
  if (regionalGeometry) {
    // Deliberately independent of ordinary profiling: walking every selected
    // triangle is an expensive diagnostic, never part of normal submission.
    const auto diagnosticEnabled = [](const char* name) {
      const char* value = std::getenv(name);
      if (!value || std::strcmp(value, "0") == 0) return false;
      if (std::strcmp(value, "1") == 0) return true;
      throw std::invalid_argument(std::string(name) + " must be 0 or 1");
    };
    const auto diagnosticFirstSerial = [](const char* name) {
      uint64_t serial = 0;
      if (const char* value = std::getenv(name)) {
        const char* end = value + std::strlen(value);
        const auto parsed = std::from_chars(value, end, serial);
        if (parsed.ec != std::errc{} || parsed.ptr != end)
          throw std::invalid_argument(std::string(name) + " must be an unsigned integer");
      }
      return serial;
    };
    const bool profileTriangles = diagnosticEnabled("OVR_PROFILE_REGIONAL_TRIANGLES");
    const bool profileTinyRaster = diagnosticEnabled("OVR_PROFILE_REGIONAL_TINY_RASTER");
    const uint64_t firstTriangleSerial = profileTriangles
        ? diagnosticFirstSerial("OVR_PROFILE_REGIONAL_TRIANGLES_FIRST_SERIAL") : 0;
    const uint64_t firstTinyRasterSerial = profileTinyRaster
        ? diagnosticFirstSerial("OVR_PROFILE_REGIONAL_TINY_RASTER_FIRST_SERIAL") : 0;
    if (profileTriangles) {
      if (samples != VK_SAMPLE_COUNT_1_BIT)
        std::fprintf(stderr, "OVRREGIONALTRIANGLES unavailable=sample-count requires=1\n");
    }
    if (profileTinyRaster && samples != VK_SAMPLE_COUNT_1_BIT)
      std::fprintf(stderr, "OVRREGIONALTINY unavailable=sample-count requires=1\n");
    regionalScene = std::make_unique<detail::RegionalScene>(physical, device,
        [this](VkDeviceSize bytes, VkBufferUsageFlags usage, bool mapped) {
          auto owned = std::shared_ptr<Buffer>(new Buffer, [this](Buffer *b) {
            destroy(*b);
            delete b;
          });
          // In this allocator, mapped transfer destinations are diagnostic
          // readbacks. Request/specification uploads are STORAGE-only and
          // residency staging is TRANSFER_SRC; keep their write-friendly policy.
          const bool readback = mapped &&
              (usage & VK_BUFFER_USAGE_TRANSFER_DST_BIT) &&
              !(usage & VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
          try {
            buffer(*owned, bytes, usage, mapped, readback);
          } catch (const VulkanError &error) {
            if (error.result == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
                error.result == VK_ERROR_OUT_OF_HOST_MEMORY)
              return detail::RegionalResidency::Allocation{};
            throw;
          }
          if (readback && (profileCull || profileRegional))
            std::fprintf(stderr,
                "OVRREGIONALMEM role=readback bytes=%llu memory-type=%u "
                "memory-flags=0x%x\n",
                static_cast<unsigned long long>(bytes), owned->memoryTypeIndex,
                unsigned(owned->memoryFlags));
          return detail::RegionalResidency::Allocation{
              owned, {owned->handle, 0, bytes}, owned->mapped};
        }, profileCull || profileRegional || profileTriangles,
        regionalPreparationOptions.value_or(geometry::RegionalLodOptions{}),
        profileTriangles && samples == VK_SAMPLE_COUNT_1_BIT, firstTriangleSerial,
        profileTinyRaster && samples == VK_SAMPLE_COUNT_1_BIT, firstTinyRasterSerial,
        regionalProvokingIndices);
  }
  if (gpuCaptureRequested && gpuCaptureExplicit)
    captureWork = std::make_unique<detail::CaptureWork>(
        physical, device, textureLayout, splitVertices);
  if (gpuShadowRequested && !automaticShadowWork) {
    if (pipelineCache)
      pipelineCache->markDirty();
    shadowWork = std::make_unique<detail::CaptureWork>(
        physical, device, textureLayout, splitVertices,
        detail::CaptureWork::Mode::ShadowAtlas, gpuShadowDependenciesRequested,
        pipelineCache ? pipelineCache->handle() : VK_NULL_HANDLE);
  }
  initMark("camera-and-capture");
  initMark("auxiliary-resources");
  // Scene and shading mode are not known yet. Create color, AO, cluster and
  // shadow programs on first use instead of compiling unused Lit programs
  // during every renderer initialization.
  initMark("initial-pipelines");
  if (surfaceResolveRequested && visibilityRequested &&
      samples == VK_SAMPLE_COUNT_1_BIT) {
    // The ordinary layout reserves graphics push constants below byte 80.
    // Receiver reconstruction needs the same camera matrix in compute;
    // give it its own layout rather than broadening every graphics range.
    const VkPushConstantRange receiverPush{VK_SHADER_STAGE_COMPUTE_BIT, 0, 80};
    auto receiverLayoutInfo = lci;
    receiverLayoutInfo.setLayoutCount = 5;
    receiverLayoutInfo.pushConstantRangeCount = 1;
    receiverLayoutInfo.pPushConstantRanges = &receiverPush;
    check(vkCreatePipelineLayout(device, &receiverLayoutInfo, nullptr,
                                 &surfaceReceiverLayout));
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    info.codeSize = sizeof(surface_receiver_comp_spv);
    info.pCode = surface_receiver_comp_spv;
    VkShaderModule module{};
    check(vkCreateShaderModule(device, &info, nullptr, &module));
    VkComputePipelineCreateInfo create{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = surfaceReceiverLayout;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    create.stage.module = module;
    create.stage.pName = "main";
    if (pipelineStatistics)
      create.flags |= VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
    const auto status = vkCreateComputePipelines(
        device, VK_NULL_HANDLE, 1, &create, nullptr, &surfaceReceiverPipeline);
    vkDestroyShaderModule(device, module, nullptr);
    check(status);
    if (pipelineStatistics)
      detail::printPipelineStatistics(device, surfaceReceiverPipeline,
                                      "surface-receiver", false, false, false);
  } else if (surfaceResolveRequested && visibilityRequested) {
    createMultisampleSurfaceReceiverPipeline();
  }
  if (surfaceMotion) {
    motionPreparation = std::make_unique<detail::GpuMotionPreparation>(
        physical, device, pipelineCache->handle(),
        [this](VkDeviceSize bytes, VkBufferUsageFlags usage, bool mapped) {
          auto owned = std::shared_ptr<Buffer>(new Buffer, [this](Buffer *b) {
            destroy(*b);
            delete b;
          });
          buffer(*owned, bytes, usage, mapped);
          return detail::GeometryAllocation{
              owned, {owned->handle, 0, bytes}, owned->mapped};
        });
    for (bool regional : {false, true}) {
      if (regional && !regionalGeometry)
        continue;
      VkShaderModuleCreateInfo info{
          VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      info.codeSize = regional ? sizeof(surface_motion_regional_comp_spv)
                               : sizeof(surface_motion_comp_spv);
      info.pCode =
          regional ? surface_motion_regional_comp_spv : surface_motion_comp_spv;
      VkShaderModule module{};
      check(vkCreateShaderModule(device, &info, nullptr, &module));
      VkComputePipelineCreateInfo create{
          VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      create.layout = layout;
      create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      create.stage.module = module;
      create.stage.pName = "main";
      if (pipelineStatistics)
        create.flags |= VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
      auto &pipeline =
          regional ? surfaceMotionRegionalPipeline : surfaceMotionPipeline;
      auto status = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &create,
                                             nullptr, &pipeline);
      vkDestroyShaderModule(device, module, nullptr);
      check(status);
      if (pipelineStatistics)
        detail::printPipelineStatistics(device, pipeline,
                                        regional ? "surface-motion-regional"
                                                 : "surface-motion",
                                        false, false, false);
    }
  }
  initMark("optional-pipelines");
}

} // namespace ovr
