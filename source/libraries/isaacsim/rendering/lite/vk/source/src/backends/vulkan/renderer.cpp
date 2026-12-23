// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <cstdlib>
#include "runtime/renderer_state.h"

namespace ovr {

namespace {
std::optional<detail::DiffuseIrradianceOptions>
diffuseOptions(const RendererOptions &options,
               std::optional<detail::DiffuseIrradianceOptions> privateOptions) {
  detail::validateIndirectLighting(options.indirectLighting);
  if (options.giVisibilityReuse.enabled &&
      options.indirectLighting.mode != IndirectLightingMode::SceneProbes)
    throw std::invalid_argument(
        "GI visibility reuse requires public SceneProbes resources");
  if (!usesSceneProbes(options.indirectLighting.mode))
    return privateOptions;
  if (privateOptions)
    throw std::invalid_argument(
        "Public scene GI and private GI options cannot both be set");
  if (options.samples != 1)
    throw std::invalid_argument("Scene probe GI requires 1x samples");
  auto gi = detail::sceneProbeOptions(options.indirectLighting, options.preset);
  gi.visibilityHistory = options.giVisibilityReuse.enabled;
  return gi;
}
std::optional<detail::AreaVisibilityOptions>
areaOptions(const RendererOptions &options,
            std::optional<detail::AreaVisibilityOptions> privateOptions) {
  detail::validateAreaShadows(options.areaShadows);
  if (options.areaShadows.mode == AreaShadowMode::Raster)
    return privateOptions;
  if (privateOptions)
    throw std::invalid_argument(
        "Public and private area shadow options cannot both be set");
  const auto &source = options.areaShadows;
  detail::AreaVisibilityOptions result;
  result.entries = source.entries;
  result.samplesPerPatch = source.samplesPerPatch;
  result.samplesPerUpdate = source.samplesPerUpdate;
  result.freshConnectionsPerFrame = source.freshConnectionsPerFrame;
  result.patchSize = source.patchSize;
  result.maxVisibilityUncertainty = source.maxVisibilityUncertainty;
  if (const char *demand = std::getenv("OVR_AREA_SHADOW_CURRENT_DEMAND")) {
    if (std::strcmp(demand, "0") != 0 && std::strcmp(demand, "1") != 0)
      throw std::invalid_argument(
          "OVR_AREA_SHADOW_CURRENT_DEMAND must be 0 or 1");
    result.currentDemand = std::strcmp(demand, "0") != 0;
  }
  const char *profile = std::getenv("OVR_PROFILE_AREA_VISIBILITY");
  if (const char *packet = std::getenv("OVR_AREA_SHADOW_PACKET")) {
    if (std::strcmp(packet, "0") != 0 && std::strcmp(packet, "1") != 0)
      throw std::invalid_argument("OVR_AREA_SHADOW_PACKET must be 0 or 1");
    result.packetTraversal = std::strcmp(packet, "0") != 0;
  }
  result.profile = profile && std::strcmp(profile, "0") != 0;
  return result;
}
} // namespace
VulkanBackend::VulkanBackend(
    const RendererOptions &options, bool linearSceneColor, bool finalHdrDisplay,
    bool screenReflections,
    std::optional<detail::DiffuseIrradianceOptions> diffuseIrradiance,
    uint32_t reflectionSamples,
    std::optional<detail::AreaVisibilityOptions> areaVisibility,
    std::optional<geometry::RegionalLodOptions> regionalPreparation)
    : impl(std::make_shared<Impl>(
          options,
          linearSceneColor || areaVisibility.has_value() ||
              options.areaShadows.mode != AreaShadowMode::Raster ||
              options.screenSpaceReflections ||
              usesSceneProbes(options.indirectLighting.mode),
          finalHdrDisplay || areaVisibility.has_value() ||
              options.areaShadows.mode != AreaShadowMode::Raster ||
              options.screenSpaceReflections ||
              usesSceneProbes(options.indirectLighting.mode),
          screenReflections || options.screenSpaceReflections,
          diffuseOptions(options, diffuseIrradiance), reflectionSamples,
          areaOptions(options, areaVisibility), regionalPreparation)) {
  detail::renderExtent(options.width, options.renderScalePercent);
  impl->scalePercent = options.renderScalePercent;
  impl->init(options.width, options.height, options.validation,
             options.samples);
  if (impl->environmentPlaneMomentsRequested)
    std::fprintf(stderr,
                 "OVRENVMOMENTMODE enabled=1 encoding=receiver-plane-fp32 "
                 "source-response=prepared\n");
  if (impl->timestampsPerFrame == Impl::profileTimestampCount)
    std::fprintf(stderr,
                 "OVRRASTERCONFIG preset=%s samples=%u surface=%u camera=%u occluder-indices=%u "
                 "area-filter=%s probes=%u probe-radiance=%u\n",
                 impl->preset == RasterPreset::Fast ? "fast" : "quality",
                 options.samples, unsigned(impl->surfaceResolveRequested),
                 unsigned(impl->gpuCameraCull),
                 impl->cameraOccluderIndices,
                 impl->areaShadowMoments ? "evsm"
                 : impl->areaShadowPcf   ? "pcf"
                                         : "pcss",
                 unsigned(impl->environmentProbeRequested),
                 unsigned(impl->environmentProbeRadianceRequested));
  if (options.renderScalePercent != 100)
    impl->spatialResolve = std::make_unique<detail::SpatialResolve>(
        impl->physical, impl->device, frameCount);
  uploadTextures({});
}
VulkanBackend::~VulkanBackend() = default;
std::shared_ptr<ImmutableByteAllocator> VulkanBackend::hostByteAllocator() {
  return impl->hostBytePool;
}
const std::string &VulkanBackend::deviceName() const { return impl->name; }
VulkanDeviceInfo VulkanBackend::diagnosticDeviceInfo() const {
  VkPhysicalDeviceIDProperties id{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES};
  VkPhysicalDeviceDriverProperties driver{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DRIVER_PROPERTIES};
  VkPhysicalDeviceProperties2 properties{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext = &driver;
  driver.pNext = &id;
  vkGetPhysicalDeviceProperties2(impl->physical, &properties);
  const auto &p = properties.properties;
  VulkanDeviceInfo result;
  result.vendorId = p.vendorID;
  result.deviceId = p.deviceID;
  result.deviceType = p.deviceType;
  result.apiVersion = p.apiVersion;
  result.driverVersion = p.driverVersion;
  result.deviceName = p.deviceName;
  result.driverName = driver.driverName;
  result.driverInfo = driver.driverInfo;
  constexpr char hex[] = "0123456789abcdef";
  for (uint8_t byte : id.deviceUUID) {
    result.deviceUuid += hex[byte >> 4];
    result.deviceUuid += hex[byte & 15];
  }
  result.queueFamily = impl->family;
  uint32_t familyCount = 0;
  vkGetPhysicalDeviceQueueFamilyProperties(impl->physical, &familyCount,
                                           nullptr);
  std::vector<VkQueueFamilyProperties> families(familyCount);
  vkGetPhysicalDeviceQueueFamilyProperties(impl->physical, &familyCount,
                                           families.data());
  if (impl->family >= familyCount)
    throw std::runtime_error("Selected Vulkan queue family disappeared");
  result.timestampValidBits = families[impl->family].timestampValidBits;
  result.timestampQueriesEnabled = impl->queries != VK_NULL_HANDLE;
  result.sampledTextureCapacity = impl->textureLimit;
  check(vkEnumeratePhysicalDevices(impl->instance,
                                   &result.enumeratedDeviceCount, nullptr));
  return result;
}
void VulkanBackend::resize(uint32_t width, uint32_t height) {
  auto &p = *impl;
  if (p.failed) throw std::runtime_error("Renderer submission failed");
  if (width == p.outputWidth && height == p.outputHeight) return;
  auto targets = p.makeView(width, height);
  p.waitViewSlots();
  // Slots bind the new targets after their fences; the old record's targets
  // still held by slots are released then (bindViewTargets).
  targets->outputWidth = width;
  targets->outputHeight = height;
  targets->generation = ++p.viewGenerations;
  targets->lastUse = ++p.viewUseSerial;
  const auto generation = targets->generation;
  p.savedViews[p.activeView] = std::move(targets);
  p.activeViewGeneration = generation;
  p.outputWidth = width;
  p.outputHeight = height;
  p.width = detail::renderExtent(width, p.scalePercent);
  p.height = detail::renderExtent(height, p.scalePercent);
  p.motionState.clear();
  p.invalidateViewBindings();
}

BackendCapabilities VulkanBackend::capabilities() const noexcept {
  return {true,
          true,
          frameCount,
          true,
          true,
          bool(impl->diffuseIrradiance),
          bool(impl->screenReflections),
          bool(impl->areaVisibility),
          true,
          true,
          true,
          true,
          true,
          impl->dmaBufMemory,
          true};
}
std::unique_ptr<RenderBackend>
createVulkanBackend(const RendererOptions &options) {
  return std::make_unique<VulkanBackend>(options);
}

} // namespace ovr
