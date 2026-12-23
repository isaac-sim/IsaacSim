// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
// Private renderer state. Implementations live in the adjacent
// responsibility-specific TUs.
#include "material_pipelines.h"
#include "resources.h"
#include "camera_visibility_state.h"
#include "device_lifetime.h"
#include "host_byte_pool.h"
#include "lighting/light_buffer.h"
#include "lighting/light_far_field.h"
#include "core/extent_resource_cache.h"
#include <ovr/detail/material_record_layout.h>
#include <ovr/detail/instance_validation.h>
#include <ovr/detail/instance_table.h>
#include <ovr/detail/diffuse_vertex_layout.h>
#include <ovr/detail/draw_plan_state.h>
#include <ovr/detail/transform_class_state.h>
#include "scene/instance_factor_uploads.h"
#include "scene/packed_instance_uploads.h"
#include "temporal/motion.h"
#include "raster_indices.h"
#include <ovr/detail/record_upload_plan.h>
#include <map>
#ifdef OVR_VULKAN_MESH
#include "geometry/mesh/raster.h"
#include "geometry/mesh/scene.h"
#endif

namespace ovr::detail { class RegionalScene; class CoverageScene; class CoverageGeometryResidency; class GeometrySources; }

namespace ovr {
struct VulkanBackend::Impl : SceneMaterialPipelines {
  SceneMaterialPipelines commonMaterialPipelines{true};
  SceneMaterialPipelines minimalPipelines{false, true}, minimalCommonPipelines{true, true};
  struct FrameRecording;

  explicit Impl(
      const RendererOptions &options, bool linearSceneColor,
      bool finalHdrDisplay, bool screenReflections,
      std::optional<detail::DiffuseIrradianceOptions> diffuseIrradiance,
      uint32_t reflectionSamples,
      std::optional<detail::AreaVisibilityOptions> areaVisibility,
      std::optional<geometry::RegionalLodOptions> regionalPreparation);
  const RasterPreset preset;
  const bool fastPreset;
  const bool largeScene;
  // Last draws identity whose ranges passed validation (FrameRequest).
  struct ValidatedDraws {
    std::shared_ptr<const void> identity;
    size_t indexCount{}, instances{}, count{};
  } validatedDraws;
  const FilterableAreaShadowOptions filterableShadowOptions;
  // The experimental aggregate route composes linear diffuse radiance.
  const bool coverageRequested = [] {
    const char* value=std::getenv("OVR_REGIONAL_COVERAGE");
    if(!value || std::strcmp(value,"0")==0)return false;
    if(std::strcmp(value,"1")==0)return true;
    throw std::invalid_argument("OVR_REGIONAL_COVERAGE must be 0 or 1");
  }();
  const bool linearSceneColorRequested;
  const bool finalHdrDisplayRequested;
  const bool screenReflectionsRequested;
  const std::optional<detail::DiffuseIrradianceOptions>
      diffuseIrradianceOptions;
  const uint32_t stochasticReflectionSamples;
  const std::optional<detail::AreaVisibilityOptions> areaVisibilityOptions;
  const std::optional<geometry::RegionalLodOptions> regionalPreparationOptions;
  std::unique_ptr<detail::AreaVisibilityCache> areaVisibility;
  std::unique_ptr<detail::DiffuseIrradianceField> diffuseIrradiance;
  std::unique_ptr<detail::DiffuseVisibilityPass> diffuseVisibility;
  std::unique_ptr<detail::DiffuseReceiverCache> diffuseReceivers;
  std::unique_ptr<detail::DiffuseReceiverResolve> diffuseReceiverResolve;
  bool pageLookupRequested() const;
  uint64_t diffuseSceneRevision{};
  uint64_t diffuseRecordSerial{};
  uint32_t diffuseRecordSlot{};
  // Light state of the field's last update (which lights' probe radiance is stale).
  detail::DiffuseLightTracker diffuseLights;
  std::unique_ptr<detail::ScreenReflectionPass> screenReflections;
  std::unique_ptr<detail::HdrSceneColor> hdrSceneColor;
  std::unique_ptr<detail::HdrDisplay> hdrDisplay;
  // Camera-visible dome under paths without the Lit surface resolve.
  std::unique_ptr<detail::DomeBackground> domeBackground;
  // Source upload leases retain this minimal owner, never the renderer Impl.
  std::shared_ptr<vulkan::DeviceLifetime> deviceLifetime =
      std::make_shared<vulkan::DeviceLifetime>();
  std::shared_ptr<vulkan::HostBytePool> hostBytePool;
  VkInstance instance{};
  VkPhysicalDevice physical{};
  VkDevice device{};
  std::unique_ptr<detail::PipelineCache> pipelineCache;
  // Optional deferred vertex fetch. Immutable after device/layout creation.
  bool diffuseInstancePullingSupported{};
  bool diffuseGeometryPullingSupported{};
  std::optional<bool> regionalPipelineCapability;
  VkDeviceSize diffuseInstanceTransformRange{};
  VkQueue queue{}, colorReadbackQueue{};
  uint32_t family{}, width{}, height{}, outputWidth{}, outputHeight{},
      scalePercent{100}, indexCount{}, indexCapacity{}, timestampBits{};
  std::unique_ptr<detail::SpatialResolve> spatialResolve, spatialLineResolve;
  uint32_t maxCaptureIndirectDraws{};
  float timestampPeriod{};
  // 43..45: seed cull/compact; 46..48: main cull/compact. Earlier pass query
  // indices stay unchanged, including the frame endpoints at 42 and 22.
  // 49..50: mesh command preparation; 50..51: regional diagnostic readbacks.
  // 52/53 split deferred ordinary/regional material work inside 35..36.
  // 54..58: regional admission, traversal, fine occlusion and indexed commands.
  // 59..71: experimental coverage preparation and separate diagnostic work.
  // 74..76: after the dome background, visible-depth fitting and edge AA
  // (the tail 19..22 that OVRGPUPASSES reports as "capture"; OVRGPUTAIL).
  static constexpr uint32_t profileTimestampCount = 77;
  static bool gpuPassProfiling();
  const uint32_t timestampsPerFrame =
      gpuPassProfiling() ? profileTimestampCount : 2;
  const bool profileShadowWork = std::getenv("OVR_PROFILE_SHADOW_WORK");
  const bool profileShadowSamples = std::getenv("OVR_PROFILE_SHADOW_SAMPLES");
  const bool profileShadowReuse = std::getenv("OVR_PROFILE_SHADOW_REUSE");
  const bool reuseShadowTiles = [] {
    const char *value = std::getenv("OVR_SHADOW_TILE_REUSE");
    return value && std::strcmp(value, "0") != 0;
  }();
  const bool profileShadowTiles = std::getenv("OVR_PROFILE_SHADOW_TILES");
  const uint32_t shadowReceiverWords = reuseShadowTiles
                                           ? OVR_SHADOW_TILE_RECEIVER_WORDS
                                           : OVR_SHADOW_REUSE_RECEIVER_WORDS;
  std::unique_ptr<detail::ShadowReuseAudit> shadowReuseAudit;
  std::unique_ptr<detail::ShadowTileWork> shadowTileWork;
  uint64_t shadowReuseSerial{};
  uint32_t shadowReuseSlot{};
  enum class ColorDepthMode { Automatic, Disabled, Forced };
  const ColorDepthMode colorDepthMode = [] {
    const char *value = std::getenv("OVR_COLOR_DEPTH_PREPASS");
    if (!value)
      return ColorDepthMode::Automatic;
    if (std::strcmp(value, "0") == 0)
      return ColorDepthMode::Disabled;
    if (std::strcmp(value, "1") == 0)
      return ColorDepthMode::Forced;
    throw std::invalid_argument("OVR_COLOR_DEPTH_PREPASS must be 0 or 1");
  }();
  const bool rayVisibilityRequested = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_RAY_QUERY");
    return value && std::strcmp(value, "0") != 0;
  }();
  // OVR_GI_RAY_QUERY=1: trace queued GI connection rays through a hardware
  // ray scene in GI traversal mode (ray_scene.h), beside the software scene.
  const bool giRayQueryRequested = [] {
    const char *value = std::getenv("OVR_GI_RAY_QUERY");
    return value && std::strcmp(value, "0") != 0;
  }();
  const bool areaShadowSoftware = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SOFTWARE_SAMPLES");
    return value && std::strcmp(value, "0") != 0;
  }();
  const unsigned areaShadowRaySamples = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_RAY_SAMPLES");
    const char *software = std::getenv("OVR_AREA_SHADOW_SOFTWARE_SAMPLES");
    if (software && std::strcmp(software, "0") != 0) {
      if (value && std::strcmp(value, "0") != 0)
        throw std::invalid_argument(
            "Choose software or hardware area visibility");
      value = software;
    }
    if (!value)
      return 0u;
    for (unsigned count : {0u, 1u, 2u, 4u, 8u, 16u, 32u, 64u, 256u})
      if (std::to_string(count) == value)
        return count;
    throw std::invalid_argument(
        "Area visibility samples must be 0, 1, 2, 4, 8, 16, 32, 64 or 256");
  }();
  const bool areaSolidAngleProposal = [this] {
    const char *value = std::getenv("OVR_AREA_SHADOW_PROPOSAL");
    // Ray-traced rectangles sample the emitter by solid angle unless OVR_AREA_SHADOW_PROPOSAL=area:
    // with one or few rays the ratio estimator's weights cancel, and area sampling then measures
    // the visible fraction of the emitter's area rather than of its light (a 55 m panel's near part
    // dominates; at 1 ray, nine warehouse shots read 0.82-0.96 of an RTX path tracer with area
    // sampling and 0.90-0.99 with solid angle).
    if (!value) return areaShadowSoftware || areaShadowRaySamples > 0;
    if (std::strcmp(value, "area") == 0)
      return false;
    if (std::strcmp(value, "solid-angle") == 0)
      return true;
    throw std::invalid_argument(
        "OVR_AREA_SHADOW_PROPOSAL must be area or solid-angle");
  }();
  // Only the visibility pass traces area-shadow rays, so they can share a
  // frame with scene-probe GI through a separate pipeline layout. Other ray
  // users (primary ray visibility, direct-light rays) shade in passes that
  // read GI's set 3 and keep excluding it.
  bool areaRaysBesideGi() const {
    return diffuseIrradianceOptions && areaShadowRaySamples && !areaShadowSoftware &&
           !rayVisibilityRequested && !directLightRays;
  }
  const bool areaShadowBatched = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SOFTWARE_BATCHED");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument(
        "OVR_AREA_SHADOW_SOFTWARE_BATCHED must be 0 or 1");
  }();
  uint32_t visibilityColumns() const;
  uint32_t visibilityRows() const;
  const unsigned directLightRays = [] {
    const char *value = std::getenv("OVR_DIRECT_LIGHT_RAYS");
    if (!value)
      return 0u;
    for (unsigned count : {0u, 1u, 2u, 4u, 64u, 256u})
      if (std::to_string(count) == value)
        return count;
    throw std::invalid_argument(
        "OVR_DIRECT_LIGHT_RAYS must be 0, 1, 2, 4, 64 or 256");
  }();
  const unsigned directRasterSamples = [] {
    const char *value = std::getenv("OVR_DIRECT_LIGHT_RASTER_SAMPLES");
    if (!value)
      return 0u;
    for (unsigned count : {0u, 1u, 2u, 4u, 64u, 256u})
      if (std::to_string(count) == value)
        return count;
    throw std::invalid_argument(
        "OVR_DIRECT_LIGHT_RASTER_SAMPLES must be 0, 1, 2, 4, 64 or 256");
  }();
  unsigned directSamples() const;
  const bool directLightSeparate = [] {
    const char *value = std::getenv("OVR_DIRECT_LIGHT_SEPARATE");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_DIRECT_LIGHT_SEPARATE must be 0 or 1");
  }();
  std::unique_ptr<detail::DirectLighting> directLighting;
  enum class DiffusePath { Automatic, Forward, Deferred };
  const DiffusePath diffusePath = [] {
    const char *value = std::getenv("OVR_DIFFUSE_PATH");
    if (!value || std::strcmp(value, "auto") == 0)
      return DiffusePath::Automatic;
    if (std::strcmp(value, "forward") == 0)
      return DiffusePath::Forward;
    if (std::strcmp(value, "deferred") == 0)
      return DiffusePath::Deferred;
    throw std::invalid_argument(
        "OVR_DIFFUSE_PATH must be auto, forward or deferred");
  }();
  bool preferDeferredDiffuse() const;
  std::unique_ptr<detail::DeferredDiffuse> deferredDiffuse;
  std::future<std::unique_ptr<detail::DeferredDiffuse>> deferredDiffuseWarmup;
  void beginDeferredDiffusePreparation(const MaterialPrograms&);
  const unsigned directLightCandidates = [] {
    const char *value = std::getenv("OVR_DIRECT_LIGHT_CANDIDATES");
    if (!value)
      return 8u;
    for (unsigned count : {1u, 4u, 8u, 16u, 64u})
      if (std::to_string(count) == value)
        return count;
    throw std::invalid_argument(
        "OVR_DIRECT_LIGHT_CANDIDATES must be 1, 4, 8, 16 or 64");
  }();
  // Shared geometry ownership does not select the environment estimator.
  // Environment shaders/depth views depend on rayVisibilityRequested instead.
  std::unique_ptr<detail::RayScene> rayScene;
  std::unique_ptr<detail::SoftwareScene> softwareScene;
  const bool softwareDepthCaptureForced = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_SOFTWARE_DEPTH");
    return value && std::strcmp(value, "1") == 0;
  }();
  const bool softwareDepthCaptureRequested = [this] {
    const char *value = std::getenv("OVR_ENVIRONMENT_SOFTWARE_DEPTH");
    if (!value)
      return fastPreset;
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument(
        "OVR_ENVIRONMENT_SOFTWARE_DEPTH must be 0 or 1");
  }();
  const uint64_t softwareDepthPixelLimit = [] {
    const char *value =
        std::getenv("OVR_ENVIRONMENT_SOFTWARE_DEPTH_MAX_PIXELS");
    if (!value)
      return uint64_t(65536);
    char *end{};
    const auto count = std::strtoull(value, &end, 10);
    if (!end || end == value || *end || count > 96ull * 256 * 256)
      throw std::invalid_argument("Invalid software depth pixel limit");
    return uint64_t(count);
  }();
  std::unique_ptr<detail::SoftwareDepthCapture> softwareDepthCapture;
  bool surfaceResolveRequested = [this] {
    const char *value = std::getenv("OVR_SURFACE_RESOLVE");
    if (!value)
      return preset == RasterPreset::Fast || screenReflectionsRequested ||
             bool(diffuseIrradianceOptions);
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_SURFACE_RESOLVE must be 0 or 1");
  }();
  bool gpuCameraCull = [this] {
    const char *value = std::getenv("OVR_GPU_CAMERA_CULL");
    if (!value)
      // Visibility work also feeds ordinary forward rendering. Its default
      // policy is independent of multisampling and the optional ID target.
      return preset == RasterPreset::Fast;
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_GPU_CAMERA_CULL must be 0 or 1");
  }();
  const unsigned adaptiveShadingMode = [] {
    const char *value = std::getenv("OVR_ADAPTIVE_SHADING");
    if (!value || std::strcmp(value, "0") == 0)
      return 0u;
    if (std::strcmp(value, "1") == 0)
      return 1u;
    if (std::strcmp(value, "2") == 0)
      return 2u; // Forced-fine scheduling control.
    throw std::invalid_argument("OVR_ADAPTIVE_SHADING must be 0, 1 or 2");
  }();
  const bool profileAdaptiveShading = [] {
    const char *value = std::getenv("OVR_PROFILE_ADAPTIVE_SHADING");
    return value && std::strcmp(value, "1") == 0;
  }();
  std::unique_ptr<detail::AdaptiveShading> adaptiveShading;
  const bool adaptiveInlineShadows = [] {
    const char *value = std::getenv("OVR_ADAPTIVE_INLINE_SHADOWS");
    return value && std::strcmp(value, "1") == 0;
  }();
  const float adaptiveShadowThreshold = [] {
    const char *value = std::getenv("OVR_ADAPTIVE_SHADOW_THRESHOLD");
    if (!value)
      return 1.f / 32.f;
    char *end{};
    const float threshold = std::strtof(value, &end);
    if (!end || end == value || *end || !std::isfinite(threshold) ||
        threshold < 0 || threshold > 1)
      throw std::invalid_argument(
          "Adaptive shadow threshold must be between zero and one");
    return threshold;
  }();
  const bool gpuMeshletCull = [] {
    const char *value = std::getenv("OVR_GPU_MESHLET_CULL");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_GPU_MESHLET_CULL must be 0 or 1");
  }();
  // Experimental until image and motion qualification is complete; the
  // large-scene policy enables whole-range LOD when GPU camera work exists.
  const bool geometryLodExplicit = std::getenv("OVR_GEOMETRY_LOD") != nullptr;
  bool geometryLod = [this] {
    const char *value = std::getenv("OVR_GEOMETRY_LOD");
    if (!value) return largeScene && gpuCameraCull;
    if (std::strcmp(value, "0") == 0) return false;
    if (std::strcmp(value, "1") == 0 || std::strcmp(value, "regional") == 0) return true;
    throw std::invalid_argument("OVR_GEOMETRY_LOD must be 0, 1 or regional");
  }();
  const bool regionalGeometry = std::getenv("OVR_GEOMETRY_LOD") &&
      std::strcmp(std::getenv("OVR_GEOMETRY_LOD"), "regional") == 0;
  // With a regional size threshold, ranges below it keep whole-range LOD.
  const bool regionalWholeRangeLod = std::getenv("OVR_REGIONAL_MIN_INDICES") != nullptr;
  std::unique_ptr<detail::RegionalScene> regionalScene;
  // Experimental until full-scene color and motion qualification is complete.
  std::shared_ptr<const detail::GeometrySources> coverageSources;
  std::shared_ptr<detail::CoverageGeometryResidency> coverageGeometry;
  std::array<std::unique_ptr<detail::CoverageScene>,2> coverageScenes;
  std::array<bool,2> coverageUnavailable{};
  std::shared_ptr<TextureResources> coverageTextures;
  std::vector<std::shared_ptr<const void>> coverageImages;
  void resetCoverage();
  void retireCoverage(unsigned);
  bool prepareCoverage(unsigned,std::span<const Draw>,InstanceView,
                       const std::shared_ptr<MaterialSnapshot>&,bool linear);
  // Prefer the measured mesh path for already-enabled regional visibility.
  // Device limits and per-frame material admission still retain indexed work.
  const bool regionalMeshRequested = [this] {
    const char *value = std::getenv("OVR_REGIONAL_MESH");
    if (!value)
      return regionalGeometry && surfaceResolveRequested;
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_REGIONAL_MESH must be 0 or 1");
  }();
#ifdef OVR_VULKAN_MESH
  uint32_t meshMaxGroups{};
  bool meshUnavailable{}, meshQuerySupported{};
  std::unique_ptr<detail::RegionalMeshScene> meshScene;
  std::unique_ptr<detail::RegionalMeshRaster> meshRaster;
  void prepareRegionalMesh(unsigned slot, bool enabled);
#endif
  const bool regionalProvokingIndices = [] {
    const char *value = std::getenv("OVR_REGIONAL_PROVOKING_IDS");
    if (!value || std::strcmp(value, "0") == 0) return false;
    if (std::strcmp(value, "1") == 0) return true;
    throw std::invalid_argument("OVR_REGIONAL_PROVOKING_IDS must be 0 or 1");
  }();
  std::unique_ptr<detail::CameraWork> cameraWork, wireframeWork, meshEdgeWork;
  std::unique_ptr<detail::CameraOcclusion> cameraOcclusion;
  const bool automaticCameraOcclusion =
      std::getenv("OVR_CAMERA_OCCLUDER_INDICES") == nullptr;
  // Capability selection may lower this during device initialization. It is
  // immutable once material workers can query wantsCameraDepthPrograms().
  uint32_t cameraOccluderIndices = [this] {
    const char* value = std::getenv("OVR_CAMERA_OCCLUDER_INDICES");
    // Large scenes keep seeds too, limited to occluders that project large
    // (OVR_CAMERA_SEED_PIXELS); unrestricted seeds re-rasterized most of a
    // wide view's candidates.
    if(!value)return preset == RasterPreset::Fast && gpuCameraCull ? (largeScene ? 65536u : 24576u) : 0u;
    uint32_t parsed{};
    const auto end=value+std::strlen(value);
    const auto result=std::from_chars(value,end,parsed);
    if(result.ec!=std::errc{} || result.ptr!=end || parsed>65536)
      throw std::invalid_argument("OVR_CAMERA_OCCLUDER_INDICES must be 0..65536");
    return parsed;
  }();
  bool cameraOcclusionDisabled{}; // Render-thread allocation fallback; no retries.
  std::unique_ptr<detail::EdgeCompact> edgeCompact;
  // Diagnostic opt-out only; retained GPU compaction is the normal edge path.
  bool edgeCompactionRequested =
      !std::getenv("OVR_GPU_EDGE_COMPACTION") ||
      std::strcmp(std::getenv("OVR_GPU_EDGE_COMPACTION"), "0");
  const bool gpuCaptureExplicit =
      std::getenv("OVR_GPU_CAPTURE_WORK") != nullptr;
  // GPU capture work culls each environment view on the GPU, in every preset (frame_submission.cpp
  // selects it).
  bool gpuCaptureRequested = [] {
    const char *value = std::getenv("OVR_GPU_CAPTURE_WORK");
    if (!value) return true;
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_GPU_CAPTURE_WORK must be 0 or 1");
  }();
  std::unique_ptr<detail::CaptureWork> captureWork;
  bool gpuShadowRequested = [] {
    const char *value = std::getenv("OVR_GPU_SHADOW_WORK");
    if (!value || std::strcmp(value, "1") == 0)
      return true;
    if (std::strcmp(value, "0") == 0)
      return false;
    throw std::invalid_argument("OVR_GPU_SHADOW_WORK must be 0 or 1");
  }();
  const bool gpuShadowDependenciesRequested = [] {
    const char *value = std::getenv("OVR_GPU_SHADOW_DEPENDENCIES");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_GPU_SHADOW_DEPENDENCIES must be 0 or 1");
  }();
  const bool automaticShadowWork =
      !std::getenv("OVR_GPU_SHADOW_WORK") && !gpuShadowDependenciesRequested;
  std::unique_ptr<detail::CaptureWork> shadowWork;
  const unsigned surfaceVisibilityStride = [] {
    const char *value = std::getenv("OVR_SURFACE_VISIBILITY_STRIDE");
    if (!value || std::strcmp(value, "0") == 0)
      return 0u;
    if (std::strcmp(value, "1") == 0)
      return 1u;
    if (std::strcmp(value, "2") == 0)
      return 2u;
    throw std::invalid_argument(
        "OVR_SURFACE_VISIBILITY_STRIDE must be 0, 1 or 2");
  }();
  const bool profileSurfaceVisibility = [] {
    const char *value = std::getenv("OVR_PROFILE_SURFACE_VISIBILITY");
    return value && std::strcmp(value, "0") != 0;
  }();
  const bool surfaceVisibilityQueued = [] {
    const char *value = std::getenv("OVR_SURFACE_VISIBILITY_QUEUE");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_SURFACE_VISIBILITY_QUEUE must be 0 or 1");
  }();
  const bool surfaceMaterialPrepared = [] {
    const char *value = std::getenv("OVR_SURFACE_MATERIAL_PREPARE");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_SURFACE_MATERIAL_PREPARE must be 0 or 1");
  }();
  const bool surfaceMotion = [] {
    const char *value = std::getenv("OVR_SURFACE_MOTION");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_SURFACE_MOTION must be 0 or 1");
  }();
  VkPipeline surfaceMotionPipeline{};
  VkPipeline surfaceMotionRegionalPipeline{};
  VkPipeline surfaceReceiverPipeline{};
  detail::GpuMotionHistory motionState;
  std::unique_ptr<detail::GpuMotionPreparation> motionPreparation;
  const bool surfaceHistoryRequested = [] {
    const char *value = std::getenv("OVR_SURFACE_HISTORY");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_SURFACE_HISTORY must be 0 or 1");
  }();
  const bool surfaceResultReuseRequested = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_RESULT_REUSE");
    if (!value || std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_ENVIRONMENT_RESULT_REUSE must be 0 or 1");
  }();
  bool environmentProbeRequested = [this] {
    const char *value = std::getenv("OVR_ENVIRONMENT_PROBES");
    if (!value)
      return fastPreset && !rayVisibilityRequested &&
             !surfaceVisibilityStride && !surfaceVisibilityQueued &&
             !surfaceMaterialPrepared && !surfaceHistoryRequested &&
             !surfaceResultReuseRequested && !directSamples();
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_ENVIRONMENT_PROBES must be 0 or 1");
  }();
  bool skyVisibilityRequested = [this] {
    const char *value = std::getenv("OVR_DIFFUSE_SKY_VISIBILITY");
    if (!value)
      return fastPreset;
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument("OVR_DIFFUSE_SKY_VISIBILITY must be 0 or 1");
  }();
  std::unique_ptr<detail::SkyVisibility> skyVisibility;
  const unsigned environmentProbeAxis = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_PROBE_AXIS");
    if (!value || std::strcmp(value, "32") == 0)
      return 32u;
    if (std::strcmp(value, "64") == 0)
      return 64u;
    throw std::invalid_argument("OVR_ENVIRONMENT_PROBE_AXIS must be 32 or 64");
  }();
  bool environmentProbeRadianceRequested = [this] {
    const char *value = std::getenv("OVR_ENVIRONMENT_PROBE_RADIANCE");
    // Preserve prepared source detail before applying current GGX/material
    // response. Direct low-order probe radiance remains an explicit speed
    // option.
    if (!value)
      return false;
    if (std::strcmp(value, "0") == 0)
      return false;
    if (std::strcmp(value, "1") == 0)
      return true;
    throw std::invalid_argument(
        "OVR_ENVIRONMENT_PROBE_RADIANCE must be 0 or 1");
  }();
  std::unique_ptr<detail::EnvironmentProbeGrid> environmentProbes;
  const bool environmentPlaneMomentsRequested = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_PLANE_MOMENTS");
    if (!value || !std::strcmp(value, "0"))
      return false;
    if (!std::strcmp(value, "1"))
      return true;
    throw std::invalid_argument("OVR_ENVIRONMENT_PLANE_MOMENTS must be 0 or 1");
  }();
  std::unique_ptr<detail::EnvironmentDepthMoments> environmentMoments;
  const unsigned surfaceHistorySamples = [] {
    const char *value = std::getenv("OVR_SURFACE_HISTORY_SAMPLES");
    if (!value)
      return 8u;
    for (unsigned count : {4u, 8u, 16u, 32u})
      if (std::to_string(count) == value)
        return count;
    throw std::invalid_argument(
        "OVR_SURFACE_HISTORY_SAMPLES must be 4, 8, 16 or 32");
  }();
  std::unique_ptr<detail::SurfaceHistory> surfaceHistory;
  uint64_t surfaceHistoryAppearanceRevision{};
  VkPipeline surfaceHistoryPipeline{};
  VkPipeline surfaceDispatchPipeline{};
  std::unique_ptr<detail::SurfaceVisibility> surfaceVisibility;
  std::unique_ptr<detail::VisibilityBuffer> surfaceBuffer;
  std::unique_ptr<detail::SurfaceGroupProfile> surfaceGroupProfile;
  std::unique_ptr<detail::SelectionQuery> selectionQuery;
  struct SelectionScratch {
    Image ids, depth;
    Buffer instances, eligible, representatives, results;
    size_t capacity{};
    uint32_t width{}, height{};
    VkDescriptorPool pool{};
    VkDescriptorSet set{};
    VkCommandBuffer command{};
    VkFence fence{};
  } selection;
  const unsigned rayDiffuseSamples = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_RAY_DIFFUSE_SAMPLES");
    if (!value)
      return 32u;
    if (std::strcmp(value, "0") == 0)
      return 0u;
    for (unsigned count : {8u, 16u, 32u, 64u})
      if (std::to_string(count) == value)
        return count;
    throw std::invalid_argument(
        "OVR_ENVIRONMENT_RAY_DIFFUSE_SAMPLES must be 0, 8, 16, 32 or 64");
  }();
  // Diagnostic specialization only; never a selectable shipping quality mode.
  const unsigned profileEnvironmentLobes = [] {
    const char *value = std::getenv("OVR_PROFILE_ENVIRONMENT_LOBES");
    if (!value)
      return 7u;
    if (!gpuPassProfiling() || value[0] < '0' || value[0] > '7' ||
        value[1] != '\0')
      throw std::invalid_argument("OVR_PROFILE_ENVIRONMENT_LOBES requires GPU "
                                  "profiling and a mask from 0 to 7");
    return unsigned(value[0] - '0');
  }();
  const unsigned profileAreaLobes = [] {
    const char *value = std::getenv("OVR_PROFILE_AREA_LOBES");
    if (!value)
      return 7u;
    if (!gpuPassProfiling() || value[0] < '0' || value[0] > '7' ||
        value[1] != '\0')
      throw std::invalid_argument("OVR_PROFILE_AREA_LOBES requires GPU "
                                  "profiling and a mask from 0 to 7");
    return unsigned(value[0] - '0');
  }();
  const bool environmentFrontToBack = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_FRONT_TO_BACK");
    return value && std::strcmp(value, "0") != 0;
  }();
  VkSampleCountFlagBits samples{VK_SAMPLE_COUNT_1_BIT};
  std::string name;
  bool externalMemory{}, dmaBufMemory{}, drmModifierImages{}, timelineAvailable{},
      pipelineStatistics{};
  PFN_vkCmdBeginDebugUtilsLabelEXT beginDebugLabel{};
  PFN_vkCmdEndDebugUtilsLabelEXT endDebugLabel{};
  VkSemaphore completionTimeline{};
  std::array<uint8_t, 16> deviceUUID{};
  VkPhysicalDeviceMemoryProperties memoryProperties{};
  VkCommandPool pool{};
  VkPipelineLayout layout{};
  VkPipelineLayout surfaceReceiverLayout{};
  // Hardware area-shadow rays beside scene-probe GI: set 3 of the shared
  // layout stays the software scene GI reads; the visibility pass alone binds
  // the ray scene there through this layout (see areaRaysBesideGi).
  VkPipelineLayout areaRayLayout{};
  bool areaRayFallbackReported{};
  // Temporal accumulation of ray-traced rectangle visibility (area_shadow_temporal.comp), on with
  // hardware rays unless OVR_AREA_SHADOW_TEMPORAL=0; 1x only.
  const bool areaShadowTemporal = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_TEMPORAL");
    return !(value && std::strcmp(value, "0") == 0);
  }();
  std::unique_ptr<detail::AreaShadowTemporal> areaTemporal;
  // Hardware rays at 1x, unless OVR_AREA_SHADOW_COMBINED=0: broad traced rectangles share one
  // visibility plane, the visibility of their summed light; each pixel traces one of them chosen by
  // its unshadowed contribution (visibility.comp), so ray cost and memory do not grow with their
  // count. Small ones keep their own planes.
  const bool areaShadowCombined = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_COMBINED");
    return !value || std::strcmp(value, "0") != 0;
  }();
  // Rectangles at least this wide (OVR_AREA_SHADOW_COMBINED_EXTENT, scene units, default 1) share
  // the combined plane; smaller ones cast sharper shadows, which one combined ratio would blur, and
  // keep their own planes.
  const float areaShadowCombinedExtent = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_COMBINED_EXTENT");
    return value ? std::strtof(value, nullptr) : 1.f;
  }();
  template <class Light> bool sharesCombinedPlane(const Light &light) const {
    const auto length = [](const float *axis) {
      return std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    };
    return 2 * std::max(length(light.axisU.data()), length(light.axisV.data())) >=
           areaShadowCombinedExtent;
  }
  // Hardware rays at 1x, unless OVR_AREA_SHADOW_SPECULAR=0: each traced plane gets a specular
  // plane, the visibility of the emitter point the eye's mirror reflection sees, which glossy
  // shading uses for the light's specular (mesh.frag areaSpecularRatio).
  const bool areaShadowSpecular = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SPECULAR");
    return !value || std::strcmp(value, "0") != 0;
  }();
  bool specularAreaShadows() const {
    return areaShadowSpecular && areaShadowRaySamples && !areaShadowSoftware &&
           samples == VK_SAMPLE_COUNT_1_BIT;
  }
  // Unless OVR_AREA_SPECULAR_LOBE=0, specular planes trace reflections sampled from each receiver's GGX lobe, not
  // only its mirror direction: shading leaves every pixel's roughness at the visibility buffer's end for the next
  // frame's rays (mesh.frag areaStoreRoughness), and glossy shading then uses the specular plane at any roughness.
  // A mirror point stood for the lobe only below roughness 0.35; rougher receivers took the diffuse ratio, which a
  // broad emitter barely lowers, so a table left the floor in front of it reflecting a 55 m panel almost fully.
  const bool areaSpecularLobeRequested = [] {
    const char *value = std::getenv("OVR_AREA_SPECULAR_LOBE");
    return !value || std::strcmp(value, "0") != 0;
  }();
  bool areaSpecularLobe() const { return areaSpecularLobeRequested && specularAreaShadows(); }
  // Unless OVR_ENVIRONMENT_RAYS=0, the combined visibility pass also traces each pixel's glossy
  // reflections of the dome (its GGX lobe, with areaSpecularLobe's roughness) into one more plane
  // after the light planes, the share that reaches the sky, denoised with them; glossy shading
  // reads it in place of marching the environment field's depth views (mesh.frag
  // environmentRayVisibility, environment_visibility.glsl). Clearcoat lobes and devices without
  // hardware rays keep the field.
  const bool environmentRaysRequested = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_RAYS");
    return !value || std::strcmp(value, "0") != 0;
  }();
  bool environmentRayPlane() const {
    return environmentRaysRequested && areaSpecularLobe() && combinedAreaShadows();
  }
  // Unless OVR_AREA_SHADOW_SPHERES=0, shadowed sphere and spot lights, and unless
  // OVR_AREA_SHADOW_SUN=0 distant lights, are ray traced too (with traced rectangles,
  // tracePointLights), each with its own plane (with combined planes, whose full-frame dispatch
  // reads their slots negated in shapingCone.w; visibility.comp), while those planes fit the
  // visibility budget (frame_submission.cpp), at most areaShadowPointPlanes of them. On the harness
  // suite they improve still sphere and disk scenes (luxtest sphere RMSE 0.057 -> 0.045, disk 0.059
  // -> 0.049) and pass as many scenes as shadow maps; each costs a ray per pixel that no sparse
  // level reduces (64 sphere lights at 640x360: 0.5 ms with the default cap, 4.4 ms with a plane
  // each).
  const bool areaShadowSpheres = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SPHERES");
    return !value || std::strcmp(value, "0") != 0;
  }();
  const bool areaShadowSun = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SUN");
    return !value || std::strcmp(value, "0") != 0;
  }();
  // The most sphere, spot and distant lights traced at once (OVR_AREA_SHADOW_POINT_PLANES, default
  // 4): distant lights first, then the brightest at the eye; the rest keep their shadow maps
  // (frame_submission.cpp).
  const uint32_t areaShadowPointPlanes = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_POINT_PLANES");
    return value ? uint32_t(std::strtoul(value, nullptr, 10)) : 4u;
  }();
  // The lights (by record) traced last frame: a traced light keeps its plane unless another
  // outranks it by half.
  std::vector<uint8_t> pointSelection;
  // Per visibility slot (below 64), a hash of the records of the lights it traced last frame
  // (frame_submission.cpp): a slot whose lights changed drops its denoiser history for a frame.
  std::array<uint64_t, 64> areaPlaneLights{};
  bool tracePointLights() const {
    return (areaShadowSpheres || areaShadowSun) && combinedAreaShadows();
  }
  // Whether a light's type is traced like a sphere (tracePointLights).
  template <class Light> bool pointTraced(const Light &light) const {
    return light.intensityType[3] < .5f ? areaShadowSun
                                        : light.intensityType[3] < 2.5f && areaShadowSpheres;
  }
  bool combinedAreaShadows() const {
    return areaShadowCombined && areaShadowRaySamples && !areaShadowSoftware &&
           samples == VK_SAMPLE_COUNT_1_BIT;
  }
  // The previous frame traced rectangle visibility (its shadow views are not planned).
  bool areaRaysTraced{};
  VkPipeline aoPipeline{}, aoBlurPipeline{}, clusterPipeline{},
      clusterCountPipeline{}, clusterBoundsPipeline{}, clusterPrefixPipeline{}, clusterGroupsPipeline{},
      clusterSortPipeline{};
  // Visibility is an optional, substantial shader path. Specialize it away
  // in ordinary lighting instead of paying its register/code footprint.
  struct CaptureBuffers {
    Buffer instances, indirect;
    size_t instanceCapacity{}, indirectCapacity{};
  };
  struct CaptureScratch : CaptureBuffers {
    Buffer readback;
    size_t readbackCapacity{};
    VkCommandBuffer command{};
    VkFence fence{};
    VkQueryPool queries{};
  } depthCapture;
  struct ColorReadbackScratch {
    Buffer staging;
    size_t capacity{};
    VkCommandPool pool{};
    VkCommandBuffer command{};
    VkFence fence{};
  } colorReadback;
  std::mutex colorReadbackMutex;
  // Retained outputs can be mapped from a presenter thread while the render
  // thread submits the next frame. Vulkan requires external queue sync.
  std::mutex queueMutex;
  std::mutex depthPoolMutex;
  std::vector<DepthTarget> depthPool;
  uint64_t depthPoolBytes{};
  // With scene-probe GI (the Lit default), area-light shadows default to
  // prefiltered moments (EVSM). Moore Lane's 50 shadowed local lights made
  // PCSS ~20 ms of its colour pass (29 -> 9.4 ms; RMSE 0.082 -> 0.065 at its
  // second capture); simple area-shadow fixtures lose some accuracy but keep
  // their verdicts (Lit 67 / 87, 68 / 76). The environment-only path has no
  // filterable variants and keeps PCSS, as do retained area shadows (their
  // visibility replaces the filtered maps). OVR_AREA_SHADOW_FILTER overrides.
  const bool areaShadowMoments = [this] {
    const char *value = std::getenv("OVR_AREA_SHADOW_FILTER");
    if (filterableShadowOptions.enabled)
      return true;
    if (value)
      return std::strcmp(value, "evsm") == 0;
    return bool(diffuseIrradianceOptions) && !areaVisibilityOptions && !areaShadowRaySamples;
  }();
  std::unique_ptr<detail::FilterableAreaShadows> areaMoments;
  const bool areaShadowPcf = [this] {
    if (areaShadowMoments)
      return false;
    const char *value = std::getenv("OVR_AREA_SHADOW_FILTER");
    if (!value)
      return fastPreset && !reuseShadowTiles && !profileShadowReuse &&
             !areaShadowRaySamples && !directSamples();
    if (std::strcmp(value, "pcss") == 0)
      return false;
    if (std::strcmp(value, "evsm") == 0)
      return false;
    if (std::strcmp(value, "pcf") == 0)
      return true;
    throw std::invalid_argument(
        "OVR_AREA_SHADOW_FILTER must be pcss, pcf or evsm");
  }();
  // Fixed emitter quadrature needs actual quarter-center capture origins.
  // The existing atlas planner keeps single-origin PCSS when capacity runs out.
  const bool areaMultiview = areaShadowPcf || [this] {
    if (filterableShadowOptions.enabled)
      return filterableShadowOptions.captureOrigins == 4;
    const char *value = std::getenv("OVR_AREA_SHADOW_MULTIVIEW");
    return value && std::strcmp(value, "0") != 0;
  }();
  const bool boundedVisibility = [] {
    const char *value = std::getenv("OVR_SHADOW_WORK_BOUNDS");
    return !value || std::strcmp(value, "0") != 0;
  }();
  static constexpr uint64_t visibilityBufferBudget = 128ull * 1024 * 1024;
  uint64_t visibilityResourceBudget = 256ull * 1024 * 1024;
  // Two RGBA32F receivers; the prepass borrows the frame slot depth image.
  static constexpr uint64_t visibilityReceiverBytes = 32;
  VkPipeline visibilityPipeline{}, denseVisibilityPipeline{},
      visibilityBoundsPipeline{};
  float shadowSubpixelGuard{1.f / 64};
  enum class VisibilityMode { Automatic, Disabled, Forced };
  const VisibilityMode visibilityMode = [] {
    const char *value = std::getenv("OVR_SHADOW_VISIBILITY_PASS");
    if (!value || std::strcmp(value, "auto") == 0)
      return VisibilityMode::Automatic;
    return std::strcmp(value, "0") == 0 ? VisibilityMode::Disabled
                                        : VisibilityMode::Forced;
  }();
  bool visibilityRequested = visibilityMode != VisibilityMode::Disabled;
  VkExtent3D visibilityMaxExtent{};
  bool preferVisibility(uint32_t rectangles) const;
  const bool reuseVisibility = [] {
    const char *value = std::getenv("OVR_SHADOW_VISIBILITY_CACHE");
    return !value || std::strcmp(value, "0") != 0;
  }();
  struct TransparentDraw {
    Draw draw;
    float depth;
    bool finite;
  };
  std::vector<Draw> opaqueDraws, shadowDraws;
  detail::InstanceValidation instanceValidation;
  detail::DrawPlanState drawPlanState;
  detail::TransformClassState transformClassState;
  // Precision qualification also covers independent mesh-edge geometry.
  std::vector<Draw> factorPrecisionDraws;
  detail::FactorArithmetic factorArithmetic{detail::FactorArithmetic::Baseline};
  bool factorArithmeticChecked{}, factorSamplesWritten{};
  std::optional<InstanceTransformSource::Version> factorSampleInitialVersion;
  const std::string factorSamplePath = [] {
    const auto* path = std::getenv("OVR_PROFILE_FACTOR_SAMPLES");
    return path ? std::string(path) : std::string{};
  }();
  std::unique_ptr<detail::InstanceFactorUploads> instanceFactorUploads;
  std::unique_ptr<detail::PackedInstanceUploads> packedInstanceUploads;
  VkDeviceSize factorStorageRange{};
  uint64_t plannedCollapsedCount{}, plannedCollapsedIndices{};
  std::vector<std::pair<double, Draw>> orderedOpaqueDraws;
  std::vector<TransparentDraw> transparentDraws;
  std::vector<Draw> transparentCandidates;
  bool profileCull = std::getenv("OVR_PROFILE_CULL") != nullptr;
  // Regional counters do not force CPU transform/camera classification. The
  // bounded readback is enabled only for explicit diagnostic runs.
  const bool profileRegional = [] {
    const char* value = std::getenv("OVR_PROFILE_REGIONAL");
    return value && std::strcmp(value, "1") == 0;
  }();
  const bool cullCollapsed = [] {
    const char *value = std::getenv("OVR_CULL_COLLAPSED");
    return !value || std::strcmp(value, "0") != 0;
  }();
  VkDescriptorSetLayout lightingLayout{};
  VkDescriptorPool descriptorPool{};
  VkDescriptorSetLayout textureLayout{};
  std::shared_ptr<TextureResources> textureResources;
  // Texture transfers finish before returning from uploadTexturesImpl, so
  // their host-visible staging window can be reused by later publications.
  Buffer textureUploadStaging;
  VkDeviceSize textureUploadStagingCapacity{};
  VkFence textureUploadFence{};
  VkCommandBuffer pendingTextureUploadCommand{};
  std::shared_ptr<TextureResources> pendingTextureUploadResources;
  void retireTextureUpload();
  std::shared_ptr<MaterialPrograms> materialPrograms;
  // Pending libraries own their pipelines until the render thread publishes
  // them. An active job may still be inside a driver call after cancellation.
  std::future<std::shared_ptr<MaterialPrograms>> pendingMaterialPrograms;
  std::shared_ptr<std::atomic<bool>> pendingMaterialCancel;
  struct MaterialJob {
    std::shared_ptr<MaterialPrograms> candidate;
    std::shared_ptr<std::atomic<bool>> cancelled;
    bool areaLights{};
    std::vector<uint8_t> blends;
    std::promise<std::shared_ptr<MaterialPrograms>> output;
  };
  std::mutex materialJobMutex;
  std::condition_variable_any materialJobReady;
  std::optional<MaterialJob> queuedMaterialJob;
  std::jthread materialWorker;
  std::shared_ptr<MaterialSnapshot> materialSnapshot;
  SceneMaterialPipelines &
  materialPipelines(const std::shared_ptr<MaterialSnapshot> &snapshot,
                    bool minimal = false) {
    if (minimal && (!snapshot || snapshot->common))
      return snapshot ? minimalCommonPipelines : minimalPipelines;
    return snapshot && snapshot->common ? commonMaterialPipelines : *this;
  }
  VkDescriptorSetLayout materialSetLayout{};
  VkPipelineLayout materialLayout{};
  VkPipelineLayout materialCameraLayout{};
  std::vector<VkDescriptorSetLayout> pipelineSetLayouts;
  bool compactLightingSupported{};
  VkDescriptorSet textureSet{};
  Buffer fallbackMaterials;
  VkDescriptorSet sceneTextureSet() const {
    return materialSnapshot && materialSnapshot->common ? materialSnapshot->set
                                                        : textureSet;
  }
  std::span<const uint32_t> materialKinds() const {
    return materialSnapshot
               ? std::span<const uint32_t>(materialSnapshot->classes)
               : std::span<const uint32_t>{};
  }
  std::span<const uint8_t> materialBlending() const {
    return materialSnapshot
               ? std::span<const uint8_t>(materialSnapshot->blending)
               : std::span<const uint8_t>{};
  }
  VkSampler sampler{}, shadowSampler{}, depthSampler{}, aoSampler{};
  std::array<VkSampler, OVR_MATERIAL_NATIVE_SAMPLERS> materialSamplers{};
  std::vector<std::array<uint32_t, 2>> textureDimensions;
  uint32_t textureCount{}, textureLimit{};
  detail::LightRecords lights;
  std::shared_ptr<const lighting::PhotometricResources> photometry;
  // Far-field light grid (lighting/light_far_field.h) over the receiver region.
  lighting::LightFarField lightFarField;
  std::optional<std::pair<std::array<float, 3>, std::array<float, 3>>> lightFieldRegion;
  uint64_t lightRevision{1};
  detail::ShadowScene shadowScene;
  // Snapped or retained sun cascades (detail::shadowCascadeHistory).
  detail::ShadowCascadeHistory shadowCascades = detail::shadowCascadeHistory(largeScene);
  const bool selectiveShadowViews = detail::shadowViewCacheEnabled();
  detail::ShadowViewState shadowViews;
  detail::ShadowViewEpochs staticShadowEpochs{}, visibilityShadowEpochs{};
  FilterableAreaShadowEvaluation visibilityFilterableEvaluation{};
  Image staticShadowAtlas;
  bool staticShadowInitialized{};
  // Views a slot composed from all casters without refreshing the shared
  // static image. They remain dirty until a static pass redraws them.
  std::array<bool, detail::shadowViewLimit> staticShadowDeferred{};
  uint64_t staticShadowRevision{};
  uint32_t staticShadowViewCount{}, staticShadowTileSize{};
  std::array<detail::ShadowMatrix, detail::shadowViewLimit>
      staticShadowMatrices{};
  std::array<detail::ShadowDepth, detail::shadowViewLimit> staticShadowDepth{};
  VkQueryPool queries{};
  // Diagnostic pipeline work counts, independent of executable/register stats.
  const bool profileRasterCounters = [] {
    const char *value = std::getenv("OVR_PROFILE_RASTER_COUNTERS");
    return value && std::strcmp(value, "0") != 0;
  }();
  VkQueryPool rasterQueries{};
  // The area-shadow ms controller and its sparse tracing (visibility.comp areaRaySkip). Level 0
  // traces every pixel; 1 traces settled pixels (resolved exactly 0 or 1 last frame, inside a
  // settled 3x3) one frame in four and keeps their history the other frames; 2 also traces broad
  // penumbrae (a filter of 6 pixels or more, flagged by the denoiser) one frame in four, filled
  // from traced neighbours by their wide filter; 3 every pixel so. Level 2 is the default: in the
  // robot demo warehouse its nine shots and moving-caster lag match level 0 (robot shadow
  // error 3.27 against 3.28 /255). While the visibility pass and its denoiser (timed with
  // areaRayQueries, two timestamps per frame slot, read without waiting when the slot returns) take
  // more than OVR_AREA_SHADOW_BUDGET_MS (default 6; 0 disables it) for 8 measurements in a row the
  // controller moves to 3, and back after 8 below half of it. Level 3 keeps still frames unchanged
  // but lags moving shadows (robot shadow error 4.3 /255) for a visibility pass of 2.3 instead of
  // ~2.8 ms at 1080p. OVR_AREA_SHADOW_SPARSE=0 holds level 0, =settled 1, =broad 2 and =all 3.
  const bool areaShadowSparse = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SPARSE");
    return !value || std::strcmp(value, "0") != 0;
  }();
  // A level fixed by OVR_AREA_SHADOW_SPARSE (settled, broad, all), or -1 for the controller's.
  const int areaSparseFixed = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SPARSE");
    return !value                               ? -1
           : std::strcmp(value, "settled") == 0 ? 1
           : std::strcmp(value, "broad") == 0   ? 2
           : std::strcmp(value, "all") == 0     ? 3
                                                : -1;
  }();
  const float areaShadowBudgetMs = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_BUDGET_MS");
    return value ? std::max(0.f, float(std::atof(value))) : 6.f;
  }();
  uint32_t areaSparseLevel{2}, areaBudgetStreak{};
  float areaRayMilliseconds{};
  VkQueryPool areaRayQueries{};
  std::array<bool, frameCount> areaRayTimed{};
  const bool profileRasterPasses = [] {
    const char *value = std::getenv("OVR_PROFILE_RASTER_COUNTERS");
    return value && std::strcmp(value, "passes") == 0;
  }();
  enum RasterPass : uint32_t {
    CameraSeedPass, SurfaceIdentityPass, ColorPrefixPass,
    ColorOrdinaryMaterialPass, ColorRegionalMaterialPass, ColorTailPass,
    RasterPassCount
  };
  uint32_t rasterQueriesPerFrame() const { return profileRasterPasses ? uint32_t(RasterPassCount) : 1u; }
  const bool splitVertices = [] {
    const char *value = std::getenv("OVR_SPLIT_VERTEX_STREAMS");
    return !value || std::strcmp(value, "0") != 0;
  }();
  size_t vertexCount{};
  Buffer vertices, indices, lightingData;
  // Canonical indices remain authoritative for reconstruction, tracing and
  // fallback draws. This optional stream preserves their logical positions.
  Buffer rasterIndices;
  VkIndexType rasterIndexType{VK_INDEX_TYPE_UINT16};
  std::shared_ptr<const detail::RasterIndexTable> rasterIndexTable;
  // All submissions use one graphics queue. A visibility result can serve
  // adjacent frames regardless of their slot; barriers order overwrites after
  // prior readers. Frame parameters remain per slot.
  struct VisibilityTargets {
    Impl *owner;
    Image position, normal;
    explicit VisibilityTargets(Impl *owner) : owner(owner) {}
    ~VisibilityTargets();
    uint64_t bytes() const noexcept {
      return position.allocationBytes + normal.allocationBytes;
    }
  };
  // Allocation reuse only; camera/light certificates still invalidate on view
  // switches. Count actual memory, including driver padding: the RGBA32F pair
  // can exceed 64 MiB at 1080p even without MSAA. Bound idle storage to 128 MiB.
  detail::ExtentResourceCache<VisibilityTargets> visibilityTargets{128ull << 20};
  Buffer visibilityData;
  size_t visibilityBytes{};
  bool visibilityTablesInitialized{};
  uint64_t visibilitySceneRevision{};
  std::vector<detail::LightRecord> visibilityLights;
  std::array<float, 16> visibilityCamera{};
  std::array<float, 4> visibilityEye{};
  struct PooledOutput {
    Buffer buffer;
    uint32_t width{}, height{};
  };
  std::vector<PooledOutput> outputPool;
  VulkanColorStorage *failedOutputs{};
  std::mutex outputPoolMutex;
  uint64_t outputPoolBytes{}; // Actual idle allocations, across extents.
  static constexpr uint64_t outputPoolBudget = 64ull << 20;
  // Idle outputs scale with retained views (trimViews publishes these; output
  // release may run on another thread). A fixed 24-buffer pool made a
  // 256-product step free and reallocate ~230 color buffers every step.
  std::atomic<uint64_t> outputPoolViews{0}, outputPoolLimitBytes{outputPoolBudget};
  std::unique_ptr<detail::SelectionOutline> outlinePass;
  struct OutlineResources {
    Image ids, depth;
    Buffer mask, horizontal;
    VkDescriptorPool pool{};
    VkDescriptorSet sets[2]{};
    uint32_t width{}, height{};
  };
  std::unique_ptr<detail::DebugLines> debugLinePass, wireframePass;
  struct DebugLineResources {
    Buffer records;
    size_t capacity{};
    VkDescriptorPool pool{};
    VkDescriptorSet set{};
  };
  struct ViewTargets {
    Image color, lineColor, depth, multisampleColor, multisampleDepth;
    Image aoDepth, aoNormal, aoRaw, aoBlur;
    Buffer readback, depthReadback, gpuColor, motionOutput, motionReadback;
    bool aoInitialized{}, aoFullResolution{}, externalOwner{};
    // This frame's AO prepass depth (the camera's opaque depth) is in
    // DEPTH_READ_ONLY_OPTIMAL: visible-depth fitting reads it instead of
    // transitioning the camera depth (OVRGPUTAIL visible-depth 0.65 ms -> ~0).
    bool aoDepthCurrent{};
    uint64_t bytes() const;
  };
  struct SavedView {
    Impl* owner;
    uint32_t outputWidth{}, outputHeight{};
    uint64_t lastUse{};
    // Identifies this allocation of the view's targets. Frame slots record the
    // generation whose targets they hold; a slot rebinds after its own fence.
    uint64_t generation{};
    std::array<ViewTargets, frameCount> targets;
    detail::GpuMotionHistory motion;
    explicit SavedView(Impl* owner) : owner(owner) {}
    ~SavedView();
    uint64_t bytes() const;
  };
  // Every view that has been switched away from, including the active view
  // once any switch happened. A view's targets for slot i live in that slot
  // while slotViewGeneration[i] names the view, and in targets[i] otherwise.
  std::map<uint64_t, std::unique_ptr<SavedView>> savedViews;
  uint64_t activeView{}, viewUseSerial{};
  uint64_t activeViewGeneration{}, viewGenerations{};
  // Ordinary frame tokens expire at a view switch even while their slot still
  // holds the old view's targets: tokens at or below this serial are stale.
  uint64_t viewSwitchSerial{};
  std::array<uint64_t, frameCount> slotViewGeneration{};
  void bindViewTargets(uint32_t slot);
  void invalidateViewHistory();
  // Retained view targets: 1/8 of the largest device-local heap, at least
  // 256 MiB (OVR_SAVED_VIEW_BUDGET_MB overrides). Computed on first trim.
  uint64_t savedViewBudget{};
  // Cached sum of retained view bytes: summing every view on each activation
  // made a step of N views O(N^2). Recounted when views are added or removed,
  // and every 64 trims (lazy target moves and motion buffers drift it).
  uint64_t savedViewBytes{};
  uint32_t savedViewTrims{};
  bool savedViewBytesValid{};
  void waitViewSlots();
  void destroyViewTargets(ViewTargets&);
  std::unique_ptr<SavedView> makeView(uint32_t width, uint32_t height);
  void invalidateViewBindings();
  void trimViews();
  void clearViewMotion();
  VkDescriptorSetLayout panelLayout{};
  VkDescriptorPool panelPool{};
  VkPipeline panelPrepare{}, panelEvaluate{}, brickRequest{}, brickBuild{};
  VkPipeline densePunctual{}, denseMixed{}, denseResidual{};
  bool denseLights{}, panelBricks{};
  void recordBricks(VkCommandBuffer, uint32_t);
  void initPanels();
  void destroyPanels();
  void selectPanelShader(VkShaderModuleCreateInfo &, std::string_view, bool);

  struct Slot : ViewTargets {
    VkDescriptorSet panelSet{};
    Buffer panelData, panelCache, panelStatistics;
    std::shared_ptr<Buffer> panelReceivers;
    uint64_t panelRevision{};
    bool panelStatsPending{};
    VkDeviceSize panelBytes{}, receiverBytes{};
    bool panelConsumer{}, panelActive{}, panelAudit{};
    std::optional<detail::CameraVisibilityState> cameraVisibility;
    std::shared_ptr<MaterialSnapshot> materials;
    // Frames using the ordinary texture descriptor table must keep that
    // generation alive until their fence completes, including after a table
    // replacement that reuses only some images.
    std::shared_ptr<TextureResources> textures;
    DebugLineResources debugLines, wireframe, meshEdges;
    std::vector<std::shared_ptr<const geometry::EdgeTopology>> edgeSources;
    std::vector<uint32_t> edgeOffsets;
    std::vector<Draw> edgeDraws;
    size_t edgeRecordCount{};
    bool meshEdgeWorkActive{};
    Buffer compactEdges, compactEdgeCounts, compactEdgeScratch;
    size_t compactEdgeCapacity{}, compactCountCapacity{},
        compactScratchCapacity{};
    std::vector<uint32_t> edgeSourceCountIndices, edgeDrawCountIndices;
    std::vector<std::array<uint32_t, 3>> compactEdgeRanges;
    bool edgeCompactActive{}, edgeCompactValid{}, edgeCompactPending{};
    geometry::EdgeMode compactEdgeMode{};
    float compactEdgeDegrees{};
    OutlineResources outline;

    Image shadow, lightAtlas;
    uint32_t lightAtlasSize{}, shadowViewCount{}, lightAtlasTileSize{};
    bool lightAtlasInitialized{};
    uint64_t shadowSceneRevision{};
    detail::ShadowViewEpochs shadowEpochs{}, shadowWorkStaticEpochs{};
    std::array<detail::ShadowMatrix, detail::shadowViewLimit> shadowMatrices{};
    std::array<detail::ShadowDepth, detail::shadowViewLimit> shadowDepth{};
    bool lightRecordsShadowed{};
    uint32_t shadowSize{};
    bool shadowInitialized{};
    bool surfaceVisibilityActive{};
    uint64_t completedSerial{};
    uint64_t gpuTimingSerial{};
    uint32_t rasterPassMask{};
    bool diffuseMaterialTiming{};
    double gpuMilliseconds{};
    Buffer instances, instanceStaging, lighting;
    VkDescriptorBufferInfo diffuseInstanceTransforms{};
    bool diffuseInstanceTransformsReady{};
    VkDescriptorBufferInfo diffuseGeometry{};
    bool diffuseGeometryReady{};
    Buffer shadowWorkReadback;
    Buffer shadowReuseParameters, shadowReuseReadback;
    bool shadowReuseRecorded{};
    uint32_t shadowReuseReasons{};
    Buffer motionTransforms;
    size_t motionInstanceCapacity{};
    bool wireframeWorkActive{};
    detail::CoverageScene* coverage{};
    bool captureMotion{}, cameraWorkActive{}, regionalActive{}, adaptiveShadingActive{},
        linearColorActive{}, reflectionsActive{}, areaVisibilityActive{},
        diffuseIrradianceActive{}, diffuseResolveActive{},
        diffuseVisibilityActive{};
    bool gpuEnvironmentCaptureActive{};
    size_t shadowWorkCapacity{};
    std::vector<uint32_t> shadowWorkSlots;
    Buffer lights, clusterCounts, clusterIndices, clusterParams,
        shadowParameters;
    size_t lightBytes{}, clusterCapacity{}, clusterEntries{};
    // Host copy of the last cluster assignment total, read after the fence.
    Buffer clusterTotal;
    size_t clusterTotalCells{};
    // Farthest covered camera depth of this slot's frame (visible_depth.cpp).
    Buffer visibleDepth;
    VkDescriptorSet visibleDepthSet{};
    // Edge anti-aliasing scratch copy of the colour target (edge_aa.cpp).
    Image edgeAaScratch;
    VkDescriptorSet edgeAaSet{};
    VkDescriptorSet shadowRangeSet{};
    // Local shadow views redrawn in this slot's last frame, measured at the
    // start of its next one (shadow_range.cpp).
    using ShadowRangePush = detail::ShadowRangePush;
    struct ShadowRangeView {
      uint32_t view{};
      detail::ShadowMatrix matrix{};
      ShadowRangePush push{};
    };
    std::vector<ShadowRangeView> shadowRangeViews;
    detail::ShadowRangeState shadowRangeState;
    size_t shadowRangeLights{};
    VkImage shadowRangeAtlas{};
    uint32_t edgeAaWidth{}, edgeAaHeight{};
    std::array<float, 16> visibleDepthInverse{};
    std::array<float, 4> visibleDepthRow{};
    bool visibleDepthPending{};
    std::shared_ptr<const lighting::PhotometricResources> photometry;
    size_t photometryLightCount{SIZE_MAX};
    uint64_t lightRevision{}, clusterRevision{};
    detail::ClusterParams assignedClusters{};
    VkDescriptorSet lightingSet{}, environmentSet{}, environmentShadingSet{};
    Buffer environmentParameters;
    CaptureBuffers environmentCapture, environmentStaticCapture;
    Buffer environmentOcclusionBounds;
    size_t environmentOcclusionCapacity{};
    VkDescriptorSet environmentOcclusionSet{};
    uint32_t environmentOcclusionCount{};
    size_t instanceCapacity{};
    uint64_t instanceGeneration{};
    std::vector<detail::InstanceTableUpdates::Range> gpuTransformRanges;
    std::vector<detail::InstanceFactorUploads::Range> factorRanges;
    std::vector<detail::InstanceTableUpdates::Range> cpuTransformRanges;
    bool factorPrepared{}, packedPrepared{};
    detail::PackedInstanceUploads::Completion packedCompletion;
    bool packedDiagnosticsReported{};
    detail::InstanceTableUpdates instanceUpdates;
    detail::RecordUploadPlan<std::byte> instanceUpload;
    std::vector<VkBufferCopy> instanceCopies;
    VkCommandBuffer cmd{};
    VkFence fence{};
    uint64_t serial{};
    // Software scene content this slot last built (softwareSceneRevision).
    uint64_t softwareSceneRevision{};
    bool capture{}, captureDepth{}, captureGpu{};
  } slots[frameCount];
  void preparePanels(Slot &, bool, uint32_t);
  void readPanelAudit(Slot &);
  const char *panelAuditPath = std::getenv("OVR_DENSE_AUDIT");
  bool panelReference{};
  uint64_t serial{};
  // Render submissions and retained-output consumers can fail independently.
  std::atomic<bool> failed{false};
  std::future<VkPipeline> transparentWarmup;
  VkPipeline *transparentWarmupTarget{};
  std::chrono::steady_clock::time_point transparentWarmupStarted{};
  bool transparentWarmupFailed{};
  std::future<VkPipeline> transparentPreviewWarmup;
  VkPipeline *transparentPreviewWarmupTarget{};
  bool transparentPreviewWarmupFailed{};
  std::future<VkPipeline> surfaceWarmup;
  VkPipeline *surfaceWarmupTarget{};
  std::chrono::steady_clock::time_point surfaceWarmupStarted{};
  bool surfaceWarmupFailed{};

  ~Impl();
  void reserveInstances(Slot &slot, size_t count);
  void bindDiffuseInstanceTransforms(Slot &slot, size_t count);
  void bindDiffuseGeometry(Slot &slot);
  void bindSceneVertices(VkCommandBuffer cmd, VkBuffer instances, size_t count);
  void stageInstances(Slot &slot, InstanceView instances);
  bool packedInstancesEligible(InstanceView);
  void prepareFactorInstances(unsigned slot, InstanceView,
                             std::span<const InstanceTransformSource::ParentRange>,
                             std::span<const Draw> cpuDraws);
  void recordInstanceUploads(Slot &slot);
  // Requires this slot's fence/timeline completed; never waits. Diagnostics
  // belong to slot.serial, and retained output receipts survive slot reuse.
  void observePackedCompletion(Slot &slot);
  // Observe timestamps only after an existing fence/device-idle wait. These
  // calls never wait for the GPU and must precede slot/query or extent reuse.
  void readGpuTimings(uint32_t slot);
  void flushGpuTimings();
  uint32_t memoryType(uint32_t bits, VkMemoryPropertyFlags flags,
                      VkMemoryPropertyFlags preferred = 0);
  void destroy(Buffer &b);
  void destroy(Image &i);
  void buffer(Buffer &target, VkDeviceSize size, VkBufferUsageFlags usage,
              bool host, bool readback = false, bool external = false,
              VkMemoryPropertyFlags preferred = 0,
              VkExternalMemoryHandleTypeFlagBits externalType =
                  VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT);
  // Retained output owns this device independently of the renderer. Readback
  // uses Vulkan, including on machines with no CUDA driver or export support.
  void readColor(const Buffer &source, std::span<uint8_t> destination,
                 uint64_t completionValue);
  std::shared_ptr<DmaBufImage> createDmaBufImage(uint32_t w, uint32_t h);
  void recordDmaBufImage(VkCommandBuffer command, Buffer &source);
  VkResult submitQueue(const VkSubmitInfo &submit, VkFence fence,
                       VkQueue target = VK_NULL_HANDLE);
  VkResult waitQueueIdle();
  VkResult waitDeviceIdle();
  void destroyDepthTarget(DepthTarget &target);
  void recycleDepthTarget(DepthTarget target) noexcept;
  DepthTarget takeDepthTarget(uint32_t w, uint32_t h, uint32_t count);
  void readDepth(const Image &source, uint32_t w, uint32_t h, uint32_t layers,
                 std::span<float> destination);
  void image(Image &image, VkFormat format, VkImageUsageFlags usage,
             VkImageAspectFlags aspect, uint32_t imageWidth = 0,
             uint32_t imageHeight = 0, uint32_t mipLevels = 1,
             VkSampleCountFlagBits sampleCount = VK_SAMPLE_COUNT_1_BIT,
             uint32_t layers = 0, VkImageCreateFlags flags = 0);
  void multisampleTargets(Image &color, Image &depth);
  void init(uint32_t w, uint32_t h, bool validation, uint32_t sampleCount);
  void createVisibilityWorkPipelines(SceneMaterialPipelines &, bool importance);
  void createMultisampleSurfaceReceiverPipeline();
  static constexpr unsigned sharedAoPipelines = 1;
  static constexpr unsigned sharedClusterPipelines = 2;
  static constexpr unsigned sharedShadowPipelines = 4;
  void createPipelines(
      bool opacity, bool area = false, bool shadows = false,
      bool cached = false, VkSampleCountFlagBits depthSamples = {},
      bool environmentVisibility = false, bool environmentImportance = false,
      bool environmentSourceDepth = false, unsigned surfaceMode = 0,
      bool forwardOpaque = true, MaterialClass *material = nullptr,
      unsigned sharedStages = 0, bool sharedOnly = false, bool sky = false,
      VkPipeline *transparentTarget = nullptr, bool previewSurface = false,
      VkPipeline *surfaceTarget = nullptr, bool forwardTransparent = true,
      bool publicCaptureDepth = false, bool previewForward = false,
      DiffuseVertexInput diffuseVertexInput = DiffuseVertexInput::Preferred,
      bool regionalDraw = false);
  void createPipelines(
      SceneMaterialPipelines &target, bool opacity, bool area = false,
      bool shadows = false, bool cached = false,
      VkSampleCountFlagBits depthSamples = {},
      bool environmentVisibility = false, bool environmentImportance = false,
      bool environmentSourceDepth = false, unsigned surfaceMode = 0,
      bool forwardOpaque = true, MaterialClass *material = nullptr,
      unsigned sharedStages = 0, bool sharedOnly = false, bool sky = false,
      VkPipeline *transparentTarget = nullptr, bool previewSurface = false,
      VkPipeline *surfaceTarget = nullptr, bool forwardTransparent = true,
      bool publicCaptureDepth = false, bool previewForward = false,
      DiffuseVertexInput diffuseVertexInput = DiffuseVertexInput::Preferred,
      bool regionalDraw = false);
  void createPublicDepthPipeline(SceneMaterialPipelines &, bool opacity,
                                 MaterialClass *material = nullptr);
  void createDiffusePreparePipeline(MaterialClass &, bool opacity,
      DiffuseVertexInput = DiffuseVertexInput::Preferred);
  bool supportsRegionalPipelines();
  bool ensureRegionalMaterialPipeline(MaterialClass &, bool deferred, bool area,
                                      bool shadows, bool opacity);
  bool ensureRegionalSurfacePipelines(SceneMaterialPipelines &, bool area);
  bool ensureRegionalAoPipelines(SceneMaterialPipelines &);
  bool ensureMaterialAoPipeline(MaterialClass &, bool regional);
  void publishTransparentWarmup(bool wait);
  void publishTransparentPreviewWarmup(bool wait);
  void publishSurfaceWarmup(bool wait);
  void ensureSharedPipelines(SceneMaterialPipelines &, bool ao, bool clusters,
                             bool shadows, bool opacity);
  void disableVisibility();
  void prepareVisibility(uint32_t count);
  // Average light-index capacity per cluster cell, grown from observed totals.
  uint32_t clusterLightsPerCell = 64, sparseClusterBuilds{};
  void observeClusterTotal(Slot &slot);
  // Visible depth range for sun cascade fitting (visible_depth.cpp).
  VkDescriptorSetLayout visibleDepthLayout{};
  VkPipelineLayout visibleDepthPipelineLayout{};
  VkPipeline visibleDepthPipeline{};
  VkDescriptorPool visibleDepthPool{};
  double visibleFarDepth{-1}; // cluster depth units; negative: unknown
  // Bumped whenever a frame builds the software scene for its own work; a
  // slot whose build is older must rebuild before GI reads its scene.
  uint64_t softwareSceneRevision{1};
  bool visibleDepthEnabled() const;
  // OVR_SHADOW_SHARED_VIEWS=0: alternating views keep per-view sun cascades.
  bool sharedSunFitEnabled() const;
  void createVisibleDepth();
  void destroyVisibleDepth();
  void recordVisibleDepth(Slot &slot, const std::array<float, 16> &forwardInverse,
                          const detail::ClusterParams &clusters);
  void observeVisibleDepth(Slot &slot);
  // Edge-aware anti-aliasing of the final colour (edge_aa.cpp, H36).
  VkDescriptorSetLayout edgeAaLayout{};
  VkPipelineLayout edgeAaPipelineLayout{};
  VkPipeline edgeAaPipeline{};
  VkDescriptorPool edgeAaPool{};
  bool edgeAaEnabled() const;
  void createEdgeAa();
  void destroyEdgeAa();
  void recordEdgeAa(Slot &slot);
  VkDescriptorSetLayout shadowRangeLayout{};
  VkPipelineLayout shadowRangePipelineLayout{};
  VkPipeline shadowRangePipeline{};
  VkDescriptorPool shadowRangePool{};
  VkSampler shadowRangeSampler{};
  bool shadowRangesEnabled() const;
  bool shadowCellsEnabled() const;
  void createShadowRanges();
  void destroyShadowRanges();
  void queueShadowRanges(Slot &slot, const detail::ShadowPlan &shadows,
                         std::span<const uint32_t> views);
  void recordShadowRanges(Slot &slot, const detail::ShadowPlan &shadows);
  void prepareLightBuffers(Slot &slot, size_t clusters, bool authoredShadows);
  void aoTargets(Image &depth, Image &normal, Image &raw, Image &blur,
                 bool fullResolution);
  void ensureAoTargets(Slot &slot);
  void updateAoDescriptors(Slot &slot);
  void barrier(VkCommandBuffer cmd, VkImage image, VkImageAspectFlags aspect,
               VkImageLayout oldLayout, VkImageLayout newLayout,
               VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
               VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess,
               uint32_t firstMip = 0, uint32_t mipCount = 1,
               uint32_t layers = 1);
  std::shared_ptr<MaterialPrograms>
  buildMaterialPipelines(std::shared_ptr<MaterialPrograms> prepared,
                         const std::shared_ptr<std::atomic<bool>> &cancelled,
                         bool areaLights,
                         std::span<const uint8_t> blendingClasses = {});
  std::shared_ptr<MaterialPrograms>
      copyMaterialPrograms(std::span<const detail::MaterialProgramCode>);
  // Shared depth draw preparation and recording. Callers own synchronization,
  // writable buffers, and target lifetime: public snapshots retire dedicated
  // scratch; private environment captures retire their normal frame slot.
  struct CaptureBatch {
    uint32_t first{}, count{};
    bool opacity{}, cull{}, clockwise{};
    uint32_t materialClass{};
  };
  struct CapturePlan {
    std::vector<WorldBounds> bounds;
    std::vector<VkDrawIndexedIndirectCommand> commands;
    std::vector<CaptureBatch> batches;
    std::vector<std::array<size_t, 2>> layerBatches;
    bool indirect{};
  };
  CapturePlan
  prepareDepthCapture(const DepthCaptureRequest &request,
                      const detail::DepthCaptureScene &scene,
                      CaptureBuffers &scratch,
                      const std::shared_ptr<MaterialSnapshot> &materials = {});
  // The caller may interleave command generation with layer passes. Seed and
  // clear each layer once; later passes load depth produced by earlier pages.
  template <class RecordPasses>
  void recordCaptureTargetPasses(VkCommandBuffer cmd, DepthTarget &target,
                                 const DepthCaptureRequest &request,
                                 const DepthTarget *seed,
                                 std::span<const VkRect2D> regions,
                                 RecordPasses &&recordPasses) {
    const auto layers = uint32_t(request.viewProjections.size());
    if (layers > 256)
      throw std::logic_error("Depth capture exceeds the layer limit");
    if (!regions.empty() && (regions.size() != layers || !target.ready))
      throw std::logic_error("Partial depth capture requires a ready target "
                             "and one region per layer");
    if (seed) {
      if (seed->width != target.width || seed->height != target.height ||
          seed->count != layers)
        throw std::logic_error("Incompatible depth capture seed");
      barrier(cmd, seed->image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
              VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
              VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT, 0, 1,
              layers);
      barrier(cmd, target.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              target.ready ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                           : VK_IMAGE_LAYOUT_UNDEFINED,
              VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
              VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
              VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, 0,
              1, layers);
      std::array<VkImageCopy, 256> copies{};
      uint32_t count = 0;
      if (regions.empty()) {
        auto &copy = copies[count++];
        copy.srcSubresource =
            copy.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, layers};
        copy.extent = {target.width, target.height, 1};
      } else
        for (uint32_t layer = 0; layer < layers; ++layer) {
          const auto &region = regions[layer];
          if (!region.extent.width || !region.extent.height)
            continue;
          auto &copy = copies[count++];
          copy.srcSubresource =
              copy.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, layer, 1};
          copy.srcOffset =
              copy.dstOffset = {region.offset.x, region.offset.y, 0};
          copy.extent = {region.extent.width, region.extent.height, 1};
        }
      if (count)
        vkCmdCopyImage(
            cmd, seed->image.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
            target.image.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, count,
            copies.data());
      barrier(cmd, seed->image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT,
              VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT,
              0, 1, layers);
    }
    barrier(cmd, target.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            seed           ? VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL
            : target.ready ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                           : VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            seed || target.ready ? VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT
                                 : VK_PIPELINE_STAGE_2_NONE,
            seed || target.ready
                ? VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT
                : 0,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
            0, 1, layers);
    vkCmdSetDepthBias(cmd, 0, 0, 0);
    const VkViewport viewport{0,
                              float(request.height),
                              float(request.width),
                              -float(request.height),
                              0,
                              1};
    const VkRect2D area{{0, 0}, {request.width, request.height}};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &area);
    std::array<bool, 256> rendered{};
    const auto recordLayerPass = [&](uint32_t layer, auto &&recordLayer) {
      if (layer >= layers)
        throw std::logic_error("Depth capture layer is out of range");
      const auto renderArea = regions.empty() ? area : regions[layer];
      if (!renderArea.extent.width || !renderArea.extent.height)
        return;
      if (rendered[layer])
        barrier(cmd, target.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                0, 1, layers);
      vkCmdSetScissor(cmd, 0, 1, &renderArea);
      VkRenderingAttachmentInfo attachment{
          VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
      attachment.imageView = target.layers[layer];
      attachment.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
      attachment.loadOp = seed || rendered[layer] ? VK_ATTACHMENT_LOAD_OP_LOAD
                                                  : VK_ATTACHMENT_LOAD_OP_CLEAR;
      attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
      attachment.clearValue.depthStencil = {1, 0};
      VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
      rendering.renderArea = renderArea;
      rendering.layerCount = 1;
      rendering.pDepthAttachment = &attachment;
      vkCmdBeginRendering(cmd, &rendering);
      recordLayer(layer);
      vkCmdEndRendering(cmd);
      rendered[layer] = true;
    };
    recordPasses(recordLayerPass);
    barrier(cmd, target.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, 0, 1, layers);
  }
  template <class RecordLayer>
  void recordCaptureTarget(VkCommandBuffer cmd, DepthTarget &target,
                           const DepthCaptureRequest &request,
                           const DepthTarget *seed,
                           std::span<const VkRect2D> regions,
                           RecordLayer &&recordLayer) {
    recordCaptureTargetPasses(
        cmd, target, request, seed, regions, [&](const auto &recordLayerPass) {
          for (uint32_t layer = 0; layer < request.viewProjections.size();
               ++layer)
            recordLayerPass(layer, recordLayer);
        });
  }
  void
  recordDepthCapture(VkCommandBuffer cmd, DepthTarget &target,
                     const DepthCaptureRequest &request,
                     const detail::DepthCaptureScene &scene,
                     const CaptureBuffers &scratch, const CapturePlan &plan,
                     const DepthTarget *seed = nullptr,
                     std::span<const VkRect2D> regions = {},
                     const std::shared_ptr<MaterialSnapshot> &materials = {});

  // Private VulkanBackend::Impl members. Reuses this backend's allocation and
  // synchronization helpers; no graphics handles escape the backend boundary.
  struct FieldParameters {
    std::array<float, 4> origin{}, spacing{}, clips{}, captureMinimum{},
        captureMaximum{};
    std::array<std::array<float, 16>, 96> matrices{};
    std::array<std::array<float, 4>, 96> directions{};
    std::array<uint32_t, 4> probeCounts{};
  };
  // Per-submission dirty footprints are not part of capture/recipe identity.
  // Keep the immutable prefix shared with all existing environment shaders.
  struct FieldUpload {
    FieldParameters parameters;
    std::array<std::array<uint32_t, 4>, 96> regions{};
  };
  static_assert(sizeof(FieldUpload) == sizeof(FieldParameters) + 96 * 16);
  struct EnvironmentField {
    VkDescriptorSetLayout layout{};
    VkDescriptorPool pool{};
    std::array<VkDescriptorSet, 8> computeSets{};
    VkSampler sampler{};
    VkPipeline pipeline{}, samplingPipeline{};
    VkDescriptorSetLayout occlusionLayout{};
    VkPipelineLayout occlusionPipelineLayout{};
    VkDescriptorPool occlusionPool{};
    VkPipeline occlusionPipeline{};
    bool occlude = [] {
      const char *p = std::getenv("OVR_ENVIRONMENT_OCCLUSION");
      return !p || std::strcmp(p, "0") != 0;
    }();
    bool sampleCull = [] {
      const char *p = std::getenv("OVR_ENVIRONMENT_SAMPLE_CULL");
      if (!p || std::strcmp(p, "0") == 0)
        return false;
      if (std::strcmp(p, "1") == 0)
        return true;
      throw std::invalid_argument("OVR_ENVIRONMENT_SAMPLE_CULL must be 0 or 1");
    }();
    Buffer parameters, sampling;
    std::array<int, 2> samplingSources{-1, -1}, requestedSources{-1, -1};
    bool samplingActive{}, samplingAllocated{}, samplingReady{};
    Image placeholder, boundsPlaceholder, depthBounds;
    std::array<VkImageView, 8> mipViews{};
    uint32_t mipCount{}, resolution{};
    DepthTarget depth, sourceDepth, staticDepth, sourceStaticDepth;
    uint64_t staticRevision{};
    bool staticUpdated{};
    bool reuseStatic = [] {
      const char *value = std::getenv("OVR_ENVIRONMENT_STATIC_DEPTH");
      return !value || std::strcmp(value, "0") != 0;
    }();
    std::vector<detail::DepthCaptureScene::Item> sourceDraws, sourceStaticDraws,
        sourceDynamicDraws;
    // This experiment retains only depth, with the ordinary scene's static /
    // dynamic partition. Source CDFs and camera-dependent shading are
    // unchanged.
    bool reuseSourceStatic = [] {
      const char *value = std::getenv("OVR_ENVIRONMENT_SOURCE_STATIC_DEPTH");
      if (!value || std::strcmp(value, "0") == 0)
        return false;
      if (std::strcmp(value, "1") == 0)
        return true;
      throw std::invalid_argument(
          "OVR_ENVIRONMENT_SOURCE_STATIC_DEPTH must be 0 or 1");
    }();
    bool sourceReuseActive{}, sourceStaticRebuild{}, sourceStaticUpdated{};
    uint64_t sourceStaticRevision{};
    FieldParameters sourceStaticPrepared{};
    std::array<int, 2> sourceStaticSources{-1, -1};
    std::array<std::array<float, 4>, 3> sourceStaticRotation{};
    std::array<std::array<float, 4>, 3> sourceRotation{};
    uint64_t sourceRevision{};
    bool sourceReady{}, sourceRebuild{};
    FieldParameters prepared{}, staticPrepared{};
    uint64_t revision{};
    bool initialized{};
    bool captureAffine{};
    bool selective = [] {
      const char *value = std::getenv("OVR_ENVIRONMENT_CAPTURE_REGIONS");
      if (!value || std::strcmp(value, "0") == 0)
        return false;
      if (std::strcmp(value, "1") == 0)
        return true;
      throw std::invalid_argument(
          "OVR_ENVIRONMENT_CAPTURE_REGIONS must be 0 or 1");
    }();
  } environmentField;
  void destroyFieldHierarchy();
  void destroyEnvironmentField();
  void fieldDescriptors();
  void initEnvironmentField();
  DepthTarget makeEnvironmentDepth(uint32_t resolution, uint32_t layers,
                                   bool transfer = true);
  void prepareEnvironmentField(uint32_t resolution, uint32_t layers);
  // Conservative static-depth and sample-coverage rejection. Metadata and
  // indirect commands belong to the retired frame slot; no host readback or
  // wait.
  void initEnvironmentOcclusion();
  bool prepareEnvironmentOcclusion(Slot &slot,
                                   const DepthCaptureRequest &request,
                                   const detail::DepthCaptureScene &scene,
                                   const CapturePlan &plan);
  void recordEnvironmentOcclusion(Slot &slot);

  bool recordGpuEnvironmentCapture(Slot &slot,
                                   const FieldParameters &parameters,
                                   InstanceView instances,
                                   std::span<const Draw> draws,
                                   std::span<const VkRect2D> regions);
  void recordEnvironmentCaptureLegacy(Slot &slot,
                                      const FieldParameters &parameters,
                                      InstanceView instances,
                                      std::span<const Draw> draws,
                                      std::span<const VkRect2D> regions = {});
  void recordSoftwareEnvironmentCapture(Slot &slot,
                                        const FieldParameters &parameters,
                                        std::span<const VkRect2D> regions);
  void recordEnvironmentField(Slot &slot, const FieldParameters &parameters,
                              InstanceView instances,
                              std::span<const Draw> draws,
                              std::span<const VkRect2D> regions = {},
                              bool software = false);

  void prepareEnvironmentSampling(const Lighting &lighting,
                                  const FieldParameters &parameters,
                                  bool fieldRefresh,
                                  InstanceView instances,
                                  std::span<const Draw> draws);
  void recordEnvironmentSampling(VkCommandBuffer cmd,
                                 VkDescriptorSet lightingSet,
                                 VkDescriptorSet fieldSet);

  void recordEnvironmentSourceDepth(VkCommandBuffer cmd,
                                    VkBuffer instanceBuffer, size_t instanceCount);

  // Exact GPU capture comparison for runtime result reuse and optional
  // diagnostics. Uses private backend resources; host readback never controls
  // rendering.
  struct EnvironmentCaptureChanges {
    bool profileRequested = [] {
      const char *value = std::getenv("OVR_PROFILE_ENVIRONMENT_CHANGES");
      if (!value || std::strcmp(value, "0") == 0)
        return false;
      if (std::strcmp(value, "1") == 0)
        return true;
      throw std::invalid_argument(
          "OVR_PROFILE_ENVIRONMENT_CHANGES must be 0 or 1");
    }();
    VkDescriptorSetLayout descriptorLayout{};
    VkPipelineLayout pipelineLayout{};
    VkPipeline pipeline{};
    VkDescriptorPool pool{};
    std::array<VkDescriptorSet, frameCount> sets{};
    Buffer snapshot;
    std::array<Buffer, frameCount> counts{}, readback{};
    std::array<std::array<uint32_t, 8>, frameCount> parameters{};
    std::array<bool, frameCount> active{}, report{};
    std::array<std::array<VkImageView, 2>, frameCount> boundImages{};
    std::array<VkBuffer, frameCount> boundSnapshots{};
    VkDeviceSize snapshotBytes{};
    bool initialized{}, candidate{};
  } environmentCaptureChanges;
  void destroyEnvironmentCaptureChanges();
  void prepareEnvironmentCaptureChanges(unsigned slot);
  void captureChangesReady(VkCommandBuffer command, unsigned slot);
  void recordEnvironmentCaptureChanges(VkCommandBuffer command, unsigned slot,
                                       bool capturesUpdated);

  void resolveOutput(Slot &slot, uint32_t index, bool depthOnly, bool color,
                     bool gpu, bool depth, bool motion, bool releaseGpu = true,
                     bool lineOutput = false);

  // Both authoring queries and frame-owned outlines use identical coverage.
  void
  prepareSelectionPrograms(const std::shared_ptr<MaterialSnapshot> &materials);
  // Frame-owned masks and composition resources; slot retirement precedes
  // updates.
  bool validateOutlines(const SelectionOutlines &settings, size_t instances,
                        bool depthOnly);
  void destroyOutlines(OutlineResources &o);
  void prepareOutlines(Slot &slot, bool capture, bool gpu);
  // The projection interval encloses every vertex in the draw's authored
  // bounds, including non-affine instance transforms. An unknown/nonpositive
  // clip-W interval returns no bound, so the caller retains the full-scene
  // draw.
  std::optional<VkRect2D> selectionBounds(const Draw &draw,
                                          const std::array<float, 16> &transform,
                                          const std::array<float, 16> &camera,
                                          uint32_t width,
                                          uint32_t height) const;
  static bool selectionOverlaps(VkRect2D a, VkRect2D b);
  void recordOutlines(Slot &slot, const FrameRequest &request,
                      InstanceView instances,
                      std::span<const Draw> draws, bool capture, bool gpu,
                      VkQueryPool profileQueries, uint32_t profileRasterQuery);

  // Slot retirement precedes writes; no per-line CPU projection or
  // tessellation.
  bool validateDebugLines(std::span<const DebugLine> lines, bool depthOnly);
  void destroyDebugLines(DebugLineResources &lines);
  void prepareDebugLines(Slot &slot, std::span<const DebugLine> lines);
  void recordDebugLines(Slot &slot, const FrameRequest &request,
                        std::span<const Draw> draws, bool wireframeActive,
                        bool meshEdgesActive, bool fullResolution);
  bool validateWireframe(const Wireframe &settings, size_t instances,
                         bool depthOnly);
  void prepareWireframe(Slot &slot, size_t instances,
                        DebugLineResources *edges = nullptr);
  bool validateMeshEdges(const MeshEdges &overlay, size_t instanceCount,
                         bool depthOnly);
  void prepareMeshEdges(Slot &slot, const MeshEdges &overlay,
                        InstanceView instances, unsigned index);
};
} // namespace ovr
