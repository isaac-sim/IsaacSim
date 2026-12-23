// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "adaptive_shading.h"
#include "camera_work.h"
#include "camera_occlusion.h"
#include <charconv>
#include "capture_work.h"
#include "core/frustum_bounds.h"
#include "core/wall_profile.h"
#include "debug_lines.h"
#include "deferred_diffuse.h"
#include "diagnostics/surface_groups.h"
#include "diffuse_receiver_resolve.h"
#include "diffuse_visibility_pass.h"
#include "direct_lighting.h"
#include "edge_compact.h"
#include "environment_capture_regions.h"
#include "environment_depth_moments.h"
#include "environment_probe_grid.h"
#include "filterable_area_shadows.h"
#include "hdr_display.h"
#include "dome_background.h"
#include "hdr_scene_color.h"
#include "material_storage.h"
#include "pipeline_cache.h"
#include "pipeline_statistics.h"
#include "ray_scene.h"
#include "renderer.h"
#include "screen_reflections.h"
#include "selection_outline.h"
#include "selection_query.h"
#include "shaders/environment_sampling_layout.h"
#include "shaders/shadow_reuse_layout.h"
#include "shaders/shadow_tile_layout.h"
#include "shaders/visibility_work.h"
#include "shadow_reuse_audit.h"
#include "shadow_tile_work.h"
#include "sky_visibility.h"
#include "software_depth_capture.h"
#include "software_scene.h"
#include "spatial_resolve.h"
#include "surface_history.h"
#include "surface_visibility.h"
#include "materials/coverage.h"
#include "visibility_buffer.h"
#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <ovr/detail/ao_frame.h>
#include <ovr/detail/area_shadows.h>
#include <ovr/detail/camera_depth.h>
#include <ovr/detail/cluster.h>
#include <ovr/detail/depth_capture.h>
#include <ovr/detail/draw_order.h>
#include <ovr/detail/environment_probe_layout.h>
#include <ovr/detail/filterable_area_shadows.h>
#include <ovr/detail/gi_visibility_reuse.h>
#include <ovr/detail/indirect_lighting.h>
#include <ovr/detail/lighting_tables.h>
#include <ovr/detail/lighting_validation.h>
#include <ovr/detail/motion_state.h>
#include <ovr/detail/record_updates.h>
#include <ovr/detail/render_effects.h>
#include <ovr/detail/render_extent.h>
#include <ovr/detail/selection.h>
#include <ovr/detail/shadow_atlas.h>
#include <ovr/detail/shadow_view_state.h>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vulkan/vulkan.h>

namespace ovr::detail { class MaterialDependencies; }
namespace ovr {
namespace vulkan {
constexpr uint32_t descriptorRoom(uint32_t limit, uint32_t reserved) {
  return limit > reserved ? limit - reserved : 0;
}
static_assert(descriptorRoom(8, 10) == 0 && descriptorRoom(10, 10) == 0 &&
              descriptorRoom(11, 10) == 1);
struct VulkanError : std::runtime_error {
  VkResult result;
  explicit VulkanError(VkResult r)
      : std::runtime_error("Vulkan error " + std::to_string(r)), result(r) {}
};
inline void check(VkResult r) {
  if (r != VK_SUCCESS)
    throw VulkanError(r);
}
// One export per allocation, shared when a retained color buffer moves through
// the output pool. Consumers receive independently owned descriptors.
struct DmaBufExport {
  std::mutex mutex;
  int fd{-1};
  ~DmaBufExport();
  int duplicate(VkDevice device, VkDeviceMemory memory);
};
// A presentation image travels with the retained output allocation. Its device
// is owned by the frame lease / renderer, not by this pooled resource.
struct DmaBufImage {
  VkDevice device{};
  VkImage image{};
  VkDeviceMemory memory{};
  VkDeviceSize allocationBytes{};
  uint64_t modifier{};
  uint32_t rowPitch{};
  bool externalOwner{};
  DmaBufExport descriptor;
  ~DmaBufImage();
};
struct Buffer {
  VkBuffer handle{};
  VkDeviceMemory memory{};
  void *mapped{};
  VkDeviceSize allocationBytes{};
  uint32_t memoryTypeIndex{};
  VkMemoryPropertyFlags memoryFlags{};
  VkExternalMemoryHandleTypeFlagBits externalType{};
  std::shared_ptr<void> externalMapping;
  std::shared_ptr<DmaBufExport> dmaBufExport;
  std::shared_ptr<DmaBufImage> dmaBufImage;
  bool externalBuffer() const { return externalType != 0 && !dmaBufImage; }
};
struct Image {
  VkImage handle{};
  VkDeviceMemory memory{};
  VkImageView view{};
  VkDeviceSize allocationBytes{};
};
struct TextureMemoryBlock {
  VkDevice device{};
  VkDeviceMemory memory{};
  VkDeviceSize used{};
  uint32_t memoryType{};
  TextureMemoryBlock() = default;
  TextureMemoryBlock(const TextureMemoryBlock &) = delete;
  TextureMemoryBlock &operator=(const TextureMemoryBlock &) = delete;
  ~TextureMemoryBlock() {
    if (memory)
      vkFreeMemory(device, memory, nullptr);
  }
};
struct ImageCreationTimings {
  double createMs{}, requirementsMs{}, allocateMs{}, bindMs{}, viewMs{};
};
struct OwnedTextureImage {
  VkDevice device{};
  Image image;
  // The block outlives every image bound to it, including images reused by a
  // later texture table. The image itself owns dedicated allocations only.
  std::shared_ptr<TextureMemoryBlock> block;
  explicit OwnedTextureImage(VkDevice value) : device(value) {}
  ~OwnedTextureImage() {
    if (image.view)
      vkDestroyImageView(device, image.view, nullptr);
    if (image.handle)
      vkDestroyImage(device, image.handle, nullptr);
    if (image.memory)
      vkFreeMemory(device, image.memory, nullptr);
  }
};
struct TextureShape {
  uint32_t width{}, height{};
  TextureFormat format{};
  bool srgb{};
  size_t mipBytes{};
  bool operator==(const TextureShape &) const = default;
};
struct TextureResources {
  VkDevice device{};
  std::vector<std::shared_ptr<OwnedTextureImage>> images;
  std::vector<TextureShape> shapes;
  std::vector<bool> srgb;
  VkDescriptorPool pool{};
  VkDescriptorSet set{};
  explicit TextureResources(VkDevice value) : device(value) {}
  ~TextureResources() {
    if (pool)
      vkDestroyDescriptorPool(device, pool, nullptr);
  }
};
enum class DiffuseVertexInput { Preferred, Matrix, Attributes };
struct MaterialClass {
  bool standardMeshVertex{};
  bool diffusePrepareCanSkipOpacity{};
  bool diffusePrepareUsesInstancePulling{};
  bool diffusePrepareUsesGeometryPulling{};
  bool diffusePrepareOpaqueDisabled{}; // Render-thread, generation-local allocation fallback.
  bool regionalPipelineDisabled{}; // Optional packed vertex input, generation-local failure.
  std::vector<uint32_t> vertex, fragment, selectionVertex, selectionFragment,
      depthVertex, depthFragment, rasterCaptureFragment, diffusePrepareFragment,
      diffusePrepareVertex, diffusePrepareGeometryVertex,
      surfaceIdVertex, surfaceIdFragment, surfaceResolveVertex,
      surfaceResolveFragment, surfaceResolveMsaaFragment,
      surfaceResolveMsaaCachedFragment, surfaceIdGpuVertex, shadowVertex,
      shadowCaptureVertex, shadowCaptureFragment;
  std::vector<uint32_t> aoVertex, aoFragment;
  VkPipeline aoPrepass{}, aoRegionalPrepass{};
  VkPipeline diffusePrepare{}, diffusePrepareOpaque{}, selection{}, depth{}, captureDepth{},
      surfaceId{}, surfaceIdGpu{}, shadow{}, reverseShadow{};
  // Ordinary vertex fallback is created only if a submitted instance table
  // exceeds the optional pulled-matrix descriptor range.
  VkPipeline diffusePrepareLegacy{}, diffusePrepareOpaqueLegacy{};
  // Geometry can exceed the storage range while the matrix prefix still fits.
  VkPipeline diffusePrepareMatrix{}, diffusePrepareOpaqueMatrix{};
  VkPipeline diffusePrepareRegional{}, diffusePrepareOpaqueRegional{};
  std::array<VkPipeline, 4> regionalVariants{};
  std::unique_ptr<detail::CaptureWork::MaterialGraphics> shadowWork;
  std::array<VkPipeline, 32> surfaceResolve{};
  struct Pipelines {
    VkPipeline opaque{}, transparent{};
  };
  std::array<Pipelines, 4> variants{};
};
struct MaterialPrograms {
  VkDevice device{};
  std::vector<MaterialClass> classes;
  uint32_t classCount{};
  bool rasterLit{};
  bool cameraDepthSupported{true}, cameraDepthReady{};
  bool aoSupported{true}, aoUnsupportedReported{};
  explicit MaterialPrograms(VkDevice value) : device(value) {}
  ~MaterialPrograms() {
    for (auto &program : classes) {
      if (program.aoPrepass)
        vkDestroyPipeline(device, program.aoPrepass, nullptr);
      if (program.aoRegionalPrepass)
        vkDestroyPipeline(device, program.aoRegionalPrepass, nullptr);
      if (program.diffusePrepare)
        vkDestroyPipeline(device, program.diffusePrepare, nullptr);
      if (program.diffusePrepareOpaque)
        vkDestroyPipeline(device, program.diffusePrepareOpaque, nullptr);
      if (program.diffusePrepareLegacy)
        vkDestroyPipeline(device, program.diffusePrepareLegacy, nullptr);
      if (program.diffusePrepareOpaqueLegacy)
        vkDestroyPipeline(device, program.diffusePrepareOpaqueLegacy, nullptr);
      if (program.diffusePrepareMatrix)
        vkDestroyPipeline(device, program.diffusePrepareMatrix, nullptr);
      if (program.diffusePrepareOpaqueMatrix)
        vkDestroyPipeline(device, program.diffusePrepareOpaqueMatrix, nullptr);
      for (auto handle : program.regionalVariants)
        if (handle) vkDestroyPipeline(device, handle, nullptr);
      if (program.diffusePrepareRegional)
        vkDestroyPipeline(device, program.diffusePrepareRegional, nullptr);
      if (program.diffusePrepareOpaqueRegional)
        vkDestroyPipeline(device, program.diffusePrepareOpaqueRegional, nullptr);
      if (program.selection)
        vkDestroyPipeline(device, program.selection, nullptr);
      if (program.depth)
        vkDestroyPipeline(device, program.depth, nullptr);
      if (program.captureDepth)
        vkDestroyPipeline(device, program.captureDepth, nullptr);
      if (program.surfaceId)
        vkDestroyPipeline(device, program.surfaceId, nullptr);
      if (program.surfaceIdGpu)
        vkDestroyPipeline(device, program.surfaceIdGpu, nullptr);
      if (program.shadow)
        vkDestroyPipeline(device, program.shadow, nullptr);
      if (program.reverseShadow)
        vkDestroyPipeline(device, program.reverseShadow, nullptr);
      for (auto pipeline : program.surfaceResolve)
        if (pipeline)
          vkDestroyPipeline(device, pipeline, nullptr);
      for (auto &variant : program.variants) {
        if (variant.opaque)
          vkDestroyPipeline(device, variant.opaque, nullptr);
        if (variant.transparent)
          vkDestroyPipeline(device, variant.transparent, nullptr);
      }
    }
  }
};
struct MaterialSnapshot {
  VkDevice device{};
  std::shared_ptr<MaterialPrograms> programs;
  std::shared_ptr<TextureResources> textures;
  std::unique_ptr<detail::MaterialStorage> storage;
  std::vector<uint32_t> classes;
  std::vector<uint8_t> blending;
  // Immutable publication metadata, independent of transparency classification.
  std::vector<uint8_t> coverage;
  // Reachable common-record and immutable image identities for retained
  // geometry captures. Generated/custom records intentionally have no entry.
  std::shared_ptr<const detail::MaterialDependencies> dependencies;
  VkDescriptorPool pool{};
  VkDescriptorSet set{};
  bool common{};
  explicit MaterialSnapshot(VkDevice value) : device(value) {}
  ~MaterialSnapshot() {
    if (pool)
      vkDestroyDescriptorPool(device, pool, nullptr);
  }
};
inline constexpr uint32_t frameCount = 3;
inline constexpr VkShaderStageFlags graphicsPushStages =
    VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
using detail::bounded;
inline bool instanceNeedsOpacity(const Instance &instance,
                                const std::shared_ptr<MaterialSnapshot> &materials,
                                uint32_t index) {
  const bool program = materials &&
      (!materials->common ||
       (index < materials->blending.size() && materials->blending[index]));
  return detail::needsMaterialCoverage(instance, program);
}
using detail::Frustum;
using detail::WorldBounds;
struct FrameLighting {
  Lighting lighting;
  std::array<float, 16> viewProjection{}, inverseViewProjection{};
};
inline std::array<float, 16> inverse(const std::array<float, 16> &matrix) {
  double a[4][8]{};
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col)
      a[row][col] = matrix[col * 4 + row];
    a[row][4 + row] = 1;
  }
  for (int col = 0; col < 4; ++col) {
    int pivot = col;
    for (int row = col + 1; row < 4; ++row)
      if (std::abs(a[row][col]) > std::abs(a[pivot][col]))
        pivot = row;
    if (!std::isfinite(a[pivot][col]) || std::abs(a[pivot][col]) < 1e-30)
      throw std::invalid_argument("AO requires an invertible camera matrix");
    for (int j = 0; j < 8; ++j)
      std::swap(a[col][j], a[pivot][j]);
    double divisor = a[col][col];
    for (int j = 0; j < 8; ++j)
      a[col][j] /= divisor;
    for (int row = 0; row < 4; ++row)
      if (row != col) {
        double scale = a[row][col];
        for (int j = 0; j < 8; ++j)
          a[row][j] -= scale * a[col][j];
      }
  }
  std::array<float, 16> result;
  for (int row = 0; row < 4; ++row)
    for (int col = 0; col < 4; ++col) {
      result[col * 4 + row] = float(a[row][col + 4]);
      if (!std::isfinite(result[col * 4 + row]))
        throw std::invalid_argument("AO camera inverse is not finite");
    }
  return result;
}
} // namespace vulkan
using namespace vulkan;
struct DepthTarget {
  Image image;
  std::vector<VkImageView> layers;
  uint32_t width{}, height{}, count{};
  bool ready{};
};
struct VulkanDepthStorage final : DepthStorage {
  DepthTarget target;
  std::function<void(std::span<float>)> readback;
  void copyToHost(std::span<float> destination) const override {
    readback(destination);
  }
};
struct VulkanColorStorage final : ColorStorage, OpaqueFdColor, DmaBufColor {
  VulkanColorStorage *retiredNext{};
  mutable std::atomic<bool> completed{false};
  std::function<bool(uint64_t)> completion;
  bool wait(uint64_t timeoutNs) const override {
    if (completed.load(std::memory_order_acquire))
      return true;
    if (completion && !completion(timeoutNs))
      return false;
    completed.store(true, std::memory_order_release);
    return true;
  }
  void copyToHost(std::span<uint8_t> destination) const override {
    if (destination.size() != pixelBytes)
      throw std::invalid_argument("Retained color size mismatch");
    if (!wait(UINT64_MAX))
      throw std::runtime_error("Retained color did not complete");
    readback(buffer, destination);
  }
  ExportedColor exportMemory() const override;
  ExportedDmaBuf exportDmaBuf() const override;
  ExportedDmaBuf exportDmaBufDeferred() const override;
  void abandonDmaBuf() override {
    abandoned.store(true, std::memory_order_release);
  }
  std::shared_ptr<void> cachedExternalMapping() const override;
  void cacheExternalMapping(std::shared_ptr<void>) override;
  Buffer buffer;
  VkDevice device{};
  uint64_t pixelBytes{};
  uint32_t width{}, height{};
  bool exportable{};
  std::atomic<bool> abandoned{false};
  std::function<void(const Buffer &, std::span<uint8_t>)> readback;
  std::array<uint8_t, 16> deviceUUID{};
};

} // namespace ovr
