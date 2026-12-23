// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "view_cache.h"
#include <memory>
#include <span>

namespace ovr::detail {
// Exact four-layer coverage preparation. Consumes scheduler jobs and a 512²
// forward-depth capture per job, writes a resident suffix of the 128² mip chain.
// This is a geometry representation component, not a second material system.
class CoverageLayerPreparation {
public:
  static constexpr uint32_t captureSide = 512, side = 128, levels = 8;
  static constexpr uint32_t statisticWords = 3888, countTexels = 21845;
  struct alignas(16) Capture {
    CoverageViewCache::Key key;
    uint32_t generation{}, state{}, reserved[2]{};
  };
  struct alignas(16) Metadata {
    CoverageViewCache::Key key;
    uint32_t generation{}, total{}, flags{}, reserved{};
    std::array<float, 4> means{};
    std::array<uint32_t, 4> populations{};
  };
  enum PayloadFlag : uint32_t { DiffuseSurface = 1u };
  static_assert(sizeof(Capture) == 32 && sizeof(Metadata) == 64);
  enum Binding { Statistics, Counts, Jobs, Entries, Completions, PayloadMetadata,
                 CaptureStatus, BindingCount };
  struct Limits { uint32_t budget{}, slots{}, firstMip{}; };
  struct Surface {
    VkDescriptorBufferInfo sums{};
    VkDescriptorImageInfo albedo{}, normals{};
    // RGBA16UI storage views of mutable RGBA16F arrays, four layers per slot.
    // Store raw coverage-weighted color/normal moments, never divided values.
    // All capture/target images and scratch buffers must be disjoint. Surface
    // slots are additionally limited to maxImageArrayLayers / 4. At consumption,
    // filter moments first; divide color by coverage and normalize transformed
    // normals only afterward. This is a Fast Diffuse payload, not a full BSDF.
    std::span<const VkImageView> albedoTargets, normalTargets;
    // Material moments may retain a coarser suffix than coverage. Fine float32
    // sums still feed those mips; coverage/depth partitioning is unchanged.
    uint32_t omittedFineMips{};
  };
  static std::array<VkDeviceSize, BindingCount> bufferBytes(Limits);
  static VkDeviceSize surfaceBytes(Limits);
  CoverageLayerPreparation(VkPhysicalDevice, VkDevice, VkPipelineCache = VK_NULL_HANDLE,
                          bool diffuseSurface = false);
  ~CoverageLayerPreparation();
  CoverageLayerPreparation(const CoverageLayerPreparation&) = delete;
  // Retired descriptor slots only. Buffers are STORAGE and disjoint.
  // Work is the scheduler's INDIRECT scratch range.
  // CaptureStatus holds Capture records, independently of Completions. Success
  // with a matching key/generation permits reading that job's image layer.
  // Capture is a sampled 512² float/depth array with at least budget layers.
  // Targets are levels-firstMip RGBA16UI views of a mutable RGBA16F image,
  // (128 >> firstMip)² down to 1² with slots layers. Exact capture statistics and
  // integer mip sums are unchanged; omitted fine mips need no image storage.
  // The caller admits only footprints qualified for the retained resolution.
  // Float sampling views retain normal filtering;
  // integer storage preserves packed half bits without a second conversion.
  // Caller owns images, layouts, slot retirement and initialization/reset.
  void prepare(unsigned frame,
               const std::array<VkDescriptorBufferInfo, BindingCount>&,
               VkDescriptorBufferInfo work, VkDescriptorImageInfo capture,
               std::span<const VkImageView> targets, Limits, const Surface* = nullptr);
  // Record inside the matching cache acquire/resolve transaction on one queue.
  // Jobs/entries/capture status are immutable during preparation. Target views
  // remain GENERAL; capture remains in its supplied readable layout. All work
  // counts come from the scheduler. Completions are initially Pending.
  void record(VkCommandBuffer, unsigned frame);
private:
  struct Push { uint32_t budget, slots, size, first, previous, residentSide, surfaceSide; };
  struct Frame {
    std::array<VkDescriptorBufferInfo, BindingCount> buffers{};
    VkDescriptorBufferInfo work{};
    Limits limits{};
    uint32_t surfaceMipOffset{};
    bool ready{};
  };
  VkDevice device_{};
  bool surface_{};
  uint32_t maxSurfaceSlots_{};
  VkDescriptorSetLayout images_{};
  VkDescriptorPool pool_{};
  std::array<std::array<VkDescriptorSet, levels>, 3> sets_{};
  std::unique_ptr<ComputeProgram> program_;
  std::array<Frame, 3> frames_{};
  void destroy();
  void dispatch(VkCommandBuffer, unsigned frame, uint32_t phase,
                uint32_t size, uint32_t first, uint32_t previous,
                uint32_t mip, CoverageViewCache::Dispatch);
};
} // namespace ovr::detail
