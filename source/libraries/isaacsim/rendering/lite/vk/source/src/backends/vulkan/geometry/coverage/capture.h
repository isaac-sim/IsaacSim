// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "layer_prepare.h"

namespace ovr::detail {
// Bounded, prototype-local triangle capture for the coverage cache. Uses the
// ordinary source geometry and material descriptors, without instance transforms
// or CPU job readback. Unsupported material models retain source rendering.
class CoverageCapture {
public:
  enum class Output { Depth, DiffuseSurface };
  struct SurfaceTarget { VkImageView albedo{}, normal{}; };
  struct alignas(16) Prototype {
    std::array<float, 4> minimum{}, maximum{};
    // Geometry revision, material revision, admitted (opaque/cutout), reserved.
    std::array<uint32_t, 4> revision{};
    // First index, index count, representative material instance, cull/winding.
    std::array<uint32_t, 4> draw{};
  };
  struct alignas(16) View {
    std::array<float, 16> matrix{};
    std::array<uint32_t, 4> info{};
    VkDrawIndirectCommand clear{};
    VkDrawIndexedIndirectCommand draw{};
    uint32_t reserved[3]{};
  };
  static_assert(sizeof(Prototype) == 64 && sizeof(View) == 128);
  enum Binding { Prototypes, Directions, Jobs, Entries, Views, Status, BindingCount };
  struct Limits {
    uint32_t budget{}, slots{}, prototypes{}, directions{}, instances{}, indices{};
  };
  struct Geometry {
    VkBuffer vertices{}, indices{};
    VkDeviceSize positionOffset{}, attributeOffset{}, indexOffset{};
  };
  static std::array<VkDeviceSize, BindingCount> bufferBytes(Limits);
  CoverageCapture(VkPhysicalDevice, VkDevice, VkPipelineCache,
                  VkDescriptorSetLayout materials, bool splitVertices, bool commonMaterials,
                  Output = Output::Depth);
  ~CoverageCapture();
  CoverageCapture(const CoverageCapture&) = delete;
  // Retired descriptor slots only. Prototypes identify geometry AND material
  // binding; distinct bindings must never share a prototype ID. A changed view
  // direction table requires a cache reset. Source indices/vertices are validated
  // at geometry publication; GPU admission checks ranges, bounds and revisions.
  // Instances is the renderer's exact packed instance-buffer descriptor range.
  // Targets: budget separate layer views into a 512² D32 array, GENERAL layout.
  // Caller owns allocation, image initialization/layout and queue retirement.
  // DiffuseSurface additionally writes linear base color (vertex color/tint
  // included) and capture-facing prototype-local geometric normals to two
  // RGBA16F attachments per job. They are valid only where captured depth < 1;
  // w marks representability before attachment conversion; layer preparation
  // rejects the whole capture if any winning sample has w != 1. Empty pixels
  // need no color clear. No lighting or instance transform is baked.
  void prepare(unsigned frame, const std::array<VkDescriptorBufferInfo, BindingCount>&,
               VkDescriptorBufferInfo instances, VkDescriptorSet materials,
               Geometry, std::span<const VkImageView> targets, Limits,
               std::span<const SurfaceTarget> surfaces = {});
  // Inside cache acquire/resolve on the graphics queue, before layer preparation.
  // Indirect clears/draws are zero on warm hits. Status becomes Success only after
  // raster completion, independently of the subsequent image preparation status.
  void record(VkCommandBuffer, unsigned frame);
private:
  struct Frame {
    std::array<VkDescriptorBufferInfo, BindingCount> buffers{};
    VkDescriptorSet materials{};
    Geometry geometry{};
    std::array<VkImageView, CoverageViewCache::maxBudget> targets{};
    std::array<SurfaceTarget, CoverageViewCache::maxBudget> surfaces{};
    Limits limits{};
    bool ready{};
  };
  VkDevice device_{};
  bool split_{};
  Output output_{};
  VkDescriptorSetLayout rasterDescriptors_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  VkPipeline clear_{}, raster_{};
  std::array<VkDescriptorSet, 3> sets_{};
  std::array<Frame, 3> frames_{};
  std::unique_ptr<ComputeProgram> program_;
  void destroy();
};
} // namespace ovr::detail
