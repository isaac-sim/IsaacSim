// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vulkan/vulkan.h>

namespace ovr::detail {
struct CommonMaterialDependencies;
// Immutable GPU records for material_program.glsl. Source spans are consumed
// during construction; the translated program owns expression-specific
// validity. Structural/range validation happens before any allocation. Image
// ownership remains with the submitting scene/frame owner.
class MaterialStorage {
public:
  struct Data {
    std::span<const std::byte> arguments, resources;
    std::span<const uint32_t> instanceArguments;
    std::span<const uint32_t> instanceClasses;
    std::span<const std::array<uint32_t, 2>> imageExtents;
    std::span<const std::array<float, 4>> uvTransforms;
    // Common records use instanceClasses as the fixed material kind from
    // material_record_layout.h. Fallback instances need no argument record.
    bool commonRecords{};
  };
  // Optional reachable-record metadata is emitted by the same validation walk.
  // The output is for common records only; it never reads GPU memory.
  MaterialStorage(VkPhysicalDevice, VkDevice, const Data &,
                  CommonMaterialDependencies* = nullptr);
  ~MaterialStorage();
  MaterialStorage(const MaterialStorage &) = delete;
  MaterialStorage &operator=(const MaterialStorage &) = delete;
  // Bindings 0,1,2 in the existing texture/material descriptor set. Descriptor
  // ranges are nonzero even for an empty scene. All reside in device-local
  // memory.
  const std::array<VkDescriptorBufferInfo, 3> &bindings() const {
    return bindings_;
  }
  // Single-SSBO view for ordinary graphics and compute consumers. Legacy
  // program sections may individually fit a device whose whole-arena range
  // does not; that case has no packed view. Common records require this view
  // and reject an oversized combined arena before allocating GPU memory.
  std::optional<VkDescriptorBufferInfo> arenaBinding() const {
    return arenaBinding_;
  }
  size_t instanceCount() const { return instanceCount_; }
  VkDeviceSize residentBytes() const { return resident_.bytes; }
  VkDeviceSize stagingBytes() const { return staging_.bytes; }
  bool uploadPending() const { return !submitted_; }
  // The submission owner serializes these calls on a queue supporting both
  // graphics and compute.
  // Record one unsubmitted upload attempt at a time. Recording does not mutate
  // state: discard an abandoned command buffer before retrying its upload.
  // Call submitted() only after successful queue submission. Later reads must
  // be on that queue or use the owner's explicit inter-queue synchronization.
  void recordUpload(VkCommandBuffer) const;
  void submitted() noexcept { submitted_ = true; }
  // Only after the upload's submission has completed. Releases staging storage,
  // not resident records. Keep this object until every referencing frame
  // retires.
  void retireUpload();

private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    VkDeviceSize bytes{};
  };
  VkDevice device_{};
  Buffer resident_, staging_;
  std::array<VkDescriptorBufferInfo, 3> bindings_{};
  std::optional<VkDescriptorBufferInfo> arenaBinding_;
  size_t instanceCount_{};
  VkDeviceSize residentBytes_{};
  bool submitted_{};
  void destroy(Buffer &) noexcept;
};
} // namespace ovr::detail
