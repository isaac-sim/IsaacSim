// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <ovr/debug_lines.h>
#include <ovr/scene.h>
#include <vulkan/vulkan.h>
namespace ovr::detail {
struct alignas(16) DebugLineRecord {
  std::array<float, 4> startWidth, endBias, color;
  std::array<uint32_t, 4> control;
};
static_assert(sizeof(DebugLineRecord) == 64);
// Records into an existing command buffer; owns no submissions or frame data.
class CameraWork;
class DebugLines {
public:
  explicit DebugLines(VkDevice, bool wireframe = false);
  ~DebugLines();
  DebugLines(const DebugLines &) = delete;
  DebugLines &operator=(const DebugLines &) = delete;
  VkDescriptorSetLayout layout() const { return setLayout_; }
  void record(VkCommandBuffer, VkDescriptorSet, VkImageView color,
              VkExtent2D renderExtent, VkExtent2D outputExtent,
              const std::array<float, 16> &viewProjection,
              uint32_t count) const;

  void recordWireframe(VkCommandBuffer, VkDescriptorSet, VkImageView,
                       VkExtent2D renderExtent, VkExtent2D outputExtent,
                       const std::array<float, 16> &, std::span<const Draw>,
                       const Wireframe &, uint32_t vertexStride,
                       uint32_t instanceStride, const CameraWork* work = nullptr, unsigned slot = 0,
                       float edgeMode = 0, float creaseCosine = 1) const;

private:
  void begin(VkCommandBuffer, VkDescriptorSet, VkImageView, VkExtent2D) const;
  void destroy();
  bool wireframe_{};
  VkDevice device_{};
  VkDescriptorSetLayout setLayout_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
};
} // namespace ovr::detail
