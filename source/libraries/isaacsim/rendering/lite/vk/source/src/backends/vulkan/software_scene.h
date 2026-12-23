// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <memory>
#include <ovr/scene.h>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Private portable finite-connection generator. Geometry bounds, spatial
// ordering and instance refit consume the renderer's ordinary GPU buffers.
// prepare() requires a retired slot; reset() requires all slots retired.
class SoftwareScene {
public:
  // GI includes potential opaque texels from blend-mode materials; its query
  // shaders test actual coverage. Shadow-only consumers keep their policy.
  SoftwareScene(VkPhysicalDevice, VkDevice, uint32_t frameCount,
                bool includeOpacityTextures = false,
                bool trackMembership = false,
                VkPipelineCache pipelineCache = VK_NULL_HANDLE);
  ~SoftwareScene();
  SoftwareScene(const SoftwareScene &) = delete;
  SoftwareScene &operator=(const SoftwareScene &) = delete;
  VkDescriptorSetLayout layout() const;
  VkDescriptorSet descriptors(uint32_t slot) const;
  uint32_t objectCount(uint32_t slot) const;
  uint64_t membershipGeneration() const;
  void reset();
  void prepare(uint32_t slot, VkBuffer vertices, VkBuffer indices,
               VkBuffer instances, uint32_t vertexCount, uint32_t indexCount,
               bool splitVertices, std::span<const Draw>,
               uint32_t instanceCount, const std::array<float, 4> &origin,
               std::span<const uint32_t> commonKinds = {},
               std::span<const uint8_t> materialBlending = {});
  void record(VkCommandBuffer, uint32_t slot);
  // Recording is not publication: a failed submission must rebuild on retry.
  void submitted(uint32_t slot);

private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
} // namespace ovr::detail
