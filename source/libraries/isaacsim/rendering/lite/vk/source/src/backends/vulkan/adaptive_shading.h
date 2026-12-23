// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <span>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// GPU-only current-frame classification, compact queues and indirect shading.
// Slot retirement protects resources; counters are opt-in diagnostics.
class AdaptiveShading {
public:
  AdaptiveShading(VkPhysicalDevice physical, VkDevice device,
                  std::span<const VkDescriptorSetLayout> sceneLayouts,
                  unsigned environmentFlavor, bool profile, bool areaPcf,
                  bool multiview, bool statistics, unsigned areaLobes = 7,
                  bool linearColor = false);
  ~AdaptiveShading();
  AdaptiveShading(const AdaptiveShading &) = delete;
  AdaptiveShading &operator=(const AdaptiveShading &) = delete;
  void prepare(unsigned slot, uint32_t width, uint32_t height,
               VkImageView color, unsigned variant,
               VkImageView linearColor = VK_NULL_HANDLE,
               bool commonMaterials = false);
  void record(VkCommandBuffer command, unsigned slot, VkImage color,
              std::array<VkDescriptorSet, 3> scene, VkDescriptorSet surfaces,
              std::span<const float, 16> matrix, uint32_t vertexCount,
              bool splitVertices, uint32_t shadowCount, bool forceFine,
              float shadowThreshold, unsigned variant,
              VkImage linearColor = VK_NULL_HANDLE);
  void report(unsigned slot, uint64_t serial) const;

private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
  };
  struct Slot {
    Buffer counters, readback, work, dispatch;
    uint32_t width{}, height{};
    VkImageView color{}, linearColor{};
    VkDescriptorSet set{};
    bool commonMaterials{};
  };
  Buffer buffer(VkDeviceSize size, VkBufferUsageFlags usage, bool host) const;
  uint32_t memoryType(uint32_t bits, VkMemoryPropertyFlags flags) const;
  VkPipeline pipeline(std::span<const uint32_t> code,
                      std::span<const VkBool32> flags, const char *role,
                      bool commonMaterials = false);
  void release(Slot &slot);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  unsigned environmentFlavor_{};
  unsigned areaLobes_{7};
  VkDeviceSize maximumStorageRange_{};
  bool profile_{}, areaPcf_{}, multiview_{}, statistics_{}, linearColor_{};
  VkDescriptorSetLayout descriptorLayout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  VkPipeline classify_{}, dispatch_{};
  std::array<std::array<std::array<VkPipeline, 2>, 32>, 2> shaders_{};
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
