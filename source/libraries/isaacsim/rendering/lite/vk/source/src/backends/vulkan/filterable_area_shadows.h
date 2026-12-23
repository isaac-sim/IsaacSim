// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <span>
#include <ovr/detail/shadow_atlas.h>
#include <ovr/detail/shadow_view_state.h>
#include <ovr/filterable_area_shadows.h>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// One queue-ordered moment atlas consumes ordinary combined static/dynamic
// depth. Retired slots retain writable work/parameters and compute descriptors.
class FilterableAreaShadows {
public:
  FilterableAreaShadows(VkPhysicalDevice, VkDevice, float exponent);
  ~FilterableAreaShadows();
  FilterableAreaShadows(const FilterableAreaShadows&) = delete;
  FilterableAreaShadows& operator=(const FilterableAreaShadows&) = delete;
  bool prepare(unsigned slot, const ShadowPlan&, VkImageView depth,
               const FilterableAreaShadowEvaluation&);
  VkDescriptorImageInfo sampled() const;
  VkDescriptorBufferInfo evaluation(unsigned slot) const;
  uint32_t record(VkCommandBuffer, unsigned slot, const ShadowPlan&,
                  std::span<const uint64_t> epochs);
  void submitted() {
    atlas_.initialized = true;
    atlas_.views = atlas_.pending;
  }
  uint64_t bytes() const { return atlas_.bytes; }
private:
  struct Slot {
    VkBuffer work{}, parameters{}; VkDeviceMemory workMemory{}, parameterMemory{};
    void *mappedWork{}, *mappedParameters{}; VkImageView depth{};
    std::array<VkDescriptorSet,12> sets{};
    uint64_t atlasGeneration{};
  };
  struct ViewState {
    uint64_t epoch{};
    ShadowMatrix matrix{};
    std::array<float,2> coefficients{};
    bool valid{};
  };
  struct Atlas {
    VkImage image{}; VkDeviceMemory memory{}; VkImageView sampled{};
    std::array<VkImageView,12> mips{};
    uint32_t side{}, layers{}, levels{}; uint64_t bytes{}; bool initialized{};
    uint64_t generation{};
    std::array<ViewState,shadowViewLimit> views{}, pending{};
  };
  void release(Atlas&);
  void releaseBuffers(Slot&);
  void allocateBuffer(VkDeviceSize,VkBufferUsageFlags,VkBuffer&,VkDeviceMemory&,void*&);
  VkPhysicalDevice physical_{}; VkDevice device_{}; float exponent_{};
  VkSampler sampler_{}, depthSampler_{}; VkDescriptorSetLayout descriptorLayout_{};
  VkDescriptorPool pool_{}; VkPipelineLayout layout_{}; VkPipeline pipeline_{}, downsample_{};
  std::array<Slot,3> slots_{};
  Atlas atlas_{};
};
}
