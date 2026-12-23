// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "selection_query.h"
#include "selection_query_comp.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult value) {
  if (value != VK_SUCCESS)
    throw std::runtime_error("Selection query Vulkan error " +
                             std::to_string(value));
}
struct Push {
  std::array<float, 16> inverse;
  std::array<uint32_t, 4> rectangle;
  std::array<uint32_t, 4> control;
};
static_assert(sizeof(Push) == 96);
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 destination,
             VkAccessFlags2 access) {
  VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  b.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  b.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  b.dstStageMask = destination;
  b.dstAccessMask = access;
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.memoryBarrierCount = 1;
  info.pMemoryBarriers = &b;
  vkCmdPipelineBarrier2(cmd, &info);
}
} // namespace
SelectionQuery::SelectionQuery(VkDevice device, uint32_t maxGroupsX,
                               uint32_t maxGroupsY)
    : device_(device), maxGroupsX_(maxGroupsX), maxGroupsY_(maxGroupsY) {
  if (!device || !maxGroupsX || !maxGroupsY)
    throw std::invalid_argument("Invalid selection device limits");
  VkShaderModule shader{};
  try {
    std::array<VkDescriptorSetLayoutBinding, 5> bindings{};
    for (uint32_t i = 0; i < bindings.size(); ++i)
      bindings[i] = {i,
                     i < 2 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                           : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                     1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo li{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    li.bindingCount = uint32_t(bindings.size());
    li.pBindings = bindings.data();
    check(vkCreateDescriptorSetLayout(device_, &li, nullptr, &layout_));
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(Push)};
    VkPipelineLayoutCreateInfo pi{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pi.setLayoutCount = 1;
    pi.pSetLayouts = &layout_;
    pi.pushConstantRangeCount = 1;
    pi.pPushConstantRanges = &range;
    check(vkCreatePipelineLayout(device_, &pi, nullptr, &pipelineLayout_));
    VkShaderModuleCreateInfo si{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    si.codeSize = sizeof(selection_query_comp_spv);
    si.pCode = selection_query_comp_spv;
    check(vkCreateShaderModule(device_, &si, nullptr, &shader));
    VkComputePipelineCreateInfo ci{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    ci.layout = pipelineLayout_;
    ci.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = shader;
    ci.stage.pName = "main";
    check(vkCreateComputePipelines(device_, {}, 1, &ci, nullptr, &pipeline_));
    vkDestroyShaderModule(device_, shader, nullptr);
  } catch (...) {
    if (shader)
      vkDestroyShaderModule(device_, shader, nullptr);
    destroy();
    throw;
  }
}
SelectionQuery::~SelectionQuery() { destroy(); }
void SelectionQuery::destroy() {
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (pipelineLayout_)
    vkDestroyPipelineLayout(device_, pipelineLayout_, nullptr);
  if (layout_)
    vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
}
void SelectionQuery::record(VkCommandBuffer cmd, VkDescriptorSet set,
                            VkExtent2D extent, Rectangle rect,
                            uint32_t instances, uint32_t capacity,
                            const std::array<float, 16> &inverse) const {
  if (!cmd || !set || !extent.width || !extent.height ||
      uint64_t(extent.width) * extent.height >=
          std::numeric_limits<uint32_t>::max() ||
      rect.x > extent.width || rect.y > extent.height ||
      rect.width > extent.width - rect.x ||
      rect.height > extent.height - rect.y ||
      !std::all_of(inverse.begin(), inverse.end(),
                   [](float x) { return std::isfinite(x); }))
    throw std::invalid_argument("Invalid selection query bounds or transform");
  const auto groups = [](uint64_t n) { return uint32_t((n + 63) / 64); };
  const auto pixelGroups = groups(uint64_t(rect.width) * rect.height);
  const auto instanceGroups = groups(instances);
  if (uint64_t(std::max({1u, pixelGroups, instanceGroups})) >
      uint64_t(maxGroupsX_) * maxGroupsY_)
    throw std::invalid_argument("Selection query exceeds dispatch limits");
  Push push{inverse,
            {rect.x, rect.y, rect.width, rect.height},
            {0, instances, capacity, 0}};
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelineLayout_,
                          0, 1, &set, 0, nullptr);
  auto dispatch = [&](uint32_t phase, uint32_t count) {
    if (!count)
      return;
    push.control[0] = phase;
    vkCmdPushConstants(cmd, pipelineLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       sizeof(push), &push);
    uint32_t x = std::min(count, maxGroupsX_);
    vkCmdDispatch(cmd, x, (count + x - 1) / x, 1);
  };
  dispatch(0, std::max(1u, instanceGroups));
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  dispatch(1, pixelGroups);
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  dispatch(2, instanceGroups);
  barrier(cmd,
          VK_PIPELINE_STAGE_2_TRANSFER_BIT | VK_PIPELINE_STAGE_2_HOST_BIT |
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_HOST_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
}
} // namespace ovr::detail
