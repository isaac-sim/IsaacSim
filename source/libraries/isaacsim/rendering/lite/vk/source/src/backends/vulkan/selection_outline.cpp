// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "selection_outline.h"
#include "selection_outline_comp.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult value) {
  if (value != VK_SUCCESS)
    throw std::runtime_error("Selection outline Vulkan error " +
                             std::to_string(value));
}
struct Push {
  std::array<uint32_t,4> shape, control;
  std::array<float,4> outline, fill;
};
static_assert(sizeof(Push)==64);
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
SelectionOutline::SelectionOutline(VkDevice device, uint32_t maxGroupsX,
                               uint32_t maxGroupsY)
    : device_(device), maxGroupsX_(maxGroupsX), maxGroupsY_(maxGroupsY) {
  if (!device || !maxGroupsX || !maxGroupsY)
    throw std::invalid_argument("Invalid selection device limits");
  VkShaderModule shader{};
  try {
    std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
    for (uint32_t i = 0; i < bindings.size(); ++i)
      bindings[i] = {i,
                     VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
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
    si.codeSize = sizeof(selection_outline_comp_spv);
    si.pCode = selection_outline_comp_spv;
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
SelectionOutline::~SelectionOutline() { destroy(); }
void SelectionOutline::destroy() {
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (pipelineLayout_)
    vkDestroyPipelineLayout(device_, pipelineLayout_, nullptr);
  if (layout_)
    vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
}
void SelectionOutline::record(VkCommandBuffer cmd, VkDescriptorSet set,
    VkExtent2D extent, uint32_t group, uint32_t radius, uint32_t fillMode,
    const std::array<float,4>& outline, const std::array<float,4>& fill) const {
  if (!cmd || !set || !extent.width || !extent.height || !group || group>255 ||
      radius>15 || fillMode>3 || uint64_t(extent.width)*extent.height>=UINT32_MAX ||
      (uint64_t(extent.width)+7)/8>maxGroupsX_ || (uint64_t(extent.height)+7)/8>maxGroupsY_ ||
      !std::all_of(outline.begin(),outline.end(),[](float x){return std::isfinite(x);}) ||
      !std::all_of(fill.begin(),fill.end(),[](float x){return std::isfinite(x);}))
    throw std::invalid_argument("Invalid selection outline request");
  Push push{{extent.width,extent.height,radius,group},{0,fillMode,0,0},outline,fill};
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipeline_);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipelineLayout_,0,1,&set,0,nullptr);
  for(uint32_t phase=0;phase<2;++phase){
    push.control[0]=phase;
    vkCmdPushConstants(cmd,pipelineLayout_,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
    vkCmdDispatch(cmd,(extent.width+7)/8,(extent.height+7)/8,1);
    barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_TRANSFER_BIT|VK_PIPELINE_STAGE_2_HOST_BIT,
      VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|
      VK_ACCESS_2_TRANSFER_READ_BIT|VK_ACCESS_2_HOST_READ_BIT);
  }
}
} // namespace ovr::detail
