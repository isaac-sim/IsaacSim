// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Visible depth range for sun cascade fitting.
//
// Directional cascades were fitted out to the farthest corner of the scene
// bounds. In an interior view of a large scene (Moore Lane's kitchen inside a
// site hundreds of metres across) the last cascade then spans the whole site at
// 256 texels, draws every exterior caster, and is too coarse to resolve the
// house walls: sun light leaks through them. After the colour pass a compute
// reduction finds the farthest covered camera depth (shaders/visible_depth.comp)
// into a host-visible word. When the slot is reused its result, converted to
// the cluster depth units the cascades use, caps the cascade range of the next
// frames (detail::prepareShadows visibleFar). It lags by the frames in flight,
// so the cap carries a margin; an all-sky frame leaves the range unchanged.
// OVR_SHADOW_VISIBLE_DEPTH=0 disables it.
#include "renderer_state.h"
#include "visible_depth_comp.h"

namespace ovr {

bool VulkanBackend::Impl::visibleDepthEnabled() const { return detail::visibleDepthEnabled(); }

bool VulkanBackend::Impl::sharedSunFitEnabled() const {
  static const bool enabled = [] {
    const char *value = std::getenv("OVR_SHADOW_SHARED_VIEWS");
    return !value || std::strcmp(value, "0") != 0;
  }();
  return enabled;
}

void VulkanBackend::Impl::createVisibleDepth() {
  if (visibleDepthPipeline) return;
  VkDescriptorSetLayoutBinding bindings[]{
      {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}};
  VkDescriptorSetLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  layoutInfo.bindingCount = 2;
  layoutInfo.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &layoutInfo, nullptr, &visibleDepthLayout));
  VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 8};
  VkPipelineLayoutCreateInfo pipelineLayout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  pipelineLayout.setLayoutCount = 1;
  pipelineLayout.pSetLayouts = &visibleDepthLayout;
  pipelineLayout.pushConstantRangeCount = 1;
  pipelineLayout.pPushConstantRanges = &push;
  check(vkCreatePipelineLayout(device, &pipelineLayout, nullptr, &visibleDepthPipelineLayout));
  VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  shader.codeSize = sizeof(visible_depth_comp_spv);
  shader.pCode = visible_depth_comp_spv;
  VkShaderModule module{};
  check(vkCreateShaderModule(device, &shader, nullptr, &module));
  VkComputePipelineCreateInfo compute{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  compute.layout = visibleDepthPipelineLayout;
  compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  compute.stage.module = module;
  compute.stage.pName = "main";
  const VkResult created =
      vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &compute, nullptr, &visibleDepthPipeline);
  vkDestroyShaderModule(device, module, nullptr);
  check(created);
  VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, frameCount},
                               {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, frameCount}};
  VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = frameCount;
  pool.poolSizeCount = 2;
  pool.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &visibleDepthPool));
}

void VulkanBackend::Impl::destroyVisibleDepth() {
  if (visibleDepthPool) vkDestroyDescriptorPool(device, visibleDepthPool, nullptr);
  if (visibleDepthPipeline) vkDestroyPipeline(device, visibleDepthPipeline, nullptr);
  if (visibleDepthPipelineLayout)
    vkDestroyPipelineLayout(device, visibleDepthPipelineLayout, nullptr);
  if (visibleDepthLayout) vkDestroyDescriptorSetLayout(device, visibleDepthLayout, nullptr);
  visibleDepthPool = VK_NULL_HANDLE;
  visibleDepthPipeline = VK_NULL_HANDLE;
  visibleDepthPipelineLayout = VK_NULL_HANDLE;
  visibleDepthLayout = VK_NULL_HANDLE;
  for (auto &s : slots) s.visibleDepthSet = VK_NULL_HANDLE;
}

// Called after the colour pass; the camera depth is in DEPTH_ATTACHMENT_OPTIMAL
// there (every colour-pass read-only transition is restored) and stays so.
void VulkanBackend::Impl::recordVisibleDepth(Slot &s, const std::array<float, 16> &inverseCamera,
                                             const detail::ClusterParams &clusters) {
  createVisibleDepth();
  if (!s.visibleDepth.handle)
    buffer(s.visibleDepth, 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
           true, true);
  if (!s.visibleDepthSet) {
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = visibleDepthPool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &visibleDepthLayout;
    check(vkAllocateDescriptorSets(device, &allocate, &s.visibleDepthSet));
  }
  // The AO prepass depth holds the same opaque camera depth and is already
  // read-only this frame: sampling it avoids two camera-depth transitions.
  static const bool useAoDepth = [] {
    const char *value = std::getenv("OVR_VISIBLE_DEPTH_FROM_AO");
    return !value || std::strcmp(value, "0") != 0;
  }();
  const bool aoDepth = useAoDepth && s.aoDepthCurrent && s.aoFullResolution && s.aoDepth.view;
  VkDescriptorImageInfo image{depthSampler, aoDepth ? s.aoDepth.view : s.depth.view,
                              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
  VkDescriptorBufferInfo result{s.visibleDepth.handle, 0, 4};
  VkWriteDescriptorSet writes[2]{};
  for (int i = 0; i < 2; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = s.visibleDepthSet;
    writes[i].dstBinding = uint32_t(i);
    writes[i].descriptorCount = 1;
  }
  writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  writes[0].pImageInfo = &image;
  writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[1].pBufferInfo = &result;
  vkUpdateDescriptorSets(device, 2, writes, 0, nullptr);
  vkCmdFillBuffer(s.cmd, s.visibleDepth.handle, 0, 4, 0xffffffffu);
  VkBufferMemoryBarrier2 cleared{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  cleared.srcStageMask = VK_PIPELINE_STAGE_2_CLEAR_BIT;
  cleared.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  cleared.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  cleared.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  cleared.srcQueueFamilyIndex = cleared.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  cleared.buffer = s.visibleDepth.handle;
  cleared.size = VK_WHOLE_SIZE;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &cleared;
  vkCmdPipelineBarrier2(s.cmd, &dependency);
  if (!aoDepth)
  barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
          VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, visibleDepthPipeline);
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, visibleDepthPipelineLayout, 0, 1,
                          &s.visibleDepthSet, 0, nullptr);
  const uint32_t extent[2]{width, height};
  vkCmdPushConstants(s.cmd, visibleDepthPipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(extent), extent);
  vkCmdDispatch(s.cmd, (width + 15) / 16, (height + 15) / 16, 1);
  if (!aoDepth)
  barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
          VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
              VK_ACCESS_2_TRANSFER_READ_BIT);
  VkBufferMemoryBarrier2 host{cleared};
  host.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  host.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  host.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
  host.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
  dependency.pBufferMemoryBarriers = &host;
  vkCmdPipelineBarrier2(s.cmd, &dependency);
  s.visibleDepthInverse = inverseCamera;
  s.visibleDepthRow = clusters.depthRow;
  s.visibleDepthPending = true;
}

// After the slot's fence: the farthest covered depth in cluster depth units.
void VulkanBackend::Impl::observeVisibleDepth(Slot &s) {
  if (!s.visibleDepthPending || !s.visibleDepth.mapped) return;
  s.visibleDepthPending = false;
  uint32_t bits;
  std::memcpy(&bits, s.visibleDepth.mapped, sizeof(bits));
  visibleFarDepth = detail::visibleClusterDepth(bits, s.visibleDepthInverse, s.visibleDepthRow);
}

} // namespace ovr
