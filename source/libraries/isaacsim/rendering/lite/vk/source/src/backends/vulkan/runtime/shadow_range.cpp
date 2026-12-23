// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Shadow-bounded light ranges (shaders/shadow_range.comp, guide H54). Moore
// Lane evaluates ~55 shadowed rectangle lights at every pixel because their
// display ranges exceed the house. After a local light's shadow views are
// redrawn, the farthest blocker over its views bounds where its own shadow
// maps can admit light; clusters.comp assigns the light only within that
// bound. OVR_SHADOW_RANGES=0 disables it.
#include "renderer_state.h"
#include "shadow_range_comp.h"
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace ovr {

bool VulkanBackend::Impl::shadowRangesEnabled() const { return detail::shadowRangesEnabled(); }

bool VulkanBackend::Impl::shadowCellsEnabled() const { return detail::shadowCellsEnabled(); }

void VulkanBackend::Impl::createShadowRanges() {
  if (shadowRangePipeline) return;
  VkDescriptorSetLayoutBinding bindings[]{
      {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}};
  VkDescriptorSetLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  layoutInfo.bindingCount = 2;
  layoutInfo.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &layoutInfo, nullptr, &shadowRangeLayout));
  VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 112};
  VkPipelineLayoutCreateInfo pipelineLayout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  pipelineLayout.setLayoutCount = 1;
  pipelineLayout.pSetLayouts = &shadowRangeLayout;
  pipelineLayout.pushConstantRangeCount = 1;
  pipelineLayout.pPushConstantRanges = &push;
  check(vkCreatePipelineLayout(device, &pipelineLayout, nullptr, &shadowRangePipelineLayout));
  VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  shader.codeSize = sizeof(shadow_range_comp_spv);
  shader.pCode = shadow_range_comp_spv;
  VkShaderModule module{};
  check(vkCreateShaderModule(device, &shader, nullptr, &module));
  VkComputePipelineCreateInfo compute{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  compute.layout = shadowRangePipelineLayout;
  compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  compute.stage.module = module;
  compute.stage.pName = "main";
  const VkResult created = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &compute,
                                                    nullptr, &shadowRangePipeline);
  vkDestroyShaderModule(device, module, nullptr);
  check(created);
  VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, frameCount},
                               {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, frameCount}};
  VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = frameCount;
  pool.poolSizeCount = 2;
  pool.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &shadowRangePool));
  VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
  sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
  sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
  sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
      VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  check(vkCreateSampler(device, &sampler, nullptr, &shadowRangeSampler));
}

void VulkanBackend::Impl::destroyShadowRanges() {
  for (auto &s : slots) s.shadowRangeSet = VK_NULL_HANDLE;
  if (shadowRangePool) vkDestroyDescriptorPool(device, shadowRangePool, nullptr);
  if (shadowRangePipeline) vkDestroyPipeline(device, shadowRangePipeline, nullptr);
  if (shadowRangePipelineLayout)
    vkDestroyPipelineLayout(device, shadowRangePipelineLayout, nullptr);
  if (shadowRangeLayout) vkDestroyDescriptorSetLayout(device, shadowRangeLayout, nullptr);
  if (shadowRangeSampler) vkDestroySampler(device, shadowRangeSampler, nullptr);
  shadowRangePool = VK_NULL_HANDLE;
  shadowRangePipeline = VK_NULL_HANDLE;
  shadowRangePipelineLayout = VK_NULL_HANDLE;
  shadowRangeLayout = VK_NULL_HANDLE;
  shadowRangeSampler = VK_NULL_HANDLE;
}

// After the shadow passes: remember this slot's redrawn local views and how
// to measure them. Measuring here would bind a private layout on the compute
// bind point mid-frame and disturb sets later passes rely on (light fixtures
// went dark); the slot's next frame measures them first, before any other
// compute binding, from the same atlas.
void VulkanBackend::Impl::queueShadowRanges(Slot &s, const detail::ShadowPlan &shadows,
                                            std::span<const uint32_t> views) {
  if (!shadowRangesEnabled()) return;
  if (s.shadowRangeAtlas != s.lightAtlas.handle || s.shadowRangeLights != shadows.lights.size())
    s.shadowRangeState.reset();
  const auto owner = detail::shadowViewOwners(shadows);
  for (uint32_t view : s.shadowRangeState.pending(shadows, views)) {
    if (view >= owner.size() || !owner[view]) continue;
    Slot::ShadowRangeView entry{};
    entry.view = view;
    entry.matrix = shadows.matrices[view];
    // The range words are set when the view is measured.
    entry.push = detail::shadowRangePush(*owner[view], shadows, view, 0);
    s.shadowRangeViews.push_back(entry);
  }
  s.shadowRangeLights = shadows.lights.size();
  s.shadowRangeAtlas = s.lightAtlas.handle;
}

// First compute work of the slot's frame (nothing bound yet). The slot's
// light buffer is idle (its fence was waited) and host-mapped: the host
// zeroes each measured view's word, the pass max-reduces into it. A view
// whose matrix, light layout or atlas changed since is left unbounded.
void VulkanBackend::Impl::recordShadowRanges(Slot &s, const detail::ShadowPlan &shadows) {
  // Per-cell culling switch read by clusters.comp (H56; detail::shadowCellsEnabled).
  // Written after any view's axes below, since view 0's axes hold it.
  const auto writeSwitch = [&] {
    if (s.lights.mapped && shadowRangesEnabled())
      static_cast<uint32_t *>(s.lights.mapped)
          [detail::shadowRangeAxes(detail::shadowRangeRegion(shadows.lights.size()), 0) + 3] =
              shadowCellsEnabled() ? 1u : 0u;
  };
  if (s.shadowRangeViews.empty()) {
    writeSwitch();
    return;
  }
  const auto pending = std::move(s.shadowRangeViews);
  s.shadowRangeViews.clear();
  if (!s.lights.mapped || !s.lightAtlas.view) {
    writeSwitch();
    return;
  }
  const uint32_t region = detail::shadowRangeRegion(shadows.lights.size());
  auto *words = static_cast<uint32_t *>(s.lights.mapped);
  const bool layoutKept = s.shadowRangeLights == shadows.lights.size() &&
                          s.shadowRangeAtlas == s.lightAtlas.handle;
  std::vector<const Slot::ShadowRangeView *> measured;
  for (const auto &entry : pending) {
    if (!layoutKept) {
      s.shadowRangeState.reset();
      continue; // The light buffer region was reset (+inf).
    }
    const uint32_t grid = region + 256 + entry.view * 256;
    if (entry.view >= shadows.count || shadows.matrices[entry.view] != entry.matrix) {
      words[region + entry.view] = 0x7f800000u;
      for (uint32_t i = 0; i < 256; ++i) words[grid + i] = 0x7f800000u;
      s.shadowRangeState.record(entry.view, entry.matrix, false);
      continue;
    }
    words[region + entry.view] = 0;
    for (uint32_t i = 0; i < 256; ++i) words[grid + i] = 0;
    // The view's axes for clusters.comp: x and y times the projection
    // scale, then its axis (matrix rows), as the shadow lookup uses them.
    const auto &m = entry.matrix;
    const float axes[12]{m[0], m[4], m[8], 0, m[1], m[5], m[9], 0, m[3], m[7], m[11], 0};
    std::memcpy(&words[detail::shadowRangeAxes(region, entry.view)], axes, sizeof(axes));
    s.shadowRangeState.record(entry.view, entry.matrix, true);
    measured.push_back(&entry);
  }
  writeSwitch();
  if (measured.empty()) return;
  createShadowRanges();
  if (!s.shadowRangeSet) {
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = shadowRangePool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &shadowRangeLayout;
    check(vkAllocateDescriptorSets(device, &allocate, &s.shadowRangeSet));
  }
  VkDescriptorImageInfo image{shadowRangeSampler, s.lightAtlas.view,
                              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
  VkDescriptorBufferInfo buffer{s.lights.handle, 0, VK_WHOLE_SIZE};
  VkWriteDescriptorSet writes[2]{};
  for (int i = 0; i < 2; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = s.shadowRangeSet;
    writes[i].dstBinding = uint32_t(i);
    writes[i].descriptorCount = 1;
  }
  writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  writes[0].pImageInfo = &image;
  writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[1].pBufferInfo = &buffer;
  vkUpdateDescriptorSets(device, 2, writes, 0, nullptr);
  // The previous frame's atlas writes (raster or copy) -> compute reads.
  barrier(s.cmd, s.lightAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shadowRangePipeline);
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shadowRangePipelineLayout, 0,
                          1, &s.shadowRangeSet, 0, nullptr);
  for (const auto *entry : measured) {
    auto push = entry->push;
    push.tile[3] = region + entry->view;
    push.grid[0] = region + 256 + entry->view * 256;
    vkCmdPushConstants(s.cmd, shadowRangePipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       sizeof(push), &push);
    vkCmdDispatch(s.cmd, (push.tile[2] + 15) / 16, (push.tile[2] + 15) / 16, 1);
  }
  // Ranges feed this frame's cluster assignment (compute).
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  memory.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  memory.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  memory.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(s.cmd, &dependency);
}

} // namespace ovr
