// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment_capture_changes_comp.h"
#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::destroyEnvironmentCaptureChanges() -> void {
  auto &c = environmentCaptureChanges;
  destroy(c.snapshot);
  for (auto &buffer : c.counts)
    destroy(buffer);
  for (auto &buffer : c.readback)
    destroy(buffer);
  if (c.pipeline)
    vkDestroyPipeline(device, c.pipeline, nullptr);
  if (c.pipelineLayout)
    vkDestroyPipelineLayout(device, c.pipelineLayout, nullptr);
  if (c.pool)
    vkDestroyDescriptorPool(device, c.pool, nullptr);
  if (c.descriptorLayout)
    vkDestroyDescriptorSetLayout(device, c.descriptorLayout, nullptr);
}

auto VulkanBackend::Impl::prepareEnvironmentCaptureChanges(unsigned slot)
    -> void {
  auto &c = environmentCaptureChanges;
  auto &f = environmentField;
  c.active[slot] = false;
  c.report[slot] = false;
  c.candidate = false;
  if ((!c.profileRequested && !surfaceResultReuseRequested) ||
      rayVisibilityRequested || !f.depth.image.view)
    return;
  const uint32_t sources =
      f.samplingActive && f.sourceDepth.image.view ? f.sourceDepth.count : 0;
  const uint64_t pixels =
      uint64_t(f.depth.width) * f.depth.height * f.depth.count +
      uint64_t(f.sourceDepth.width) * f.sourceDepth.height * sources;
  const VkDeviceSize bytes = pixels * sizeof(uint32_t);
  if (f.depth.count + sources > 108)
    throw std::runtime_error(
        "Environment capture-change diagnostic exceeds device limits");
  if (!c.descriptorLayout) {
    VkDescriptorSetLayoutBinding bindings[4]{};
    for (unsigned i = 0; i < 4; ++i)
      bindings[i] = {i,
                     i < 2 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                           : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                     1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo info{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    info.bindingCount = 4;
    info.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device, &info, nullptr,
                                      &c.descriptorLayout));
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 32};
    VkPipelineLayoutCreateInfo layoutInfo{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layoutInfo.setLayoutCount = 1;
    layoutInfo.pSetLayouts = &c.descriptorLayout;
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &range;
    check(vkCreatePipelineLayout(device, &layoutInfo, nullptr,
                                 &c.pipelineLayout));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2 * frameCount},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 * frameCount}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = frameCount;
    pool.poolSizeCount = 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device, &pool, nullptr, &c.pool));
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = c.pool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &c.descriptorLayout;
    for (auto &set : c.sets)
      check(vkAllocateDescriptorSets(device, &allocate, &set));
    VkShaderModuleCreateInfo module{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    module.codeSize = sizeof(environment_capture_changes_comp_spv);
    module.pCode = environment_capture_changes_comp_spv;
    VkShaderModule shader{};
    check(vkCreateShaderModule(device, &module, nullptr, &shader));
    VkComputePipelineCreateInfo pipeline{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipeline.layout = c.pipelineLayout;
    pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    pipeline.stage.module = shader;
    pipeline.stage.pName = "main";
    auto result = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &pipeline,
                                           nullptr, &c.pipeline);
    vkDestroyShaderModule(device, shader, nullptr);
    check(result);
    for (auto &counts : c.counts)
      buffer(counts, 109 * sizeof(uint32_t),
             VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                 VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                 VK_BUFFER_USAGE_TRANSFER_DST_BIT,
             false);
  }
  if (c.snapshotBytes != bytes) {
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(physical, &props);
    if (bytes > props.limits.maxStorageBufferRange)
      throw std::runtime_error(
          "Environment capture snapshot exceeds storage buffer range");
    check(waitDeviceIdle());
    Buffer next;
    buffer(next, bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
    destroy(c.snapshot);
    c.snapshot = next;
    c.snapshotBytes = bytes;
    c.initialized = false;
    c.boundSnapshots.fill(VK_NULL_HANDLE);
  }
  c.report[slot] =
      c.profileRequested || timestampsPerFrame == profileTimestampCount;
  if (c.report[slot] && !c.readback[slot].handle)
    buffer(c.readback[slot], 109 * sizeof(uint32_t),
           VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, true);
  c.parameters[slot] = {f.depth.width,
                        f.depth.height,
                        f.depth.count,
                        uint32_t(c.initialized),
                        f.sourceDepth.width,
                        f.sourceDepth.height,
                        sources,
                        0};
  VkDescriptorImageInfo images[]{
      {depthSampler, f.depth.image.view,
       VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
      {depthSampler, sources ? f.sourceDepth.image.view : f.placeholder.view,
       sources ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
               : VK_IMAGE_LAYOUT_GENERAL}};
  VkDescriptorBufferInfo buffers[]{
      {c.snapshot.handle, 0, bytes},
      {c.counts[slot].handle, 0, 109 * sizeof(uint32_t)}};
  VkWriteDescriptorSet writes[4]{};
  for (unsigned i = 0; i < 4; ++i) {
    auto &w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = c.sets[slot];
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = i < 2 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                             : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    if (i < 2)
      w.pImageInfo = &images[i];
    else
      w.pBufferInfo = &buffers[i - 2];
  }
  const std::array<VkImageView, 2> imageViews{images[0].imageView,
                                              images[1].imageView};
  if (c.boundImages[slot] != imageViews ||
      c.boundSnapshots[slot] != c.snapshot.handle) {
    vkUpdateDescriptorSets(device, 4, writes, 0, nullptr);
    c.boundImages[slot] = imageViews;
    c.boundSnapshots[slot] = c.snapshot.handle;
  }
  c.active[slot] = true;
}

auto VulkanBackend::Impl::captureChangesReady(VkCommandBuffer command,
                                              unsigned slot) -> void {
  auto &c = environmentCaptureChanges;
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  memory.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
  memory.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                        VK_PIPELINE_STAGE_2_COPY_BIT;
  memory.dstAccessMask =
      VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(command, &dependency);
  if (c.report[slot]) {
    VkBufferCopy copy{0, 0, 109 * sizeof(uint32_t)};
    vkCmdCopyBuffer(command, c.counts[slot].handle, c.readback[slot].handle, 1,
                    &copy);
    memory.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    memory.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    memory.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    memory.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
    vkCmdPipelineBarrier2(command, &dependency);
  }
}

auto VulkanBackend::Impl::recordEnvironmentCaptureChanges(
    VkCommandBuffer command, unsigned slot, bool capturesUpdated) -> void {
  auto &c = environmentCaptureChanges;
  if (!c.active[slot])
    return;
  vkCmdFillBuffer(command, c.counts[slot].handle, 0, VK_WHOLE_SIZE, 0);
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  memory.srcAccessMask =
      VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
  memory.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  memory.dstAccessMask = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT |
                         VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                         VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(command, &dependency);
  if (c.initialized && !capturesUpdated) {
    // Neither image changed since the snapshot. Clearing this frame's flags
    // certifies identical capture content without reading the images again.
    captureChangesReady(command, slot);
    return;
  }
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE,
                          c.pipelineLayout, 0, 1, &c.sets[slot], 0, nullptr);
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, c.pipeline);
  const auto &parameters = c.parameters[slot];
  vkCmdPushConstants(command, c.pipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     32, parameters.data());
  vkCmdDispatch(command, (std::max(parameters[0], parameters[4]) + 15) / 16,
                (std::max(parameters[1], parameters[5]) + 15) / 16,
                parameters[2] + parameters[6]);
  captureChangesReady(command, slot);
  c.candidate = true;
}

} // namespace ovr
