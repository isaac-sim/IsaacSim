// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment_occlusion_comp.h"
#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::initEnvironmentOcclusion() -> void {
  auto &f = environmentField;
  if (f.occlusionPipeline)
    return;
  VkDescriptorSetLayoutBinding bindings[]{
      {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
       VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {3, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr}};
  VkDescriptorSetLayoutCreateInfo set{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  set.bindingCount = 4;
  set.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &set, nullptr, &f.occlusionLayout));
  VkPipelineLayoutCreateInfo layoutInfo{
      VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  layoutInfo.setLayoutCount = 1;
  layoutInfo.pSetLayouts = &f.occlusionLayout;
  check(vkCreatePipelineLayout(device, &layoutInfo, nullptr,
                               &f.occlusionPipelineLayout));
  VkDescriptorPoolSize sizes[]{
      {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, frameCount},
      {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 * frameCount},
      {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, frameCount}};
  VkDescriptorPoolCreateInfo pool{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = frameCount;
  pool.poolSizeCount = 3;
  pool.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &f.occlusionPool));
  VkDescriptorSetAllocateInfo allocate{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
  allocate.descriptorPool = f.occlusionPool;
  allocate.descriptorSetCount = 1;
  allocate.pSetLayouts = &f.occlusionLayout;
  for (auto &slot : slots)
    check(vkAllocateDescriptorSets(device, &allocate,
                                   &slot.environmentOcclusionSet));
  VkShaderModule module{};
  VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  shader.codeSize = sizeof(environment_occlusion_comp_spv);
  shader.pCode = environment_occlusion_comp_spv;
  check(vkCreateShaderModule(device, &shader, nullptr, &module));
  VkComputePipelineCreateInfo pipeline{
      VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  pipeline.layout = f.occlusionPipelineLayout;
  pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  pipeline.stage.module = module;
  pipeline.stage.pName = "main";
  const auto status = vkCreateComputePipelines(
      device, VK_NULL_HANDLE, 1, &pipeline, nullptr, &f.occlusionPipeline);
  vkDestroyShaderModule(device, module, nullptr);
  check(status);
}

auto VulkanBackend::Impl::prepareEnvironmentOcclusion(
    Slot &slot, const DepthCaptureRequest &request,
    const detail::DepthCaptureScene &scene, const CapturePlan &plan) -> bool {
  slot.environmentOcclusionCount = 0;
  struct Metadata {
    std::array<float, 4> lower{}, upper{};
    std::array<uint32_t, 4> info{};
  };
  if (!plan.indirect || plan.commands.empty() ||
      plan.commands.size() * sizeof(Metadata) > 16u * 1024 * 1024)
    return false;
  auto &f = environmentField;
  try {
    initEnvironmentOcclusion();
    struct Box {
      std::array<double, 3> lo{INFINITY, INFINITY, INFINITY},
          hi{-INFINITY, -INFINITY, -INFINITY};
      bool valid = true, touched = false;
    };
    std::vector<Box> boxes(scene.instances.size());
    for (size_t i = 0; i < scene.draws.size(); ++i) {
      const auto instance = scene.draws[i].draw.firstInstance;
      auto &box = boxes[instance];
      const auto &world = plan.bounds[i];
      const auto &m = scene.instances.transform(instance);
      box.valid &=
          world.valid && m[3] == 0 && m[7] == 0 && m[11] == 0 && m[15] == 1;
      box.touched = true;
      if (!box.valid)
        continue;
      for (unsigned c = 0; c < 3; ++c) {
        box.lo[c] = std::min(box.lo[c], world.center[c] - world.radius[c]);
        box.hi[c] = std::max(box.hi[c], world.center[c] + world.radius[c]);
      }
    }
    std::vector<Metadata> metadata(plan.commands.size());
    for (uint32_t layer = 0; layer < request.viewProjections.size(); ++layer) {
      const auto range = plan.layerBatches[layer];
      for (size_t bi = range[0]; bi < range[1]; ++bi) {
        const auto &batch = plan.batches[bi];
        for (uint32_t ci = batch.first; ci < batch.first + batch.count; ++ci) {
          const auto &command = plan.commands[ci];
          auto &out = metadata[ci];
          Box box;
          for (uint32_t j = 0; j < command.instanceCount; ++j) {
            const auto &in = boxes[command.firstInstance + j];
            box.valid &= in.valid && in.touched;
            for (unsigned c = 0; c < 3; ++c) {
              box.lo[c] = std::min(box.lo[c], in.lo[c]);
              box.hi[c] = std::max(box.hi[c], in.hi[c]);
            }
          }
          for (unsigned c = 0; c < 3; ++c) {
            out.lower[c] = std::nextafter(float(box.lo[c]), -INFINITY);
            out.upper[c] = std::nextafter(float(box.hi[c]), INFINITY);
          }
          out.info = {layer, uint32_t(box.valid), 0, 0};
          // Capture depth always uses ordinary 1x triangle fill, independently
          // of the camera's MSAA setting. Zero disables sample-grid rejection.
          out.lower[3] = f.sampleCull ? shadowSubpixelGuard : 0.f;
        }
      }
    }
    const auto bytes = metadata.size() * sizeof(Metadata);
    if (slot.environmentOcclusionCapacity < bytes) {
      Buffer next;
      buffer(next, bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
      destroy(slot.environmentOcclusionBounds);
      slot.environmentOcclusionBounds = next;
      slot.environmentOcclusionCapacity = bytes;
    }
    std::memcpy(slot.environmentOcclusionBounds.mapped, metadata.data(), bytes);
    VkDescriptorImageInfo imageInfo{depthSampler, f.staticDepth.image.view,
                                    VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
    VkDescriptorBufferInfo buffers[]{
        {slot.environmentOcclusionBounds.handle, 0, bytes},
        {slot.environmentCapture.indirect.handle, 0,
         plan.commands.size() * sizeof(VkDrawIndexedIndirectCommand)},
        {slot.environmentParameters.handle, 0, sizeof(FieldParameters)}};
    std::array<VkWriteDescriptorSet, 4> writes{};
    for (unsigned i = 0; i < 4; ++i) {
      auto &w = writes[i];
      w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
      w.dstSet = slot.environmentOcclusionSet;
      w.dstBinding = i;
      w.descriptorCount = 1;
      w.descriptorType = i == 0   ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                         : i == 3 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                                  : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      if (i == 0)
        w.pImageInfo = &imageInfo;
      else
        w.pBufferInfo = &buffers[i - 1];
    }
    vkUpdateDescriptorSets(device, writes.size(), writes.data(), 0, nullptr);
    slot.environmentOcclusionCount = uint32_t(plan.commands.size());
    return true;
  } catch (const VulkanError &error) {
    if (error.result != VK_ERROR_OUT_OF_HOST_MEMORY &&
        error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY)
      throw;
  } catch (const std::bad_alloc &) {
  }
  f.occlude = false;
  return false;
}

auto VulkanBackend::Impl::recordEnvironmentOcclusion(Slot &slot) -> void {
  auto &f = environmentField;
  vkCmdBindPipeline(slot.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                    f.occlusionPipeline);
  vkCmdBindDescriptorSets(slot.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                          f.occlusionPipelineLayout, 0, 1,
                          &slot.environmentOcclusionSet, 0, nullptr);
  vkCmdDispatch(slot.cmd, (slot.environmentOcclusionCount + 63) / 64, 1, 1);
  VkBufferMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  barrier.dstStageMask =
      VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT | VK_PIPELINE_STAGE_2_HOST_BIT;
  barrier.dstAccessMask =
      VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT | VK_ACCESS_2_HOST_READ_BIT;
  barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  barrier.buffer = slot.environmentCapture.indirect.handle;
  barrier.size = VK_WHOLE_SIZE;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(slot.cmd, &dependency);
}

} // namespace ovr
