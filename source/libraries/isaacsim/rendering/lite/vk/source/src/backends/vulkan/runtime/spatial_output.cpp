// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::resolveOutput(Slot &slot, uint32_t index,
                                        bool depthOnly, bool color, bool gpu,
                                        bool depth, bool motion,
                                        bool releaseGpu, bool lineOutput)
    -> void {
  if (!spatialResolve || !(color || gpu || depth || motion))
    return;
  const auto compute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  if (!depthOnly)
    barrier(slot.cmd, slot.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, compute,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  if (depth || depthOnly || lineOutput)
    barrier(slot.cmd, slot.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
            compute |
                (lineOutput ? VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT : 0),
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  VkBufferMemoryBarrier2 ownership{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  const bool externalColor = slot.gpuColor.externalBuffer();
  ownership.buffer = slot.gpuColor.handle;
  ownership.size = VK_WHOLE_SIZE;
  ownership.srcQueueFamilyIndex =
      externalColor ? VK_QUEUE_FAMILY_EXTERNAL : VK_QUEUE_FAMILY_IGNORED;
  ownership.dstQueueFamilyIndex =
      externalColor ? family : VK_QUEUE_FAMILY_IGNORED;
  ownership.dstStageMask = compute;
  ownership.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  if (!externalColor) {
    ownership.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    ownership.srcAccessMask =
        VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &ownership;
  if (gpu && !lineOutput && (slot.externalOwner || !externalColor))
    vkCmdPipelineBarrier2(slot.cmd, &dependency);
  VkDescriptorImageInfo colorInfo{VK_NULL_HANDLE, slot.color.view,
                                  VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
  VkDescriptorImageInfo depthInfo{VK_NULL_HANDLE, slot.depth.view,
                                  VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
  // All statically used descriptors name initialized images, including when
  // their uniform branch is disabled for this submission.
  if (depthOnly)
    colorInfo = depthInfo;
  if (!depth && !depthOnly)
    depthInfo = colorInfo;
  const VkDeviceSize outputPixels = VkDeviceSize(outputWidth) * outputHeight;
  const auto info = [](VkBuffer buffer, VkDeviceSize bytes, bool enabled) {
    return VkDescriptorBufferInfo{enabled ? buffer : VK_NULL_HANDLE, 0, bytes};
  };
  const std::array<VkDescriptorBufferInfo, 5> buffers{
      info(slot.motionOutput.handle,
           VkDeviceSize(width) * height * sizeof(MotionVector), motion),
      info(slot.readback.handle, outputPixels * 4, color && !lineOutput),
      info(slot.gpuColor.handle, outputPixels * 4, gpu && !lineOutput),
      info(slot.depthReadback.handle, outputPixels * sizeof(float), depth),
      info(slot.motionReadback.handle, outputPixels * sizeof(MotionVector),
           motion)};
  if (lineOutput)
    barrier(slot.cmd, slot.lineColor.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT, compute,
            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  (lineOutput ? spatialLineResolve : spatialResolve)
      ->record(slot.cmd, index, {colorInfo, depthInfo}, buffers, width, height,
               outputWidth, outputHeight,
               (lineOutput ? 16u : ((color ? 1u : 0u) | (gpu ? 2u : 0u))) |
                   (depth ? 4u : 0u) | (motion ? 8u : 0u),
               lineOutput ? slot.lineColor.view : VK_NULL_HANDLE);
  if (lineOutput)
    barrier(slot.cmd, slot.lineColor.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            compute, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  if (gpu && !lineOutput && externalColor && releaseGpu) {
    ownership.srcQueueFamilyIndex = family;
    ownership.dstQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
    ownership.srcStageMask = compute;
    ownership.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    ownership.dstStageMask = VK_PIPELINE_STAGE_2_NONE;
    ownership.dstAccessMask = VK_ACCESS_2_NONE;
    vkCmdPipelineBarrier2(slot.cmd, &dependency);
  }
}

} // namespace ovr
