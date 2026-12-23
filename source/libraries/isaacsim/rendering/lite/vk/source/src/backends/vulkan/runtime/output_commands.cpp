// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "frame_recording.h"

namespace ovr {
void VulkanBackend::Impl::FrameRecording::recordOutput() {
  labelPass("Output copies");
  if ((!p.spatialResolve || fullResolutionLines) && (capture || captureGpu)) {
    const auto colorImage =
        fullResolutionLines ? s.lineColor.handle : s.color.handle;
    p.barrier(s.cmd, colorImage, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
    VkBufferImageCopy copy{};
    copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    copy.imageExtent = {fullResolutionLines ? p.outputWidth : p.width,
                        fullResolutionLines ? p.outputHeight : p.height, 1};
    if (capture)
      vkCmdCopyImageToBuffer(s.cmd, colorImage,
                             VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                             s.readback.handle, 1, &copy);
    if (captureGpu) {
      const bool externalColor = s.gpuColor.externalBuffer();
      VkBufferMemoryBarrier2 ownership{
          VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
      ownership.buffer = s.gpuColor.handle;
      ownership.size = VK_WHOLE_SIZE;
      ownership.srcQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
      ownership.dstQueueFamilyIndex = p.family;
      ownership.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
      ownership.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
      if (!externalColor) {
        ownership.srcQueueFamilyIndex = ownership.dstQueueFamilyIndex =
            VK_QUEUE_FAMILY_IGNORED;
        ownership.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
        ownership.srcAccessMask =
            VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
      }
      VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dependency.bufferMemoryBarrierCount = 1;
      dependency.pBufferMemoryBarriers = &ownership;
      if (s.externalOwner || !externalColor)
        vkCmdPipelineBarrier2(s.cmd, &dependency);
      vkCmdCopyImageToBuffer(s.cmd, colorImage,
                             VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                             s.gpuColor.handle, 1, &copy);
      ownership.srcQueueFamilyIndex = p.family;
      ownership.dstQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
      ownership.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
      ownership.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
      ownership.dstStageMask = VK_PIPELINE_STAGE_2_NONE;
      ownership.dstAccessMask = VK_ACCESS_2_NONE;
      if (externalColor && !outlinesActive)
        vkCmdPipelineBarrier2(s.cmd, &dependency);
    }
  }
  if (captureDepth && !p.spatialResolve) {
    // Fixed-function depth resolve writes execute at COLOR_ATTACHMENT_OUTPUT,
    // unlike ordinary depth tests. Synchronize the resolved image accordingly.
    p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
              p.samples != VK_SAMPLE_COUNT_1_BIT
                  ? VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT
                  : VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                        VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              p.samples != VK_SAMPLE_COUNT_1_BIT
                  ? VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT
                  : VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
    VkBufferImageCopy copy{};
    copy.imageSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
    copy.imageExtent = {p.width, p.height, 1};
    vkCmdCopyImageToBuffer(s.cmd, s.depth.handle,
                           VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                           s.depthReadback.handle, 1, &copy);
  }
  if (!fullResolutionLines)
    p.resolveOutput(s, slot, depthOnly, capture, captureGpu, captureDepth,
                    request.motionReadback, !outlinesActive);
  stampPass(30);
  if (outlinesActive)
    p.recordOutlines(s, request, instances, draws, capture, captureGpu,
                     p.timestampsPerFrame == Impl::profileTimestampCount
                         ? p.queries
                         : VK_NULL_HANDLE,
                     queryBase + 31);
  else
    stampPass(31);
  if (captureGpu && s.gpuColor.dmaBufImage)
    p.recordDmaBufImage(s.cmd, s.gpuColor);
  stampPass(32);
  if (capture || captureDepth || (p.spatialResolve && request.motionReadback)) {
    VkMemoryBarrier2 mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    mb.srcStageMask = (p.spatialResolve || outlinesActive)
                          ? VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT
                          : VK_PIPELINE_STAGE_2_COPY_BIT;
    mb.srcAccessMask = (p.spatialResolve || outlinesActive)
                           ? VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT
                           : VK_ACCESS_2_TRANSFER_WRITE_BIT;
    if (outlinesActive || fullResolutionLines) {
      mb.srcStageMask |= VK_PIPELINE_STAGE_2_COPY_BIT;
      mb.srcAccessMask |= VK_ACCESS_2_TRANSFER_WRITE_BIT;
    }
    mb.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    mb.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
    VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dep.memoryBarrierCount = 1;
    dep.pMemoryBarriers = &mb;
    vkCmdPipelineBarrier2(s.cmd, &dep);
  }
  if (p.queries)
    vkCmdWriteTimestamp2(
        s.cmd, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, p.queries,
        queryBase +
            (p.timestampsPerFrame == Impl::profileTimestampCount ? 22 : 1));
  endLabel();
}

} // namespace ovr
