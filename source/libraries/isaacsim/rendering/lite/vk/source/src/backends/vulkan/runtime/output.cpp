// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"
#include "core/wall_profile.h"
#include <algorithm>
#include <cstdlib>
#include <system_error>
#include <thread>
#include <vector>
#if defined(__linux__)
#include <fcntl.h>
#include <unistd.h>
#endif

namespace ovr {

vulkan::DmaBufExport::~DmaBufExport() {
#if defined(__linux__)
  if (fd >= 0)
    close(fd);
#endif
}

int vulkan::DmaBufExport::duplicate(VkDevice device, VkDeviceMemory memory) {
#if defined(__linux__)
  // Export does not synchronize GPU access. Each frame's completion and
  // external ownership protocol remain the responsibility of its lease.
  std::lock_guard lock(mutex);
  if (fd < 0) {
    auto getFd = reinterpret_cast<PFN_vkGetMemoryFdKHR>(
        vkGetDeviceProcAddr(device, "vkGetMemoryFdKHR"));
    if (!getFd)
      throw std::runtime_error("Vulkan external memory entry point unavailable");
    VkMemoryGetFdInfoKHR info{VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR};
    info.memory = memory;
    info.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
    int exported = -1;
    check(getFd(device, &info, &exported));
    fd = exported;
  }
  const int exported = fcntl(fd, F_DUPFD_CLOEXEC, 0);
  if (exported < 0)
    throw std::system_error(errno, std::generic_category(),
                            "Duplicate DMA-BUF export");
  return exported;
#else
  throw std::runtime_error("DMA-BUF export requires Linux");
#endif
}

auto VulkanBackend::Impl::readColor(const Buffer &source,
                                    std::span<uint8_t> destination,
                                    uint64_t completionValue) -> void {
  detail::WallProfile profile("vulkan-color-readback", completionValue);
  // A retained frame can be mapped from any consumer thread. Serialize the
  // reusable transfer without serializing frame ownership or publication.
  std::lock_guard lock(colorReadbackMutex);
  profile.mark("lock");
  if (failed)
    throw std::runtime_error("Renderer submission failed");
  auto &transfer = colorReadback;
  if (transfer.capacity < destination.size()) {
    Buffer next;
    buffer(next, destination.size(), VK_BUFFER_USAGE_TRANSFER_DST_BIT, true,
           true);
    destroy(transfer.staging);
    transfer.staging = next;
    transfer.capacity = destination.size();
  }
  if (!transfer.pool) {
    VkCommandPoolCreateInfo poolInfo{
        VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = family;
    check(vkCreateCommandPool(device, &poolInfo, nullptr, &transfer.pool));
  }
  if (!transfer.command) {
    VkCommandBufferAllocateInfo allocation{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    allocation.commandPool = transfer.pool;
    allocation.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocation.commandBufferCount = 1;
    check(vkAllocateCommandBuffers(device, &allocation, &transfer.command));
  } else {
    check(vkResetCommandBuffer(transfer.command, 0));
  }
  if (!transfer.fence) {
    VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    check(vkCreateFence(device, &fenceInfo, nullptr, &transfer.fence));
  }
  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  check(vkBeginCommandBuffer(transfer.command, &begin));
  VkBufferMemoryBarrier2 ownership{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  ownership.buffer = source.handle;
  ownership.size = VK_WHOLE_SIZE;
  const bool external = source.externalBuffer();
  ownership.srcQueueFamilyIndex =
      external ? VK_QUEUE_FAMILY_EXTERNAL : VK_QUEUE_FAMILY_IGNORED;
  ownership.dstQueueFamilyIndex = external ? family : VK_QUEUE_FAMILY_IGNORED;
  ownership.srcStageMask = external ? VK_PIPELINE_STAGE_2_NONE
                                    : VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  ownership.srcAccessMask =
      external ? VK_ACCESS_2_NONE : VK_ACCESS_2_MEMORY_WRITE_BIT;
  ownership.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  ownership.dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &ownership;
  vkCmdPipelineBarrier2(transfer.command, &dependency);
  VkBufferCopy copy{0, 0, destination.size()};
  vkCmdCopyBuffer(transfer.command, source.handle, transfer.staging.handle, 1,
                  &copy);
  if (external) {
    std::swap(ownership.srcQueueFamilyIndex, ownership.dstQueueFamilyIndex);
    ownership.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    ownership.srcAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
    ownership.dstStageMask = VK_PIPELINE_STAGE_2_NONE;
    ownership.dstAccessMask = VK_ACCESS_2_NONE;
    vkCmdPipelineBarrier2(transfer.command, &dependency);
  }
  VkMemoryBarrier2 host{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  host.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  host.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  host.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
  host.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
  dependency.bufferMemoryBarrierCount = 0;
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &host;
  vkCmdPipelineBarrier2(transfer.command, &dependency);
  check(vkEndCommandBuffer(transfer.command));
  profile.mark("prepare");
  check(vkResetFences(device, 1, &transfer.fence));
  VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  submit.commandBufferCount = 1;
  submit.pCommandBuffers = &transfer.command;
  // Same-family queues need a semaphore memory dependency, but no family
  // ownership transfer. Keep externally owned buffers on the existing path.
  const bool separate = colorReadbackQueue != queue && completionTimeline &&
                        completionValue && !external;
  VkTimelineSemaphoreSubmitInfo timeline{
      VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO};
  const VkPipelineStageFlags waitStage = VK_PIPELINE_STAGE_TRANSFER_BIT;
  if (separate) {
    timeline.waitSemaphoreValueCount = 1;
    timeline.pWaitSemaphoreValues = &completionValue;
    submit.pNext = &timeline;
    submit.waitSemaphoreCount = 1;
    submit.pWaitSemaphores = &completionTimeline;
    submit.pWaitDstStageMask = &waitStage;
  }
  VkResult status = submitQueue(submit, transfer.fence,
                               separate ? colorReadbackQueue : queue);
  profile.mark("submit");
  if (status == VK_SUCCESS)
    status = vkWaitForFences(device, 1, &transfer.fence, VK_TRUE, UINT64_MAX);
  if (status != VK_SUCCESS) {
    failed = true;
    // A failed host wait can leave the transfer pending. Drain before its
    // command buffer and staging allocation leave scope (device loss is
    // also safe to tear down).
    waitDeviceIdle();
    check(status);
  }
  profile.mark("wait");
  // A 720p frame is ~3.7 MB: one thread copies it in ~0.4 ms (Isaac Pyramid
  // reads every frame back). Split large copies over a few threads.
  // OVR_READBACK_COPY_THREADS=1 restores the single copy.
  static const unsigned copyThreads = [] {
    const char *value = std::getenv("OVR_READBACK_COPY_THREADS");
    const unsigned parsed = value ? unsigned(std::strtoul(value, nullptr, 10)) : 4u;
    return std::clamp(parsed, 1u, 16u);
  }();
  const auto *source_bytes = static_cast<const uint8_t *>(transfer.staging.mapped);
  const size_t total = destination.size();
  if (copyThreads > 1 && total >= (size_t(1) << 20)) {
    const size_t chunk = ((total + copyThreads - 1) / copyThreads + 4095) & ~size_t(4095);
    std::vector<std::thread> workers;
    workers.reserve(copyThreads - 1);
    for (size_t at = chunk; at < total; at += chunk) {
      const size_t bytes = std::min(chunk, total - at);
      workers.emplace_back([=] { std::memcpy(destination.data() + at, source_bytes + at, bytes); });
    }
    std::memcpy(destination.data(), source_bytes, std::min(chunk, total));
    for (auto &worker : workers)
      worker.join();
  } else {
    std::memcpy(destination.data(), source_bytes, total);
  }
  profile.mark("copy");
}

auto VulkanBackend::Impl::destroyDepthTarget(DepthTarget &target) -> void {
  for (auto view : target.layers)
    if (view)
      vkDestroyImageView(device, view, nullptr);
  destroy(target.image);
}

auto VulkanBackend::Impl::recycleDepthTarget(DepthTarget target) noexcept
    -> void {
  try {
    std::lock_guard lock(depthPoolMutex);
    if (target.ready && depthPool.size() < 8 &&
        target.image.allocationBytes <= 64ull * 1024 * 1024 - depthPoolBytes) {
      const auto bytes = target.image.allocationBytes;
      depthPool.push_back(std::move(target));
      depthPoolBytes += bytes;
      return;
    }
  } catch (...) {
  } // Recycling must never throw from a storage destructor.
  destroyDepthTarget(target);
}

auto VulkanBackend::Impl::takeDepthTarget(uint32_t w, uint32_t h,
                                          uint32_t count) -> DepthTarget {
  std::lock_guard lock(depthPoolMutex);
  for (auto it = depthPool.begin(); it != depthPool.end(); ++it) {
    if (it->width != w || it->height != h || it->count != count)
      continue;
    DepthTarget target = std::move(*it);
    depthPoolBytes -= target.image.allocationBytes;
    depthPool.erase(it);
    return target;
  }
  return {{}, {}, w, h, count, false};
}

auto VulkanBackend::Impl::readDepth(const Image &source, uint32_t w, uint32_t h,
                                    uint32_t layers,
                                    std::span<float> destination) -> void {
  if (failed)
    throw std::runtime_error("Renderer submission failed");
  if (destination.size() != size_t(w) * h * layers)
    throw std::invalid_argument("Retained depth size mismatch");
  auto &scratch = depthCapture;
  if (scratch.readbackCapacity < destination.size_bytes()) {
    Buffer next;
    buffer(next, destination.size_bytes(), VK_BUFFER_USAGE_TRANSFER_DST_BIT,
           true, true);
    destroy(scratch.readback);
    scratch.readback = next;
    scratch.readbackCapacity = destination.size_bytes();
  }
  check(vkResetCommandBuffer(scratch.command, 0));
  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  check(vkBeginCommandBuffer(scratch.command, &begin));
  barrier(scratch.command, source.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
          VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT,
          VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT, 0, 1,
          layers);
  VkBufferImageCopy copy{};
  copy.imageSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, layers};
  copy.imageExtent = {w, h, 1};
  vkCmdCopyImageToBuffer(scratch.command, source.handle,
                         VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                         scratch.readback.handle, 1, &copy);
  barrier(scratch.command, source.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT,
          VK_ACCESS_2_TRANSFER_READ_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, 0, 1, layers);
  VkMemoryBarrier2 host{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  host.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  host.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  host.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
  host.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
  VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dep.memoryBarrierCount = 1;
  dep.pMemoryBarriers = &host;
  vkCmdPipelineBarrier2(scratch.command, &dep);
  check(vkEndCommandBuffer(scratch.command));
  check(vkResetFences(device, 1, &scratch.fence));
  VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  submit.commandBufferCount = 1;
  submit.pCommandBuffers = &scratch.command;
  auto status = submitQueue(submit, scratch.fence);
  if (status == VK_SUCCESS)
    status = vkWaitForFences(device, 1, &scratch.fence, VK_TRUE, UINT64_MAX);
  if (status != VK_SUCCESS) {
    failed = true;
    waitDeviceIdle();
    check(status);
  }
  std::memcpy(destination.data(), scratch.readback.mapped,
              destination.size_bytes());
}

ExportedColor VulkanBackend::exportColor(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  auto &slot = p.slots[frame.slot];
  if (slot.gpuColor.externalType !=
      VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT)
    throw std::runtime_error("Vulkan OPAQUE_FD export is unsupported");
  if (!slot.captureGpu)
    throw std::invalid_argument("Frame did not request GPU capture");
  auto getFd = reinterpret_cast<PFN_vkGetMemoryFdKHR>(
      vkGetDeviceProcAddr(p.device, "vkGetMemoryFdKHR"));
  if (!getFd)
    throw std::runtime_error("Vulkan external memory entry point unavailable");
  VkMemoryGetFdInfoKHR info{VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR};
  info.memory = slot.gpuColor.memory;
  info.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
  ExportedColor output;
  output.allocationBytes = slot.gpuColor.allocationBytes;
  output.memoryTypeIndex = slot.gpuColor.memoryTypeIndex;
  output.pixelBytes = uint64_t(p.outputWidth) * p.outputHeight * 4;
  output.deviceUUID = p.deviceUUID;
  check(getFd(p.device, &info, &output.fd));
  return output;
}
ExportedColor VulkanColorStorage::exportMemory() const {
  if (!wait(UINT64_MAX))
    throw std::runtime_error("Retained color did not complete");
  if (!exportable ||
      buffer.externalType != VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT)
    throw std::runtime_error("Vulkan OPAQUE_FD export is unsupported");
  auto getFd = reinterpret_cast<PFN_vkGetMemoryFdKHR>(
      vkGetDeviceProcAddr(device, "vkGetMemoryFdKHR"));
  if (!getFd)
    throw std::runtime_error("Vulkan external memory entry point unavailable");
  VkMemoryGetFdInfoKHR info{VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR};
  info.memory = buffer.memory;
  info.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
  ExportedColor output;
  output.allocationBytes = buffer.allocationBytes;
  output.memoryTypeIndex = buffer.memoryTypeIndex;
  output.pixelBytes = pixelBytes;
  output.deviceUUID = deviceUUID;
  check(getFd(device, &info, &output.fd));
  return output;
}
ExportedDmaBuf VulkanColorStorage::exportDmaBuf() const {
  if (!wait(UINT64_MAX))
    throw std::runtime_error("Retained color did not complete");
  return exportDmaBufDeferred();
}
ExportedDmaBuf VulkanColorStorage::exportDmaBufDeferred() const {
  if (buffer.externalType != VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT ||
      !buffer.dmaBufExport)
    throw std::runtime_error("Vulkan DMA-BUF export is unsupported");
  ExportedDmaBuf output;
  output.width = width;
  output.height = height;
  output.rowPitchBytes = width * 4;
  output.drmFormat = 0x34324241u; // DRM_FORMAT_ABGR8888
  output.modifier = 0;            // DRM_FORMAT_MOD_LINEAR
  output.allocationBytes = buffer.allocationBytes;
  output.deviceUUID = deviceUUID;
  if (const auto &image = buffer.dmaBufImage) {
    output.rowPitchBytes = image->rowPitch;
    output.modifier = image->modifier;
    output.allocationBytes = image->allocationBytes;
    output.fd = image->descriptor.duplicate(device, image->memory);
  } else {
    output.fd = buffer.dmaBufExport->duplicate(device, buffer.memory);
  }
  return output;
}
std::shared_ptr<void> VulkanColorStorage::cachedExternalMapping() const {
  if (!wait(UINT64_MAX))
    throw std::runtime_error("Retained color did not complete");
  return buffer.externalMapping;
}
void VulkanColorStorage::cacheExternalMapping(std::shared_ptr<void> mapping) {
  buffer.externalMapping = std::move(mapping);
}
ColorBuffer VulkanBackend::retainColor(Frame frame) {
  waitView(frame);
  return retainColorDeferred(frame);
}
ColorBuffer VulkanBackend::retainColorDeferred(Frame frame) {
  auto &p = *impl;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  if (frame.slot >= frameCount || !frame.serial ||
      p.slots[frame.slot].serial != frame.serial ||
      frame.serial <= p.viewSwitchSerial)
    throw std::invalid_argument("Expired frame token");
  if (!p.completionTimeline)
    waitView(frame);
  auto &slot = p.slots[frame.slot];
  if (!slot.captureGpu)
    throw std::invalid_argument("Frame has no unconsumed GPU capture");
  // The deleter owns the device lifetime. Its pool contains only raw buffers,
  // so returning a buffer cannot create an ownership cycle.
  auto release = [owner = impl](VulkanColorStorage *snapshot) noexcept {
    auto &p = *owner;
    // Early release may block, but must never recycle a buffer still written by
    // the GPU. Wait before taking the pool lock. Ordinary fetched outputs have
    // already completed, so their wait is an atomic ready check.
    bool ready = true;
    if (snapshot->buffer.handle) {
      try {
        ready = snapshot->wait(UINT64_MAX);
      } catch (...) {
        ready = false;
      }
    }
    std::lock_guard lock(p.outputPoolMutex);
    // If completion observation failed, retain the allocation until the last
    // device owner tears down. Intrusive retirement allocates nothing and does
    // not race a submission thread by calling vkDeviceWaitIdle here.
    if (!ready) {
      snapshot->completion = {};
      snapshot->readback = {};
      snapshot->retiredNext = p.failedOutputs;
      p.failedOutputs = snapshot;
      return;
    }
    bool pooled = false;
    const auto bytes = snapshot->buffer.allocationBytes +
        (snapshot->buffer.dmaBufImage ? snapshot->buffer.dmaBufImage->allocationBytes : 0);
    if (snapshot->buffer.handle &&
        !snapshot->abandoned.load(std::memory_order_acquire) &&
        bytes <= p.outputPoolLimitBytes.load(std::memory_order_relaxed)) {
      const uint64_t budget = p.outputPoolLimitBytes.load(std::memory_order_relaxed);
      const uint64_t count = std::max<uint64_t>(frameCount * 8,
          p.outputPoolViews.load(std::memory_order_relaxed) * 2);
      while (!p.outputPool.empty() &&
             (p.outputPoolBytes + bytes > budget || p.outputPool.size() >= count)) {
        auto& oldest = p.outputPool.front().buffer;
        p.outputPoolBytes -= oldest.allocationBytes +
            (oldest.dmaBufImage ? oldest.dmaBufImage->allocationBytes : 0);
        p.destroy(oldest);
        p.outputPool.erase(p.outputPool.begin());
      }
      try {
        p.outputPool.push_back({snapshot->buffer, snapshot->width, snapshot->height});
        p.outputPoolBytes += bytes;
        pooled = true;
      } catch (...) {
      }
    }
    if (!pooled)
      p.destroy(snapshot->buffer);
    delete snapshot;
  };
  // Allocate the control block before detaching, preserving the slot if
  // allocation fails. The custom deleter tolerates the empty initial state.
  std::shared_ptr<VulkanColorStorage> snapshot(new VulkanColorStorage, release);
  snapshot->device = p.device;
  snapshot->pixelBytes = uint64_t(p.outputWidth) * p.outputHeight * 4;
  snapshot->width = p.outputWidth;
  snapshot->height = p.outputHeight;
  snapshot->deviceUUID = p.deviceUUID;
  snapshot->exportable = slot.gpuColor.externalType ==
                         VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
  snapshot->readback = [owner = impl, value = frame.serial](const Buffer &buffer,
                                      std::span<uint8_t> destination) {
    owner->readColor(buffer, destination, value);
  };
  if (p.completionTimeline) {
    snapshot->completion = [owner = impl,
                            value = frame.serial,
                            packed = slot.packedCompletion](uint64_t timeoutNs) {
      VkSemaphoreWaitInfo wait{VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO};
      wait.semaphoreCount = 1;
      wait.pSemaphores = &owner->completionTimeline;
      wait.pValues = &value;
      const VkResult status = vkWaitSemaphores(owner->device, &wait, timeoutNs);
      if (status == VK_TIMEOUT)
        return false;
      check(status);
      packed.validate(value);
      return true;
    };
  }
  snapshot->buffer = slot.gpuColor;
  slot.gpuColor = {};
  slot.captureGpu = false;
  slot.externalOwner = false;
  return ColorBuffer(std::move(snapshot));
}

} // namespace ovr
