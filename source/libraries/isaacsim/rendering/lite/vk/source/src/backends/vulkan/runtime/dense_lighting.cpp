// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "dense_audit.h"
#include "dense_audit_hdr.h"
#include "dense_brick_build.h"
#include "dense_brick_request.h"
#include "dense_bricks.h"
#include "dense_capture.h"
#include "dense_evaluate.h"
#include "dense_local.h"
#include "dense_local_bricks.h"
#include "dense_prepare.h"
#include "dense_residual.h"
#include "dense_resolve.h"
#include "dense_resolve_gi.h"
#include "dense_resolve_hdr.h"
#include "dense_resolve_probes.h"
#include "renderer_state.h"

namespace ovr {

void VulkanBackend::Impl::initPanels() {
  const uint32_t count = panelBricks ? 3 : 2;
  VkDescriptorSetLayoutBinding bindings[3]{};
  for (uint32_t i = 0; i < count; ++i)
    bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                   VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                   nullptr};
  VkDescriptorSetLayoutCreateInfo info{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  info.bindingCount = count;
  info.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &info, nullptr, &panelLayout));
  VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                            count * frameCount};
  VkDescriptorPoolCreateInfo pool{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = frameCount;
  pool.poolSizeCount = 1;
  pool.pPoolSizes = &size;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &panelPool));
  VkDescriptorSetAllocateInfo alloc{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
  alloc.descriptorPool = panelPool;
  alloc.descriptorSetCount = 1;
  alloc.pSetLayouts = &panelLayout;
  for (auto &slot : slots)
    check(vkAllocateDescriptorSets(device, &alloc, &slot.panelSet));
}

void VulkanBackend::Impl::destroyPanels() {
  for (auto &slot : slots) {
    destroy(slot.panelData);
    destroy(slot.panelCache);
    destroy(slot.panelStatistics);
    slot.panelReceivers.reset();
  }
  for (auto pipeline : {panelPrepare, panelEvaluate, densePunctual, denseMixed,
                        denseResidual, brickRequest, brickBuild})
    if (pipeline)
      vkDestroyPipeline(device, pipeline, nullptr);
  if (panelPool)
    vkDestroyDescriptorPool(device, panelPool, nullptr);
  if (panelLayout)
    vkDestroyDescriptorSetLayout(device, panelLayout, nullptr);
}

void VulkanBackend::Impl::selectPanelShader(VkShaderModuleCreateInfo &info,
                                            std::string_view name,
                                            bool capture) {
  std::span<const uint32_t> code;
  if (capture)
    code = dense_capture_spv;
  else if (name == "frag_resolve_probes_gi_mask_hdr_filterable")
    code = panelAuditPath ? std::span<const uint32_t>(dense_audit_spv)
                          : std::span<const uint32_t>(dense_resolve_probes_spv);
  else if (name == "frag_resolve_gi_mask_hdr_filterable")
    code = dense_resolve_gi_spv;
  else if (name == "frag_resolve")
    code = dense_resolve_spv;
  else if (name == "frag_resolve_hdr")
    code = panelAuditPath ? std::span<const uint32_t>(dense_audit_hdr_spv)
                          : std::span<const uint32_t>(dense_resolve_hdr_spv);
  else
    return;
  info.pCode = code.data();
  info.codeSize = code.size_bytes();
}

void VulkanBackend::Impl::preparePanels(Slot &slot, bool active,
                                        uint32_t cells) {
  // Per-slot ownership permits light edits and view resizes in flight.
  // The frame fence has retired all prior shader readers of this set.
  const auto pixels = VkDeviceSize(width) * height;
  const auto tiles = VkDeviceSize((width + 7) / 8) * ((height + 7) / 8);
  // dense/layout.glsl: header, plan, five indirect commands, prefix
  // indices and mask, panel bases and one 64-bit occupancy mask per tile.
  const auto metadata = 112 + 4096 * 4 + 128 * 4 + 1024 * 96 + 8 * tiles +
                        (denseLights ? 8 * sizeof(uint32_t) * cells : 0);
  active = active && 112 * pixels <= diffuseInstanceTransformRange &&
           metadata <= diffuseInstanceTransformRange;

  const char *frame =
      panelAuditPath ? std::getenv("OVR_DENSE_AUDIT_SERIAL") : nullptr;
  slot.panelAudit =
      active && panelAuditPath &&
      serial + 1 == (frame ? std::strtoull(frame, nullptr, 10) : 1);
  active = active && (!panelReference || slot.panelAudit);
  slot.panelActive = active;
  const VkDeviceSize sizes[]{active ? metadata : 32,
                             active ? 112 * pixels : 112};
  if (!slot.panelReceivers ||
      slot.panelAudit != bool(slot.panelReceivers->mapped) ||
      !slot.panelData.handle || sizes[0] != slot.panelBytes ||
      sizes[1] != slot.receiverBytes) {
    const auto usage =
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    // Reuse the same device-local scratch across submissions of equal
    // extent. Each in-flight descriptor owns a reference until retirement.
    // Host audit frames have dedicated storage for asynchronous readback.
    std::shared_ptr<Buffer> receivers;
    if (active && !slot.panelAudit)
      for (const auto &other : slots)
        if (other.receiverBytes == sizes[1] && other.panelReceivers &&
            !other.panelReceivers->mapped) {
          receivers = other.panelReceivers;
          break;
        }
    const bool shared = bool(receivers);
    if (!receivers) {
      receivers = std::shared_ptr<Buffer>(new Buffer, [this](Buffer *b) {
        destroy(*b);
        delete b;
      });
      buffer(*receivers, sizes[1], usage, slot.panelAudit, true);
    }
    slot.panelBytes = 0;
    destroy(slot.panelData);
    buffer(slot.panelData, sizes[0],
           usage | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
               VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
           false);
    slot.panelReceivers = std::move(receivers);
    Buffer *buffers[]{&slot.panelData, slot.panelReceivers.get()};
    for (uint32_t i = 0; i < 2; ++i) {
      VkDescriptorBufferInfo data{buffers[i]->handle, 0, sizes[i]};
      VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      write.dstSet = slot.panelSet;
      write.dstBinding = i;
      write.descriptorCount = 1;
      write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      write.pBufferInfo = &data;
      vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
    slot.panelBytes = sizes[0];
    slot.receiverBytes = sizes[1];
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,
                   "OVR dense rectangles active=%d metadata=%llu "
                   "receivers=%llu shared=%d\n",
                   active, (unsigned long long)sizes[0],
                   (unsigned long long)sizes[1], shared);
  }
  if (slot.panelStatsPending) {
    auto *stats = static_cast<const uint32_t *>(slot.panelStatistics.mapped);
    std::fprintf(
        stderr,
        "OVRDENSE kernel=%u eligible=%u implicit=%u indexed=%u runs=%u\n",
        stats[8], stats[5], stats[9], stats[10], stats[6]);
    if (panelBricks)
      std::fprintf(stderr,
                   "OVRBRICKS requested=%u hits=%u fallback=%u rejected=%u\n",
                   stats[0], stats[1], stats[2], stats[3]);
    slot.panelStatsPending = false;
  }
  if (!active)
    return;
  if (panelBricks && !slot.panelCache.handle) {
    // std430 header, 4096 request words and 4096 784-byte Brick records.
    constexpr VkDeviceSize bytes = 16 + 4096 * (4 + 784);
    buffer(slot.panelCache, bytes,
           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
               VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
               VK_BUFFER_USAGE_TRANSFER_DST_BIT,
           false);
    VkDescriptorBufferInfo data{slot.panelCache.handle, 0, bytes};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = slot.panelSet;
    write.dstBinding = 2;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.pBufferInfo = &data;
    vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
  }
  if (std::getenv("OVR_PROFILE_LOAD") && !slot.panelStatistics.handle)
    buffer(slot.panelStatistics, 48, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
  auto create = [&](VkPipeline &pipeline, std::span<const uint32_t> code,
                    uint32_t id = UINT32_MAX, VkBool32 value = VK_FALSE) {
    if (pipeline)
      return;
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    info.pCode = code.data();
    info.codeSize = code.size_bytes();
    VkShaderModule module{};
    check(vkCreateShaderModule(device, &info, nullptr, &module));
    VkComputePipelineCreateInfo compute{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    compute.layout = layout;
    compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    compute.stage.module = module;
    compute.stage.pName = "main";
    VkSpecializationMapEntry entry{id, 0, sizeof(value)};
    VkSpecializationInfo constants{1, &entry, sizeof(value), &value};
    if (id != UINT32_MAX)
      compute.stage.pSpecializationInfo = &constants;
    auto status = vkCreateComputePipelines(device, pipelineCache->handle(), 1,
                                           &compute, nullptr, &pipeline);
    vkDestroyShaderModule(device, module, nullptr);
    check(status);
  };
  create(panelPrepare, dense_prepare_spv, 0, denseLights);
  if (denseLights) {
    // Constant 1 is evaluateAreaLights. Keep the LTC code out of the
    // punctual kernel and the general BRDF out of the grouped panel one.
    auto local = panelBricks ? std::span<const uint32_t>(dense_local_bricks_spv)
                             : std::span<const uint32_t>(dense_local_spv);
    create(densePunctual, local, 1, VK_FALSE);
    create(denseMixed, local, 1, VK_TRUE);
    create(denseResidual, dense_residual_spv);
  }
  if (panelBricks) {
    create(brickRequest, dense_brick_request_spv);
    create(brickBuild, dense_brick_build_spv, 1, VK_TRUE);
    create(panelEvaluate, dense_bricks_spv);
  } else
    create(panelEvaluate, dense_evaluate_spv);
}

void VulkanBackend::Impl::recordBricks(VkCommandBuffer cmd,
                                       uint32_t slotIndex) {
  auto &slot = slots[slotIndex];
  // The CPU light revision covers the packed records and photometric table.
  // A different GPU common suffix is independently rejected on lookup.
  constexpr VkDeviceSize requests = 16 + 4096 * 4;
  vkCmdFillBuffer(
      cmd, slot.panelCache.handle, 0,
      slot.panelRevision == lightRevision ? requests : VK_WHOLE_SIZE, 0);
  const auto compute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  const auto transfer = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  auto sync = [&](VkPipelineStageFlags2 src, VkPipelineStageFlags2 dst) {
    VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    barrier.srcStageMask = src;
    barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
    barrier.dstStageMask = dst;
    barrier.dstAccessMask =
        VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.memoryBarrierCount = 1;
    info.pMemoryBarriers = &barrier;
    vkCmdPipelineBarrier2(cmd, &info);
  };
  sync(transfer | compute, compute);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, brickRequest);
  vkCmdDispatch(cmd, (width + 7) / 8, (height + 7) / 8, 1);
  sync(compute, compute);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, brickBuild);
  vkCmdDispatch(cmd, 4096, 1, 1);
  sync(compute, compute);
}

void VulkanBackend::Impl::readPanelAudit(Slot &slot) {
  // Diagnostics are synchronous and excluded from performance measurements.
  check(vkWaitForFences(device, 1, &slot.fence, VK_TRUE, UINT64_MAX));
  auto *out = std::fopen(panelAuditPath, "wb");
  if (!out)
    throw std::runtime_error("Cannot create OVR_DENSE_AUDIT output");
  const uint32_t header[]{width, height, 7, 1};
  bool ok =
      std::fwrite(header, sizeof(header), 1, out) == 1 &&
      std::fwrite(slot.panelReceivers->mapped, slot.receiverBytes, 1, out) == 1;
  if (std::fclose(out) != 0 || !ok)
    throw std::runtime_error("Failed to write dense lighting audit");
}
} // namespace ovr
