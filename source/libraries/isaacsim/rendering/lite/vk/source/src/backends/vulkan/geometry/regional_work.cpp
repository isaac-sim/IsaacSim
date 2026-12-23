// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_work.h"
#include "regional_work_comp.h"
#include "regional_work_classes_comp.h"
#include "regional_work_masks_comp.h"
#include "regional_work_masks_classes_comp.h"
#include "regional_work_masks_hiz_comp.h"
#include "regional_work_masks_classes_hiz_comp.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <ovr/geometry_regional_lod.h>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {

template<class Factory>
auto profileCreation(const char* variant, bool classified, uint32_t pipelines,
                     Factory create) {
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  const auto started = profile ? std::chrono::steady_clock::now()
                              : std::chrono::steady_clock::time_point{};
  const auto report = [&](bool success) {
    if (profile)
      // pipelines is the requested factory size, including on partial failure.
      std::fprintf(stderr, "OVRCOMPUTECREATE role=regional-work variant=%s "
          "classified=%u pipelines=%u success=%u create_ms=%.3f\n",
          variant, unsigned(classified), pipelines, unsigned(success),
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - started).count());
  };
  try {
    auto result = create();
    report(true);
    return result;
  } catch (...) {
    report(false);
    throw;
  }
}
struct Push {
  std::array<float, 16> matrix;
  std::array<float, 4> pixels;
  std::array<uint32_t, 4> limits;
};
struct ClassifiedPush { Push base; std::array<uint32_t, 4> classes; };
static_assert(sizeof(ClassifiedPush) == 112);
static_assert(sizeof(Push) == 96 && sizeof(Instance) == 52 * sizeof(float));
static_assert(offsetof(Instance, transform) == 0);
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source,
             VkAccessFlags access, VkPipelineStageFlags target,
             VkAccessFlags targetAccess) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = access;
  b.dstAccessMask = targetAccess;
  vkCmdPipelineBarrier(cmd, source, target, 0, 1, &b, 0, nullptr, 0, nullptr);
}
void computeBarrier(VkCommandBuffer cmd) {
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
              VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
}
} // namespace
std::array<VkDeviceSize, 3> RegionalWork::scratchBytes(Limits limits) {
  // Bounds keep all atomic reservation counters below uint32 overflow even if
  // every visited leaf emits the maximum supported 64 clusters on every round.
  constexpr uint32_t cap = 1u << 20;
  if (limits.requests > cap || !limits.frontierCapacity ||
      limits.frontierCapacity > cap || !limits.clusterCapacity ||
      limits.clusterCapacity > cap || !limits.rounds || limits.rounds > 32 ||
      (limits.gpuRequestCount && !limits.selectionMasks))
    throw std::invalid_argument("Invalid regional GPU work limits");
  if (limits.selectionMasks && (!limits.maskWords || limits.maskWords > (4u << 20) ||
      uint64_t(limits.maskSpecificationFirst) + limits.requests > UINT32_MAX))
    throw std::invalid_argument("Invalid regional selection mask limits");
  return {VkDeviceSize(limits.frontierCapacity) * 16,
          VkDeviceSize(maskFirstWord(limits) + (limits.selectionMasks ? limits.maskWords : 0u)) * 4,
          limits.selectionMasks
              ? VkDeviceSize(uint64_t(limits.maskSpecificationFirst) + limits.requests) * 16
              : VkDeviceSize(limits.clusterCapacity) * 16};
}
RegionalWork::RegionalWork(VkPhysicalDevice physical, VkDevice device)
    : physical_(physical), device_(device),
      program_(physical, device, regional_work_comp_spv, 6, sizeof(Push)) {
  static_assert(BindingCount == ComputeProgram::bindingCount);
}
RegionalWork::~RegionalWork() = default;
void RegionalWork::prepare(
    unsigned index,
    const std::array<VkDescriptorBufferInfo, BindingCount> &buffers,
    Limits limits, const GpuTransformClasses& classes) {
  auto &slot = slots_.at(index);
  slot.ready = false;
  slot.occlusionReady = false;
  const auto bytes = scratchBytes(limits);
  if (limits.selectionMasks) {
    auto &selected = limits.transformClasses ? classifiedMaskProgram_ : maskProgram_;
    if (!selected)
      selected = profileCreation("masks", limits.transformClasses, 4, [&] {
        return std::make_unique<ComputeProgram>(physical_, device_,
          limits.transformClasses ? std::span<const uint32_t>(regional_work_masks_classes_comp_spv)
                                  : std::span<const uint32_t>(regional_work_masks_comp_spv),
          4, sizeof(ClassifiedPush), BindingCount + uint32_t(limits.transformClasses));
      });
  } else if (limits.transformClasses && !classifiedProgram_)
    classifiedProgram_ = profileCreation("pairs", true, 6, [&] {
      return std::make_unique<ComputeProgram>(
        physical_, device_, regional_work_classes_comp_spv, 6,
        sizeof(ClassifiedPush), BindingCount + 1);
    });
  auto &program = limits.selectionMasks
      ? (limits.transformClasses ? *classifiedMaskProgram_ : *maskProgram_)
      : limits.transformClasses ? *classifiedProgram_ : program_;
  if ((std::max(
           {limits.requests, limits.frontierCapacity,
            limits.selectionMasks ? 0u : limits.clusterCapacity}) +
       63) /
          64 >
      program_.limits.maxComputeWorkGroupCount[0])
    throw std::length_error("Regional GPU dispatch exceeds device limits");
  for (const auto &buffer : buffers)
    if (!buffer.buffer || !buffer.range || buffer.range == VK_WHOLE_SIZE ||
        buffer.range > program_.limits.maxStorageBufferRange ||
        buffer.offset % program_.limits.minStorageBufferOffsetAlignment ||
        buffer.offset > UINT64_MAX - buffer.range)
      throw std::invalid_argument(
          "Invalid regional GPU buffer range/alignment");
  if (buffers[Nodes].range < sizeof(geometry::LodRegionNode) ||
      buffers[Groups].range < sizeof(geometry::LodRegionGroup) ||
      buffers[Clusters].range < sizeof(geometry::LodRegionCluster) ||
      buffers[Requests].range <
          VkDeviceSize(limits.requests) * sizeof(Request) ||
      buffers[Instances].range < sizeof(Instance))
    throw std::invalid_argument("Incomplete regional GPU input buffers");
  for (unsigned i = 0; i < 3; ++i)
    if (buffers[Frontiers + i].range < bytes[i])
      throw std::length_error("Insufficient regional GPU scratch capacity");
  if (buffers[Control].offset % sizeof(uint32_t))
    throw std::invalid_argument("Unaligned regional GPU control commands");
  // Aliased scratch can overwrite inputs or another queue before the next
  // dispatch. Suballocations in one buffer are permitted when disjoint.
  for (unsigned i = 0; i < BindingCount; ++i)
    for (unsigned j = 0; j < i; ++j)
      if ((i == Frontiers || i == Control || j == Frontiers || j == Control ||
           (!limits.selectionMasks && (i == Work || j == Work))) &&
          buffers[i].buffer == buffers[j].buffer &&
          buffers[i].offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < buffers[i].offset + buffers[i].range)
        throw std::invalid_argument("Overlapping regional GPU scratch ranges");
  if (limits.transformClasses) {
    const auto& flags = classes.flags;
    const auto count = buffers[Instances].range / sizeof(Instance);
    if (!flags.buffer || flags.range == VK_WHOLE_SIZE ||
        flags.range < count * sizeof(uint32_t) ||
        flags.range > program.limits.maxStorageBufferRange ||
        flags.offset % program.limits.minStorageBufferOffsetAlignment ||
        flags.offset > UINT64_MAX - flags.range || classes.firstGpuInstance > count)
      throw std::invalid_argument("Invalid regional GPU transform classes");
    for (unsigned i = Frontiers; i < (limits.selectionMasks ? Work : BindingCount); ++i)
      if (flags.buffer == buffers[i].buffer &&
          flags.offset < buffers[i].offset + buffers[i].range &&
          buffers[i].offset < flags.offset + flags.range)
        throw std::invalid_argument("Overlapping regional GPU class scratch");
  }
  std::array<VkWriteDescriptorSet, BindingCount + 1> writes{};
  for (uint32_t i = 0; i < BindingCount; ++i) {
    auto &w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = program.sets[index];
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = &buffers[i];
  }
  if (limits.transformClasses) {
    auto& w = writes[BindingCount];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = program.sets[index]; w.dstBinding = BindingCount;
    w.descriptorCount = 1; w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = &classes.flags;
  }
  vkUpdateDescriptorSets(device_, BindingCount + uint32_t(limits.transformClasses),
                         writes.data(), 0, nullptr);
  slot.buffers = buffers;
  slot.control = buffers[Control];
  slot.limits = limits;
  slot.transformClasses = classes;
  slot.ready = true;
}
bool RegionalWork::prepareOcclusion(unsigned index,
                                    VkDescriptorSetLayout hierarchyLayout) {
  auto& slot = slots_.at(index);
  slot.occlusionReady = false;
  if (!slot.ready || !slot.limits.selectionMasks || !hierarchyLayout)
    return false;
  if (hierarchyLayout_ && hierarchyLayout_ != hierarchyLayout)
    throw std::invalid_argument("Changed regional work hierarchy layout");
  const auto classified = uint32_t(slot.limits.transformClasses);
  if (hizUnavailable_[classified]) return false;
  const auto bindings = BindingCount + classified;
  const auto& l = program_.limits;
  if (l.maxPerStageDescriptorStorageBuffers < bindings ||
      l.maxDescriptorSetStorageBuffers < bindings ||
      l.maxPerStageDescriptorSampledImages < 1 || l.maxDescriptorSetSampledImages < 1 ||
      l.maxPerStageDescriptorSamplers < 1 || l.maxDescriptorSetSamplers < 1 ||
      l.maxPerStageResources < bindings + 1 || l.maxBoundDescriptorSets < 2) {
    hizUnavailable_[classified] = true;
    return false;
  }
  auto& selected = classified ? classifiedMaskHizProgram_ : maskHizProgram_;
  try {
    if (!selected)
      selected = profileCreation("masks-hiz", classified, 4, [&] {
        return std::make_unique<ComputeProgram>(physical_, device_,
          classified ? std::span<const uint32_t>(regional_work_masks_classes_hiz_comp_spv)
                     : std::span<const uint32_t>(regional_work_masks_hiz_comp_spv),
          4, sizeof(ClassifiedPush), bindings, VK_NULL_HANDLE, hierarchyLayout);
      });
  } catch (const ComputeProgram::Unavailable&) {
    hizUnavailable_[classified] = true;
    return false;
  } catch (const std::bad_alloc&) {
    hizUnavailable_[classified] = true;
    return false;
  }
  hierarchyLayout_ = hierarchyLayout;
  std::array<VkWriteDescriptorSet, BindingCount + 1> writes{};
  for (uint32_t i = 0; i < bindings; ++i) {
    auto& w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = selected->sets[index]; w.dstBinding = i;
    w.descriptorCount = 1; w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = i < BindingCount ? &slot.buffers[i] : &slot.transformClasses.flags;
  }
  vkUpdateDescriptorSets(device_, bindings, writes.data(), 0, nullptr);
  slot.occlusionReady = true;
  return true;
}
void RegionalWork::record(VkCommandBuffer cmd, unsigned index,
                          const Camera &camera, VkDescriptorSet hierarchy) const {
  const auto &slot = slots_.at(index);
  const auto limits = slot.limits;
  const bool occlusion = hierarchy && slot.occlusionReady;
  if (!slot.ready || !std::isfinite(camera.width) ||
      !std::isfinite(camera.height) || !std::isfinite(camera.pixelError) ||
      camera.width <= 0 || camera.height <= 0 || camera.pixelError < 0 ||
      (occlusion && (camera.width < 1 || camera.height < 1 ||
                     double(camera.width) > double(INT32_MAX) ||
                     double(camera.height) > double(INT32_MAX))) ||
      !std::all_of(
          camera.viewProjection.begin(), camera.viewProjection.end(),
          [](float f) { return std::isfinite(f); }))
    throw std::invalid_argument(
        "Invalid regional GPU camera or unprepared slot");
  const auto& program = occlusion
      ? (limits.transformClasses ? *classifiedMaskHizProgram_ : *maskHizProgram_)
      : limits.selectionMasks
      ? (limits.transformClasses ? *classifiedMaskProgram_ : *maskProgram_)
      : limits.transformClasses ? *classifiedProgram_ : program_;
  if (limits.gpuRequestCount) {
    // Admission initialized counters/status/masks and the compact request
    // count. Clearing Control here would erase those GPU-produced inputs.
    computeBarrier(cmd);
  } else {
    const auto bytes = scratchBytes(limits);
    vkCmdFillBuffer(cmd, slot.control.buffer, slot.control.offset, bytes[1], 0);
    barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  }
  ClassifiedPush completePush{{
      camera.viewProjection,
      {camera.width, camera.height, camera.pixelError, float(limits.gpuRequestCount)},
      {limits.requests, limits.frontierCapacity, limits.clusterCapacity, 0}},
      {slot.transformClasses.firstGpuInstance, uint32_t(slot.transformClasses.cullCollapsed),
       limits.maskSpecificationFirst, limits.maskWords}};
  auto& push = completePush.base;
  const VkDescriptorSet sets[]{program.sets[index], hierarchy};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program.layout,
                          0, occlusion ? 2u : 1u, sets, 0, nullptr);
  auto bind = [&](uint32_t phase) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      program.pipelines[phase]);
    vkCmdPushConstants(cmd, program.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       limits.transformClasses || limits.selectionMasks ? sizeof(completePush) : sizeof(push),
                       &completePush);
  };
  auto schedule = [&](uint32_t queue) {
    push.limits[3] = queue;
    bind(1);
    vkCmdDispatch(cmd, 1, 1, 1);
    computeBarrier(cmd);
  };
  auto indirect = [&](uint32_t phase) {
    bind(phase);
    vkCmdDispatchIndirect(cmd, slot.control.buffer,
                          slot.control.offset + 4 * sizeof(uint32_t));
    computeBarrier(cmd);
  };
  bind(0);
  vkCmdDispatch(cmd, (limits.requests + 63) / 64, 1, 1);
  computeBarrier(cmd);
  for (uint32_t round = 0; round < limits.rounds; ++round) {
    schedule(round % 2);
    indirect(2);
  }
  schedule(limits.rounds % 2);
  indirect(3); // Incomplete instances must fall back.
  if (!limits.selectionMasks) {
    schedule(2);
    indirect(4); // Remove every partial result belonging to failures.
    bind(5);
    vkCmdDispatch(cmd, 1, 1, 1);
  }
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
}
} // namespace ovr::detail
