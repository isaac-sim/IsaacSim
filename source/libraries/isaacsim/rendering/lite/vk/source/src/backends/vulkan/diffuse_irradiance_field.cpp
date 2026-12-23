// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "diffuse_irradiance_field.h"
#include "diffuse_irradiance_fused_comp.h"
#include "diffuse_irradiance_integrate_comp.h"
#include "diffuse_irradiance_schedule_comp.h"
#include "diffuse_irradiance_source_comp.h"
#include "diffuse_irradiance_trace_comp.h"
#include "diffuse_transport_fused_comp.h"
#include "diffuse_transport_integrate_comp.h"
#include "diffuse_transport_schedule_comp.h"
#include "diffuse_transport_source_comp.h"
#include "diffuse_transport_trace_comp.h"
#include "shader_material_variants.h"
#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Diffuse irradiance Vulkan error " +
                             std::to_string(result));
}
// The first four modules own staged scheduling, visibility, source evaluation
// and integration. The final module is the unfactored fused reference path.
constexpr std::array<std::span<const uint32_t>, 5> irradianceShaders{
    diffuse_irradiance_schedule_comp_spv,
    diffuse_irradiance_trace_comp_spv,
    diffuse_irradiance_source_comp_spv,
    diffuse_irradiance_integrate_comp_spv,
    diffuse_irradiance_fused_comp_spv};
constexpr std::array<std::span<const uint32_t>, 5> transportShaders{
    diffuse_transport_schedule_comp_spv,
    diffuse_transport_trace_comp_spv,
    diffuse_transport_source_comp_spv,
    diffuse_transport_integrate_comp_spv,
    diffuse_transport_fused_comp_spv};
constexpr VkDeviceSize headerBytes = diffuse_layout::headerBytes;
} // namespace
DiffuseIrradianceField::DiffuseIrradianceField(VkPhysicalDevice physical, VkDevice device,
                                               VkPipelineLayout layout, VkPipelineCache cache,
                                               DiffuseIrradianceOptions options,
                                               uint32_t frameCount)
    : physical_(physical), device_(device), layout_(layout), cache_(cache), schedule_(options),
      options_(schedule_.options()) {
  if (frameCount > 32)
    throw std::invalid_argument("Diffuse irradiance supports at most 32 frames in flight");
  bytes_ = diffuse_layout::fieldBytes(options_.axis);
  VkPhysicalDeviceProperties properties{};
  vkGetPhysicalDeviceProperties(physical_, &properties);
  if (bytes_ > properties.limits.maxStorageBufferRange)
    throw std::runtime_error(
        "Diffuse irradiance exceeds device storage-buffer range");
  dependencyBytes_ = diffuse_layout::dependencyBytes(
      options_.axis, objectCapacity_, options_.stagedUpdates, schedule_.cellCapacity());
  if (options_.lightBounces > 1)
    transportBytes_ = VkDeviceSize(options_.axis) * options_.axis * options_.axis *
                      diffuse_layout::transportProbeBytes;
  if (dependencyBytes_ > properties.limits.maxStorageBufferRange ||
      transportBytes_ > properties.limits.maxStorageBufferRange)
    throw std::runtime_error("Diffuse irradiance buffer exceeds device storage range");
  if (schedule_.profiling()) snapshots_.resize(frameCount);
  {
    timestampPeriod_ = properties.limits.timestampPeriod;
    VkQueryPoolCreateInfo q{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    q.queryType = VK_QUERY_TYPE_TIMESTAMP;
    q.queryCount = frameCount * 2;
    if (timestampPeriod_ > 0 && vkCreateQueryPool(device_, &q, nullptr, &updateQueries_) != VK_SUCCESS)
      updateQueries_ = VK_NULL_HANDLE;
    q.queryCount = frameCount * 24;
    if (std::getenv("OVR_PROFILE_GI_SCHEDULE") && timestampPeriod_ > 0 &&
        vkCreateQueryPool(device_, &q, nullptr, &scheduleQueries_) != VK_SUCCESS)
      scheduleQueries_ = VK_NULL_HANDLE;
  }
  // Disabled GI still appears in the shared shader descriptor ABI. Keep a
  // valid empty header, not the full probe/dependency/transport allocations.
  // Retain it until destruction: queued inactive frames can still reference it.
  placeholder_ = allocate(VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, headerBytes);
  std::memset(placeholder_.mapped, 0, headerBytes);
}

bool usesBoundedCameraGather(const DiffuseIrradianceOptions &options) {
  if (options.connectivity != DiffuseConnectivity::FilteredMeshWitness)
    return false;
  const char *setting = std::getenv("OVR_GI_BOUNDED_PROBE_SHADING");
  return setting && !std::strcmp(setting, "1");
}

auto DiffuseIrradianceField::createPipelines(bool common) const -> Pipelines {
  Pipelines result{};
  try {
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    VkComputePipelineCreateInfo create{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = layout_;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    create.stage.pName = "main";
    uint32_t flags[]{uint32_t(schedule_.profiling()), uint32_t(options_.cooperativeDependencies), 0,
                     uint32_t(options_.stagedUpdates),
                     uint32_t(options_.connectivity == DiffuseConnectivity::CellCandidates),
                     options_.candidatesPerCell, uint32_t(options_.hierarchicalCandidates),
                     options_.sourceLightSamples, uint32_t(options_.reuseRays),
                     uint32_t(options_.stagedUpdates && options_.reuseRays), options_.lightBounces,
                     // OVR_GI_SUN_MAPS=1: sun visibility at probe hits from the cascade
                     // maps where they cover the hit (guide H25). Opt-in: the map lookup
                     // under-shadows contact areas against rays (normal_map 7.9% -> 8.7%
                     // outliers) and, with H26's retention, saves nothing on Moore Lane.
                     uint32_t(std::getenv("OVR_GI_SUN_MAPS") &&
                              std::strcmp(std::getenv("OVR_GI_SUN_MAPS"), "1") == 0),
                     // OVR_GI_BOUNCE_TAIL=r: extrapolate transport orders past the last as
                     // a geometric series with the per-probe ratio capped at r (0 off).
                     [] {
                       const char *value = std::getenv("OVR_GI_BOUNCE_TAIL");
                       const float tail =
                           value ? std::clamp(std::strtof(value, nullptr), 0.f, .95f) : 0.f;
                       uint32_t bits;
                       std::memcpy(&bits, &tail, sizeof(bits));
                       return bits;
                     }(), uint32_t(usesBoundedCameraGather(options_))};
    const VkSpecializationMapEntry entries[]{
        {50, 0, sizeof(uint32_t)}, {55, sizeof(uint32_t), sizeof(uint32_t)},
        {54, 2 * sizeof(uint32_t), sizeof(uint32_t)},
        {56, 3 * sizeof(uint32_t), sizeof(uint32_t)},
        {57, 4 * sizeof(uint32_t), sizeof(uint32_t)},
        {58, 5 * sizeof(uint32_t), sizeof(uint32_t)},
        {60, 6 * sizeof(uint32_t), sizeof(uint32_t)},
        {61, 7 * sizeof(uint32_t), sizeof(uint32_t)},
        {62, 8 * sizeof(uint32_t), sizeof(uint32_t)},
        {63, 9 * sizeof(uint32_t), sizeof(uint32_t)},
        {64, 10 * sizeof(uint32_t), sizeof(uint32_t)},
        {66, 11 * sizeof(uint32_t), sizeof(uint32_t)},
        {69, 12 * sizeof(uint32_t), sizeof(uint32_t)},
        {78, 13 * sizeof(uint32_t), sizeof(uint32_t)}};
    const VkSpecializationInfo specialization{uint32_t(std::size(entries)), entries, sizeof(flags), flags};
    create.stage.pSpecializationInfo = &specialization;
    const char *initProfile = std::getenv("OVR_PROFILE_VK_INIT");
    for (uint32_t stage = 0; stage < (options_.stagedUpdates ? 4u : 1u);
         ++stage) {
      auto code = (options_.lightBounces > 1
                       ? transportShaders
                       : irradianceShaders)[options_.stagedUpdates ? stage : 4];
      if (common)
        code = commonMaterialShader(code);
      shader.codeSize = code.size_bytes();
      shader.pCode = code.data();
      VkShaderModule module{};
      check(vkCreateShaderModule(device_, &shader, nullptr, &module));
      create.stage.module = module;
      flags[2] = stage;
      const auto start = std::chrono::steady_clock::now();
      const auto status = vkCreateComputePipelines(device_, cache_, 1, &create,
                                                   nullptr, &result[stage]);
      if (initProfile && std::strcmp(initProfile, "0"))
        std::fprintf(
            stderr, "OVRGIINIT orders=%u stage=%u common=%u pipeline_ms=%.3f\n",
            options_.lightBounces, stage, unsigned(common),
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start)
                .count());
      vkDestroyShaderModule(device_, module, nullptr);
      check(status);
    }
  } catch (...) {
    for (auto pipeline : result)
      if (pipeline)
        vkDestroyPipeline(device_, pipeline, nullptr);
    throw;
  }
  return result;
}
bool DiffuseIrradianceField::prepareMaterials(bool common, bool provisional) {
  if (!pipelines_[common].prepare(device_, provisional, [this, common] {
        return createPipelines(common);
      }))
    return false;
  if (commonMaterials_ != common) {
    commonMaterials_ = common;
    invalidate();
  }
  return true;
}
DiffuseIrradianceField::~DiffuseIrradianceField() { destroy(); }
DiffuseIrradianceField::Buffer
DiffuseIrradianceField::allocate(VkBufferUsageFlags usage, bool mapped,
                                 VkDeviceSize bytes) {
  if (!bytes)
    bytes = bytes_;
  VkPhysicalDeviceProperties properties{};
  vkGetPhysicalDeviceProperties(physical_, &properties);
  if (bytes > properties.limits.maxStorageBufferRange)
    throw std::runtime_error(
        "Diffuse irradiance buffer exceeds device storage range");
  Buffer result;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = usage;
    check(vkCreateBuffer(device_, &create, nullptr, &result.handle));
    VkMemoryRequirements requirements{};
    vkGetBufferMemoryRequirements(device_, result.handle, &requirements);
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    auto flags = mapped ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                              VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                        : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = UINT32_MAX;
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
      if ((requirements.memoryTypeBits & (1u << i)) &&
          (memory.memoryTypes[i].propertyFlags & flags) == flags) {
        type = i;
        break;
      }
    if (type == UINT32_MAX)
      throw std::runtime_error("No diffuse irradiance memory type");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &result.memory));
    check(vkBindBufferMemory(device_, result.handle, result.memory, 0));
    if (mapped)
      check(vkMapMemory(device_, result.memory, 0, bytes, 0, &result.mapped));
  } catch (...) {
    release(result);
    throw;
  }
  return result;
}
void DiffuseIrradianceField::release(Buffer &buffer) {
  if (buffer.mapped)
    vkUnmapMemory(device_, buffer.memory);
  if (buffer.handle)
    vkDestroyBuffer(device_, buffer.handle, nullptr);
  if (buffer.memory)
    vkFreeMemory(device_, buffer.memory, nullptr);
  buffer = {};
}
void DiffuseIrradianceField::destroy() {
  if (updateQueries_)
    vkDestroyQueryPool(device_, updateQueries_, nullptr);
  updateQueries_ = VK_NULL_HANDLE;
  if (scheduleQueries_)
    vkDestroyQueryPool(device_, scheduleQueries_, nullptr);
  scheduleQueries_ = VK_NULL_HANDLE;
  for (auto &pipelines : pipelines_)
    pipelines.reset();
  for (auto &buffer : snapshots_)
    release(buffer);
  release(placeholder_);
  release(field_);
  release(dependency_);
  release(transport_);
  for (auto &retired : retired_)
    release(retired.buffer);
}
void DiffuseIrradianceField::bind(VkDescriptorSet lighting) {
  VkDescriptorBufferInfo info{field_.handle ? field_.handle : placeholder_.handle,
                              0, field_.handle ? bytes_ : headerBytes};
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstSet = lighting;
  write.dstBinding = 21;
  write.descriptorCount = 1;
  write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  write.pBufferInfo = &info;
  vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
  bindDependencies(lighting);
  if (transportBytes_) {
    const VkDescriptorBufferInfo transportInfo{
        transport_.handle ? transport_.handle : placeholder_.handle, 0,
        transport_.handle ? transportBytes_ : headerBytes};
    write.dstBinding = 40;
    write.pBufferInfo = &transportInfo;
    vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
  }
}
void DiffuseIrradianceField::bindDependencies(VkDescriptorSet lighting) {
  VkDescriptorBufferInfo info{
      dependency_.handle ? dependency_.handle : placeholder_.handle, 0,
      dependency_.handle ? dependencyBytes_ : headerBytes};
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstSet = lighting;
  write.dstBinding = 22;
  write.descriptorCount = 1;
  write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  write.pBufferInfo = &info;
  vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
}
void DiffuseIrradianceField::allocateResources(uint32_t objects) {
  // Initialize directly at the current scene capacity. Do not allocate a
  // one-object dependency arena only to replace it on the same first frame.
  const uint32_t capacity = std::max(1u, objects);
  const auto dependencies = diffuse_layout::dependencyBytes(
      options_.axis, capacity, options_.stagedUpdates, schedule_.cellCapacity());
  Buffer field, dependency, transport;
  std::vector<Buffer> snapshots(snapshots_.size());
  constexpr auto usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                         VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                         VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                         VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
  try {
    field = allocate(usage);
    dependency = allocate(usage, false, dependencies);
    if (transportBytes_)
      transport = allocate(VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false, transportBytes_);
    for (auto &snapshot : snapshots)
      snapshot = allocate(VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, bytes_ + 16);
  } catch (...) {
    release(field);
    release(dependency);
    release(transport);
    for (auto &snapshot : snapshots)
      release(snapshot);
    throw;
  }
  field_ = field;
  dependency_ = dependency;
  transport_ = transport;
  snapshots_ = std::move(snapshots);
  dependencyBytes_ = dependencies;
  objectCapacity_ = capacity;
}
void DiffuseIrradianceField::prepare(uint32_t slot, VkDescriptorSet lighting,
                                     uint32_t objects) {
  if (!field_.handle)
    allocateResources(objects);
  if (objects > objectCapacity_) {
    const auto capacity =
        std::max(uint64_t(objects), uint64_t(objectCapacity_) * 2);
    if (capacity > UINT32_MAX)
      throw std::runtime_error("Diffuse dependency object count overflow");
    const auto bytes = diffuse_layout::dependencyBytes(
        options_.axis, uint32_t(capacity), options_.stagedUpdates, schedule_.cellCapacity());
    auto next = allocate(VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                             VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                             VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                             VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                         false, bytes);
    try {
      retired_.push_back({dependency_, dependencySlots_});
    } catch (...) {
      release(next);
      throw;
    }
    dependency_ = next;
    dependencySlots_ = 0;
    dependencyBytes_ = bytes;
    objectCapacity_ = uint32_t(capacity);
    schedule_.dependenciesReallocated();
  }
  const uint32_t bit = 1u << slot;
  for (auto it = retired_.begin(); it != retired_.end();) {
    it->slots &= ~bit;
    if (!it->slots) {
      release(it->buffer);
      it = retired_.erase(it);
    } else
      ++it;
  }
  if (!(resourceSlots_ & bit)) {
    // Only this retired slot may replace its placeholder descriptors. Other
    // slots keep their old bindings until their own fences have completed.
    bind(lighting);
    resourceSlots_ |= bit;
    dependencySlots_ |= bit;
  } else if (!(dependencySlots_ & bit)) {
    bindDependencies(lighting);
    dependencySlots_ |= bit;
  }
}
// Catch-up passes (DiffuseProbeSchedule::beginFrame) run back to back in the
// frame, each after the host-side state change a submitted frame would make.
void DiffuseIrradianceField::record(VkCommandBuffer command,
                                    std::span<const VkDescriptorSet> inputs,
                                    uint32_t slot, VkQueryPool profilingQueries,
                                    uint32_t scheduleQuery, uint32_t updateBudget) {
  if (updateQueries_ && (updateTimed_ & (1u << slot))) {
    uint64_t times[2]{};
    if (vkGetQueryPoolResults(device_, updateQueries_, slot * 2, 2, sizeof(times), times, sizeof(uint64_t),
                              VK_QUERY_RESULT_64_BIT) == VK_SUCCESS && times[1] >= times[0])
      lastUpdateMs_ = double(times[1] - times[0]) * timestampPeriod_ / 1e6;
    updateTimed_ &= ~(1u << slot);
  }
  if (scheduleQueries_ && slot < 8 && (scheduleTimed_ & (1u << slot))) {
    const uint32_t n = std::min(scheduleStamps_[slot], 24u);
    uint64_t t[24]{};
    if (n > 1 && vkGetQueryPoolResults(device_, scheduleQueries_, slot * 24, n, sizeof(t), t, sizeof(uint64_t),
                                       VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
      std::string line = "OVRGISCHEDULE";
      for (uint32_t i = 1; i < n; ++i) {
        char b[64];
        std::snprintf(b, sizeof(b), " %s=%.3f", scheduleNames_[slot][i] ? scheduleNames_[slot][i] : "?",
                      double(t[i] - t[i - 1]) * timestampPeriod_ / 1e6);
        line += b;
      }
      std::fprintf(stderr, "%s total=%.3f\n", line.c_str(), double(t[n - 1] - t[0]) * timestampPeriod_ / 1e6);
    }
    scheduleTimed_ &= ~(1u << slot);
  }
  const uint32_t passes = schedule_.beginFrame(lastUpdateMs_, updateQueries_ != VK_NULL_HANDLE);
  if (updateQueries_) {
    vkCmdResetQueryPool(command, updateQueries_, slot * 2, 2);
    vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, updateQueries_, slot * 2);
  }
  if (scheduleQueries_ && slot < 8) {
    vkCmdResetQueryPool(command, scheduleQueries_, slot * 24, 24);
    scheduleStamps_[slot] = 0;
    scheduleSlot_ = int(slot);
  }
  recordPass(command, inputs, slot, profilingQueries, scheduleQuery, updateBudget);
  if (scheduleSlot_ >= 0) {
    scheduleTimed_ |= 1u << slot;
    scheduleSlot_ = -1;
  }
  for (uint32_t pass = 1; pass < passes; ++pass) {
    if (!schedule_.continuePasses()) break;
    VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    memory.srcStageMask = memory.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    memory.srcAccessMask = memory.dstAccessMask =
        VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.memoryBarrierCount = 1;
    info.pMemoryBarriers = &memory;
    vkCmdPipelineBarrier2(command, &info);
    recordPass(command, inputs, slot, VK_NULL_HANDLE, 0, updateBudget);
  }
  if (updateQueries_) {
    vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, updateQueries_, slot * 2 + 1);
    updateTimed_ |= 1u << slot;
  }
}
void DiffuseIrradianceField::recordPass(VkCommandBuffer command,
                                        std::span<const VkDescriptorSet> inputs,
                                        uint32_t slot, VkQueryPool profilingQueries,
                                        uint32_t scheduleQuery, uint32_t updateBudget) {
  const auto plan = schedule_.beginPass(objectCapacity_, updateBudget);
  const auto sstamp = [&](const char *name) {
    if (scheduleSlot_ < 0) return;
    uint32_t &n = scheduleStamps_[scheduleSlot_];
    if (n >= 24) return;
    scheduleNames_[scheduleSlot_][n] = name;
    vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, scheduleQueries_, scheduleSlot_ * 24 + n);
    ++n;
  };
  sstamp("start");
  const auto stampSchedule = [&] {
    if (profilingQueries)
      vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,
                           profilingQueries, scheduleQuery);
  };
  if (!plan) {
    stampSchedule();
    if (profilingQueries) {
      vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,
                           profilingQueries, scheduleQuery + 1);
      vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,
                           profilingQueries, scheduleQuery + 2);
    }
    return;
  }
  const auto barrier =
      [&](VkPipelineStageFlags2 source, VkAccessFlags2 sourceAccess,
          VkPipelineStageFlags2 destination, VkAccessFlags2 destinationAccess) {
        VkBufferMemoryBarrier2 b{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
        b.srcStageMask = source;
        b.srcAccessMask = sourceAccess;
        b.dstStageMask = destination;
        b.dstAccessMask = destinationAccess;
        b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.buffer = field_.handle;
        b.size = VK_WHOLE_SIZE;
        VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
        d.bufferMemoryBarrierCount = 1;
        d.pBufferMemoryBarriers = &b;
        vkCmdPipelineBarrier2(command, &d);
      };
  constexpr auto all = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  constexpr auto compute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  constexpr auto rw = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  if (plan->clearField) {
    barrier(all, VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
            VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
    vkCmdFillBuffer(command, field_.handle, 0, bytes_, 0);
    barrier(VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
            compute, rw);
  } else
    barrier(all, VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
            compute, rw);
  sstamp("clear");
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE,
                    pipelines_[commonMaterials_][0]);
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0,
                          uint32_t(inputs.size()), inputs.data(), 0, nullptr);
  // Placement box (focus()); every dispatch below shares this layout.
  vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 96, sizeof(plan->focusBox),
                     plan->focusBox.data());
  // The shared arena is ordered on the same queue as field writes. Retired
  // arenas remain alive until every descriptor owner has retired its fence.
  VkBufferMemoryBarrier2 dependencyBarrier{
      VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  dependencyBarrier.srcStageMask = all;
  dependencyBarrier.srcAccessMask =
      VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
  dependencyBarrier.dstStageMask = compute | VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  dependencyBarrier.dstAccessMask = rw | VK_ACCESS_2_TRANSFER_WRITE_BIT;
  dependencyBarrier.srcQueueFamilyIndex =
      dependencyBarrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  dependencyBarrier.buffer = dependency_.handle;
  dependencyBarrier.size = VK_WHOLE_SIZE;
  VkDependencyInfo dependencyInfo{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependencyInfo.bufferMemoryBarrierCount = 1;
  dependencyInfo.pBufferMemoryBarriers = &dependencyBarrier;
  vkCmdPipelineBarrier2(command, &dependencyInfo);
  if (plan->resetDependencies) {
    const auto &header = plan->dependencyHeader;
    vkCmdFillBuffer(command, dependency_.handle, sizeof(header),
                    dependencyBytes_ - sizeof(header), 0);
    vkCmdUpdateBuffer(command, dependency_.handle, 0, sizeof(header), header.data());
    dependencyBarrier.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
    dependencyBarrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    dependencyBarrier.dstStageMask = compute;
    dependencyBarrier.dstAccessMask = rw;
    vkCmdPipelineBarrier2(command, &dependencyInfo);
  }
  {
    // Light change serials (diffuseLightCurrent).
    VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    memory.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    memory.srcAccessMask = VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
    memory.dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
    memory.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.memoryBarrierCount = 1;
    info.pMemoryBarriers = &memory;
    vkCmdPipelineBarrier2(command, &info);
    vkCmdUpdateBuffer(command, dependency_.handle, plan->lightChangeOffset,
                      sizeof(plan->lightHeader), plan->lightHeader.data());
    if (!plan->lightChanges.empty())
      vkCmdUpdateBuffer(command, dependency_.handle, plan->lightChangeOffset + 16,
                        plan->lightChanges.size_bytes(), plan->lightChanges.data());
    memory.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
    memory.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    memory.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    memory.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    vkCmdPipelineBarrier2(command, &info);
  }
  uint32_t push[]{0, plan->budget, plan->changed, plan->axis};
  sstamp("uploads");
    VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    memory.srcStageMask = compute;
    memory.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    memory.dstStageMask = compute | VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT;
    memory.dstAccessMask = rw | VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT;
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.memoryBarrierCount = 1;
    info.pMemoryBarriers = &memory;
    static const char *const phaseNames[] = {"p0",  "p1",  "p2",  "p3",  "p4",  "p5",  "p6",
                                             "p7",  "p8",  "p9",  "p10", "p11", "p12", "p13",
                                             "p14", "p15", "p16", "p17", "p18", "p19"};
    const auto stampStage = [&](uint32_t stage) {
      if (profilingQueries)
        vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, profilingQueries,
                             scheduleQuery + stage);
    };
    bool scheduled = false;
    for (const auto &step : plan->steps) {
      if (step.kind == DiffuseUpdateStep::Kind::Phase) {
        push[0] = step.phase;
        vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 80, sizeof(push), push);
        vkCmdDispatch(command, step.groups, 1, 1);
        vkCmdPipelineBarrier2(command, &info);
        sstamp(step.phase < 20    ? phaseNames[step.phase]
               : step.phase < 64  ? "tail"
               : step.phase == 64 ? "p64"
               : step.phase == 65 ? "p65"
                                  : "p?");
        continue;
      }
      if (!scheduled) {
        // The probe update reads the schedule's queue and indirect arguments.
        scheduled = true;
        stampSchedule();
        push[0] = 1;
        vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 80, sizeof(push), push);
      }
      if (step.kind == DiffuseUpdateStep::Kind::FusedIndirect) {
        stampStage(1);
        stampStage(2);
        vkCmdDispatchIndirect(command, field_.handle, step.indirectOffset);
      } else {
        vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE,
                          pipelines_[commonMaterials_][step.stage]);
        vkCmdDispatchIndirect(command, step.fromDependencies ? dependency_.handle : field_.handle,
                              step.indirectOffset);
        if (step.stage < 3)
          stampStage(step.stage);
        else
          vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE,
                            pipelines_[commonMaterials_][0]);
      }
      vkCmdPipelineBarrier2(command, &info);
    }
  if (options_.connectivity == DiffuseConnectivity::CellCandidates) {
    dependencyBarrier.srcStageMask = compute;
    dependencyBarrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    dependencyBarrier.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    dependencyBarrier.dstAccessMask = rw;
    vkCmdPipelineBarrier2(command, &dependencyInfo);
  }
  barrier(compute, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_TRANSFER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT);
  if (schedule_.profiling()) {
    VkBufferCopy copy{0, 0, bytes_};
    vkCmdCopyBuffer(command, field_.handle, snapshots_.at(slot).handle, 1,
                    &copy);
    VkBufferMemoryBarrier2 b{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    b.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
    b.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    b.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    b.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.buffer = snapshots_.at(slot).handle;
    b.size = VK_WHOLE_SIZE;
    VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    d.bufferMemoryBarrierCount = 1;
    d.pBufferMemoryBarriers = &b;
    vkCmdPipelineBarrier2(command, &d);
  }
}
void DiffuseIrradianceField::captureCellStatistics(VkCommandBuffer command, uint32_t slot) {
  if (!schedule_.profiling() || options_.connectivity != DiffuseConnectivity::CellCandidates)
    return;
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                       VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  memory.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  memory.dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  memory.dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT;
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.memoryBarrierCount = 1;info.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(command, &info);
  VkBufferCopy copy{
      diffuse_layout::cellOffset(options_.axis, objectCapacity_, options_.stagedUpdates), bytes_,
      16};
  vkCmdCopyBuffer(command, dependency_.handle, snapshots_.at(slot).handle, 1, &copy);
  memory.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  memory.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  memory.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
  memory.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
  vkCmdPipelineBarrier2(command, &info);
}
DiffuseIrradianceField::Snapshot
DiffuseIrradianceField::snapshot(uint32_t slot, bool includeProbes) const {
  if (!schedule_.profiling())
    throw std::invalid_argument(
        "Diffuse irradiance readback requires OVR_PROFILE_DIFFUSE_GI=1");
  Snapshot result{};
  const auto *data = static_cast<const std::byte *>(snapshots_.at(slot).mapped);
  std::memcpy(result.counts.data(), data, 16);
  std::memcpy(result.origin.data(), data + 16, 16);
  std::memcpy(result.spacing.data(), data + 32, 16);
  std::memcpy(result.schedule.data(), data + 48, 16);
  std::memcpy(result.work.data(), data + 64, 16);
  std::memcpy(result.dependencies.data(), data + 96, 16);
  std::memcpy(result.cells.data(), data + 112, 16);
  if (options_.connectivity == DiffuseConnectivity::CellCandidates)
    std::memcpy(result.cellQueries.data(), data + bytes_, 16);
  const auto count =
      size_t(result.counts[0]) * result.counts[1] * result.counts[2];
  if (count > size_t(options_.axis) * options_.axis * options_.axis)
    throw std::runtime_error("Invalid diffuse irradiance snapshot extent");
  if (includeProbes) {
    result.probes.resize(count);
    std::memcpy(result.probes.data(), data + headerBytes, count * sizeof(Probe));
  }
  return result;
}
} // namespace ovr::detail
