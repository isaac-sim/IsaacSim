// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "incident_diffuse_field.h"
#include "incident_diffuse_evaluate_comp.h"
#include "incident_diffuse_prepare_comp.h"
#include "incident_diffuse_prepare_compact_comp.h"
#include <algorithm>
#include <bit>
#include <cstring>
#include <ovr/detail/cluster.h>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Incident field Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 from,
             VkAccessFlags2 source, VkPipelineStageFlags2 to,
             VkAccessFlags2 destination) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = from;
  memory.srcAccessMask = source;
  memory.dstStageMask = to;
  memory.dstAccessMask = destination;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
struct Parameters {
  std::array<uint32_t, 4> counts, control;
};
} // namespace
struct IncidentDiffuseField::Impl {
  VkDevice device{};
  VkPhysicalDeviceMemoryProperties memory{};
  VkPhysicalDeviceLimits limits{};
  VkDescriptorSetLayout bindings{};
  VkDescriptorPool pool{};
  VkPipelineLayout layout{};
  VkPipeline preparation{}, evaluation{};
  bool diagnostics{}, compact{};
  struct Buffer {
    VkDevice device{};
    VkBuffer handle{};
    VkDeviceMemory memory{};
    VkDeviceSize bytes{};
    void *mapped{};
    ~Buffer() {
      if (mapped)
        vkUnmapMemory(device, memory);
      if (handle)
        vkDestroyBuffer(device, handle, nullptr);
      if (memory)
        vkFreeMemory(device, memory, nullptr);
    }
    VkDescriptorBufferInfo info() const { return {handle, 0, bytes}; }
  };
  struct Slot {
    VkDescriptorSet set{};
    std::unique_ptr<Buffer> records, evaluations, readback;
    uint32_t capacity{};
    VkDescriptorBufferInfo output{}, work{};
    Parameters parameters{};
    bool captured{};
  };
  std::vector<Slot> slots;
  std::unique_ptr<Buffer> empty;
  ~Impl() {
    if (preparation)
      vkDestroyPipeline(device, preparation, nullptr);
    if (evaluation)
      vkDestroyPipeline(device, evaluation, nullptr);
    if (layout)
      vkDestroyPipelineLayout(device, layout, nullptr);
    if (pool)
      vkDestroyDescriptorPool(device, pool, nullptr);
    if (bindings)
      vkDestroyDescriptorSetLayout(device, bindings, nullptr);
  }
  std::unique_ptr<Buffer> allocate(VkDeviceSize bytes, bool host = false) {
    if (bytes > limits.maxStorageBufferRange)
      throw std::invalid_argument("Incident field exceeds storage range");
    auto b = std::make_unique<Buffer>();
    b->device = device;
    b->bytes = std::max<VkDeviceSize>(16, bytes);
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = b->bytes;
    create.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                   VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                   VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    check(vkCreateBuffer(device, &create, nullptr, &b->handle));
    VkMemoryRequirements required;
    vkGetBufferMemoryRequirements(device, b->handle, &required);
    VkMemoryPropertyFlags flags = host
                                      ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                      : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = 0;
    while (type < memory.memoryTypeCount &&
           (!(required.memoryTypeBits & (1u << type)) ||
            (memory.memoryTypes[type].propertyFlags & flags) != flags))
      ++type;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No incident field memory type");
    VkMemoryAllocateInfo info{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    info.allocationSize = required.size;
    info.memoryTypeIndex = type;
    check(vkAllocateMemory(device, &info, nullptr, &b->memory));
    check(vkBindBufferMemory(device, b->handle, b->memory, 0));
    if (host)
      check(vkMapMemory(device, b->memory, 0, VK_WHOLE_SIZE, 0, &b->mapped));
    return b;
  }
  VkPipeline pipeline(const uint32_t *program, size_t bytes) {
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize = bytes;
    shader.pCode = program;
    VkShaderModule module{};
    check(vkCreateShaderModule(device, &shader, nullptr, &module));
    VkComputePipelineCreateInfo create{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = layout;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    create.stage.module = module;
    create.stage.pName = "main";
    VkPipeline result{};
    auto status = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &create,
                                           nullptr, &result);
    vkDestroyShaderModule(device, module, nullptr);
    check(status);
    return result;
  }
};
IncidentDiffuseField::IncidentDiffuseField(VkPhysicalDevice physical,
                                           VkDevice device,
                                           VkDescriptorSetLayout textures,
                                           VkDescriptorSetLayout scene,
                                           uint32_t frames, bool diagnostics,
                                           bool compactWork)
    : impl_(std::make_unique<Impl>()) {
  auto &p = *impl_;
  p.device = device;
  p.diagnostics = diagnostics;
  p.compact = compactWork;
  if (!frames || frames > 32 || !textures || !scene)
    throw std::invalid_argument("Invalid incident field configuration");
  vkGetPhysicalDeviceMemoryProperties(physical, &p.memory);
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  p.limits = properties.limits;
  // Preparation buffers, five SoftwareScene buffers and the material arena. Readback's
  // extra binding/pipeline/buffers are absent from the normal configuration.
  uint32_t bindingsCount = 3 + uint32_t(diagnostics) + uint32_t(compactWork);
  if (p.limits.maxBoundDescriptorSets < 3 ||
      p.limits.maxDescriptorSetStorageBuffers < bindingsCount + 6 ||
      p.limits.maxPerStageDescriptorStorageBuffers < bindingsCount + 6 ||
      p.limits.maxComputeSharedMemorySize < 16384)
    throw std::runtime_error("Incident field compute resources unavailable");
  p.empty = p.allocate(16);
  std::vector<VkDescriptorSetLayoutBinding> bindings;
  for (uint32_t i = 0; i < 5; ++i) {
    if ((i == 3 && !diagnostics) || (i == 4 && !compactWork))
      continue;
    bindings.push_back({i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                        VK_SHADER_STAGE_COMPUTE_BIT, nullptr});
  }
  VkDescriptorSetLayoutCreateInfo create{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  create.bindingCount = bindingsCount;
  create.pBindings = bindings.data();
  check(vkCreateDescriptorSetLayout(device, &create, nullptr, &p.bindings));
  VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                            frames * bindingsCount};
  VkDescriptorPoolCreateInfo pool{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.poolSizeCount = 1;
  pool.pPoolSizes = &size;
  pool.maxSets = frames;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &p.pool));
  p.slots.resize(frames);
  for (auto &slot : p.slots) {
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = p.pool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &p.bindings;
    check(vkAllocateDescriptorSets(device, &allocate, &slot.set));
  }
  const VkDescriptorSetLayout layouts[]{p.bindings, textures, scene};
  VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(Parameters)};
  VkPipelineLayoutCreateInfo layout{
      VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  layout.setLayoutCount = 3;
  layout.pSetLayouts = layouts;
  layout.pushConstantRangeCount = 1;
  layout.pPushConstantRanges = &push;
  check(vkCreatePipelineLayout(device, &layout, nullptr, &p.layout));
  p.preparation =
      compactWork
          ? p.pipeline(incident_diffuse_prepare_compact_comp_spv,
                       sizeof(incident_diffuse_prepare_compact_comp_spv))
          : p.pipeline(incident_diffuse_prepare_comp_spv,
                       sizeof(incident_diffuse_prepare_comp_spv));
  if (diagnostics)
    p.evaluation = p.pipeline(incident_diffuse_evaluate_comp_spv,
                              sizeof(incident_diffuse_evaluate_comp_spv));
}
IncidentDiffuseField::~IncidentDiffuseField() = default;
void IncidentDiffuseField::prepare(uint32_t ordinal, VkBuffer receivers,
                                   uint32_t count, VkBuffer lights,
                                   uint32_t lightCount, uint32_t samples,
                                   uint32_t seed, bool shadows,
                                   VkDescriptorBufferInfo output,
                                   VkDescriptorBufferInfo work) {
  auto &p = *impl_;
  auto &slot = p.slots.at(ordinal);
  auto validInfo = [&](VkDescriptorBufferInfo info, VkDeviceSize required) {
    return info.buffer && info.range != VK_WHOLE_SIZE &&
           info.range >= std::max<VkDeviceSize>(16, required) &&
           info.range <= p.limits.maxStorageBufferRange &&
           info.offset % p.limits.minStorageBufferOffsetAlignment == 0;
  };
  if ((output.buffer &&
       !validInfo(output, VkDeviceSize(count) * sizeof(Record))) ||
      (p.compact &&
       (!output.buffer || !validInfo(work, 16 + VkDeviceSize(count) * 4))) ||
      (!p.compact && work.buffer))
    throw std::invalid_argument("Invalid incident field output/work buffers");
  if ((count && !receivers) || (lightCount && !lights) || !samples ||
      samples > 65536 || lightCount > 65535 ||
      uint64_t(count) > uint64_t(p.limits.maxComputeWorkGroupCount[0]) *
                            p.limits.maxComputeWorkGroupCount[1] ||
      (count + 63ull) / 64 > p.limits.maxComputeWorkGroupCount[0])
    throw std::invalid_argument("Invalid incident field work/input bounds");
  if (uint64_t(count) * sizeof(Receiver) > p.limits.maxStorageBufferRange ||
      uint64_t(lightCount) * sizeof(LightRecord) >
          p.limits.maxStorageBufferRange)
    throw std::invalid_argument("Incident field inputs exceed storage range");
  if (!slot.capacity || count > slot.capacity) {
    uint32_t capacity = std::bit_ceil(std::max(1u, count));
    auto records = output.buffer
                       ? nullptr
                       : p.allocate(VkDeviceSize(capacity) * sizeof(Record));
    auto evaluations =
        p.diagnostics ? p.allocate(VkDeviceSize(capacity) * sizeof(Evaluation))
                      : nullptr;
    auto readback = p.diagnostics
                        ? p.allocate(VkDeviceSize(capacity) *
                                         (sizeof(Record) + sizeof(Evaluation)),
                                     true)
                        : nullptr;
    slot.records = std::move(records);
    slot.evaluations = std::move(evaluations);
    slot.readback = std::move(readback);
    slot.capacity = capacity;
  }
  if (!output.buffer && !slot.records)
    slot.records = p.allocate(VkDeviceSize(slot.capacity) * sizeof(Record));
  if (output.buffer)
    slot.records.reset();
  slot.output = output.buffer ? output : slot.records->info();
  slot.work = work;
  slot.parameters = {{count, lightCount, samples, seed},
                     {uint32_t(shadows), uint32_t(p.diagnostics), 0, 0}};
  slot.captured = false;
  VkDescriptorBufferInfo infos[]{
      receivers && count
          ? VkDescriptorBufferInfo{receivers, 0,
                                   VkDeviceSize(count) * sizeof(Receiver)}
          : p.empty->info(),
      lights && lightCount ? VkDescriptorBufferInfo{lights, 0,
                                                    VkDeviceSize(lightCount) *
                                                        sizeof(LightRecord)}
                           : p.empty->info(),
      slot.output, p.diagnostics ? slot.evaluations->info() : p.empty->info(),
      p.compact ? work : p.empty->info()};
  std::array<VkWriteDescriptorSet, 5> writes;
  uint32_t writeCount = 0;
  for (uint32_t i = 0; i < 5; ++i) {
    if ((i == 3 && !p.diagnostics) || (i == 4 && !p.compact))
      continue;
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = slot.set;
    write.dstBinding = i;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.descriptorCount = 1;
    write.pBufferInfo = &infos[i];
    writes[writeCount++] = write;
  }
  vkUpdateDescriptorSets(p.device, writeCount, writes.data(), 0, nullptr);
}
void IncidentDiffuseField::record(VkCommandBuffer cmd, uint32_t ordinal,
                                  VkDescriptorSet textures,
                                  VkDescriptorSet scene) {
  auto &p = *impl_;
  auto &slot = p.slots.at(ordinal);
  uint32_t count = slot.parameters.counts[0];
  if (!slot.output.buffer)
    throw std::logic_error("Incident field has not been prepared");
  if (!count)
    return;
  barrier(cmd,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT | VK_PIPELINE_STAGE_2_HOST_BIT,
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT |
              VK_ACCESS_2_HOST_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  if (p.compact)
    barrier(cmd,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT | VK_PIPELINE_STAGE_2_HOST_BIT,
            VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT |
                VK_ACCESS_2_HOST_WRITE_BIT,
            VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
            VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
  const VkDescriptorSet sets[]{slot.set, textures, scene};
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.preparation);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0, 3,
                          sets, 0, nullptr);
  vkCmdPushConstants(cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(Parameters), &slot.parameters);
  if (p.compact)
    vkCmdDispatchIndirect(cmd, slot.work.buffer, slot.work.offset);
  else {
    uint32_t x = std::min(count, p.limits.maxComputeWorkGroupCount[0]);
    vkCmdDispatch(cmd, x, (count + x - 1u) / x, 1);
  }
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
          VK_ACCESS_2_SHADER_READ_BIT);
}
VkDescriptorBufferInfo IncidentDiffuseField::buffer(uint32_t ordinal) const {
  const auto &slot = impl_->slots.at(ordinal);
  if (!slot.output.buffer)
    throw std::logic_error("Incident field has not been prepared");
  return slot.output;
}
void IncidentDiffuseField::capture(VkCommandBuffer cmd, uint32_t ordinal) {
  auto &p = *impl_;
  auto &slot = p.slots.at(ordinal);
  if (!p.diagnostics || !slot.output.buffer)
    throw std::logic_error("Incident field capture unavailable");
  uint32_t count = slot.parameters.counts[0];
  if (count) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.evaluation);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0, 1,
                            &slot.set, 0, nullptr);
    vkCmdPushConstants(cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       sizeof(Parameters), &slot.parameters);
    vkCmdDispatch(cmd, (count + 63u) / 64u, 1, 1);
    barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT,
            VK_ACCESS_2_TRANSFER_READ_BIT);
    VkBufferCopy copy{slot.output.offset, 0,
                      VkDeviceSize(count) * sizeof(Record)};
    vkCmdCopyBuffer(cmd, slot.output.buffer, slot.readback->handle, 1, &copy);
    copy.srcOffset = 0;
    copy.dstOffset = VkDeviceSize(slot.capacity) * sizeof(Record);
    copy.size = VkDeviceSize(count) * sizeof(Evaluation);
    vkCmdCopyBuffer(cmd, slot.evaluations->handle, slot.readback->handle, 1,
                    &copy);
    barrier(cmd, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
            VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
  }
  slot.captured = true;
}
IncidentDiffuseField::Snapshot
IncidentDiffuseField::snapshot(uint32_t ordinal) const {
  const auto &slot = impl_->slots.at(ordinal);
  if (!impl_->diagnostics || !slot.captured)
    throw std::logic_error("Incident field snapshot not captured");
  Snapshot result;
  uint32_t count = slot.parameters.counts[0];
  result.records.resize(count);
  result.evaluations.resize(count);
  if (count) {
    std::memcpy(result.records.data(), slot.readback->mapped,
                count * sizeof(Record));
    std::memcpy(result.evaluations.data(),
                static_cast<const char *>(slot.readback->mapped) +
                    VkDeviceSize(slot.capacity) * sizeof(Record),
                count * sizeof(Evaluation));
  }
  return result;
}
} // namespace ovr::detail
