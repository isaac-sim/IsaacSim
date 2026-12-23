// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "incident_diffuse_grid.h"
#include "incident_diffuse_grid_comp.h"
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
    throw std::runtime_error("Incident grid Vulkan error " +
                             std::to_string(result));
}
void dependency(VkCommandBuffer cmd, VkPipelineStageFlags2 from,
                VkAccessFlags2 source, VkPipelineStageFlags2 to,
                VkAccessFlags2 destination) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = from;
  memory.srcAccessMask = source;
  memory.dstStageMask = to;
  memory.dstAccessMask = destination;
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.memoryBarrierCount = 1;
  info.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &info);
}
struct Parameters {
  std::array<uint32_t, 4> counts, control, limits, offsets, scheduling;
};
} // namespace
struct IncidentDiffuseGrid::Impl {
  VkDevice device{};
  VkPhysicalDeviceMemoryProperties memory{};
  VkPhysicalDeviceLimits limits{};
  VkDescriptorSetLayout bindings{};
  VkDescriptorPool pool{};
  VkPipelineLayout layout{};
  VkPipeline pipeline{};
  IncidentDiffuseGridOptions options;
  bool diagnostics{};
  uint32_t capacity{}, force{3};
  uint64_t forceSerial{1}, membership{};
  std::unique_ptr<IncidentDiffuseField> field;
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
  struct Generation {
    std::unique_ptr<Buffer> receivers, records, state, work;
    uint32_t objects{}, lights{};
    std::array<uint32_t, 4> offsets{};
    bool initialized{};
  };
  struct Slot {
    VkDescriptorSet set{};
    std::shared_ptr<Generation> generation;
    std::unique_ptr<Buffer> readback;
    Parameters parameters{};
    uint64_t membership{}, forceSerial{};
    bool recorded{}, captured{};
  };
  std::unique_ptr<Buffer> empty;
  std::shared_ptr<Generation> current;
  std::vector<Slot> slots;
  ~Impl() {
    if (pipeline)
      vkDestroyPipeline(device, pipeline, nullptr);
    if (layout)
      vkDestroyPipelineLayout(device, layout, nullptr);
    if (pool)
      vkDestroyDescriptorPool(device, pool, nullptr);
    if (bindings)
      vkDestroyDescriptorSetLayout(device, bindings, nullptr);
  }
  std::unique_ptr<Buffer> allocate(VkDeviceSize bytes, bool host = false) {
    if (bytes > limits.maxStorageBufferRange)
      throw std::invalid_argument("Incident grid exceeds buffer range");
    auto b = std::make_unique<Buffer>();
    b->device = device;
    b->bytes = std::max<VkDeviceSize>(16, bytes);
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = b->bytes;
    create.usage =
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
        VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT;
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
      throw std::runtime_error("No incident grid memory type");
    VkMemoryAllocateInfo info{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    info.allocationSize = required.size;
    info.memoryTypeIndex = type;
    check(vkAllocateMemory(device, &info, nullptr, &b->memory));
    check(vkBindBufferMemory(device, b->handle, b->memory, 0));
    if (host)
      check(vkMapMemory(device, b->memory, 0, VK_WHOLE_SIZE, 0, &b->mapped));
    return b;
  }
  std::shared_ptr<Generation> generation(uint32_t objects, uint32_t lights) {
    auto g = std::make_shared<Generation>();
    g->objects = std::bit_ceil(std::max(1u, objects));
    g->lights = std::bit_ceil(std::max(1u, lights));
    uint64_t words = 32;
    g->offsets[0] = uint32_t(words);
    words += uint64_t(g->objects) * 32;
    g->offsets[1] = uint32_t(words);
    words += uint64_t(g->objects) * 16;
    g->offsets[2] = uint32_t(words);
    words += uint64_t(g->lights) * 28;
    g->offsets[3] = uint32_t(words);
    words += uint64_t(g->lights) * 48;
    if (words > UINT32_MAX || words * 4 > limits.maxStorageBufferRange)
      throw std::invalid_argument("Incident grid dependency arena too large");
    g->receivers = allocate(VkDeviceSize(capacity) *
                            sizeof(IncidentDiffuseField::Receiver));
    g->records =
        allocate(VkDeviceSize(capacity) * sizeof(IncidentDiffuseField::Record));
    g->work = allocate(16 + VkDeviceSize(capacity) * 4);
    g->state = allocate(words * 4);
    return g;
  }
  VkDeviceSize snapshotBytes() const {
    return 128 +
           VkDeviceSize(capacity) * (sizeof(IncidentDiffuseField::Receiver) +
                                     sizeof(IncidentDiffuseField::Record)) +
           16 + VkDeviceSize(capacity) * 4;
  }
};
IncidentDiffuseGrid::IncidentDiffuseGrid(
    VkPhysicalDevice physical, VkDevice device, VkDescriptorSetLayout textures,
    VkDescriptorSetLayout scene, uint32_t frames,
    IncidentDiffuseGridOptions options, bool diagnostics)
    : impl_(std::make_unique<Impl>()) {
  auto &p = *impl_;
  p.device = device;
  p.options = options;
  p.diagnostics = diagnostics;
  if (!frames || frames > 32 || options.axis < 4 || options.axis > 64 ||
      !options.samplesPerReceiver || options.samplesPerReceiver > 65536 ||
      !textures || !scene)
    throw std::invalid_argument("Invalid incident grid configuration");
  vkGetPhysicalDeviceMemoryProperties(physical, &p.memory);
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  p.limits = properties.limits;
  if (p.limits.maxDescriptorSetStorageBuffers < 10 ||
      p.limits.maxPerStageDescriptorStorageBuffers < 10)
    throw std::runtime_error("Incident grid storage descriptors unavailable");
  p.capacity = options.axis * options.axis * options.axis;
  p.empty = p.allocate(16);
  p.field = std::make_unique<IncidentDiffuseField>(
      physical, device, textures, scene, frames, diagnostics, true);
  std::array<VkDescriptorSetLayoutBinding, 5> bindings;
  for (uint32_t i = 0; i < 5; ++i)
    bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                   VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
  VkDescriptorSetLayoutCreateInfo create{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  create.bindingCount = 5;
  create.pBindings = bindings.data();
  check(vkCreateDescriptorSetLayout(device, &create, nullptr, &p.bindings));
  VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, frames * 5};
  VkDescriptorPoolCreateInfo pool{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.poolSizeCount = 1;
  pool.pPoolSizes = &size;
  pool.maxSets = frames;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &p.pool));
  p.slots.resize(frames);
  for (auto &s : p.slots) {
    VkDescriptorSetAllocateInfo a{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    a.descriptorPool = p.pool;
    a.descriptorSetCount = 1;
    a.pSetLayouts = &p.bindings;
    check(vkAllocateDescriptorSets(device, &a, &s.set));
  }
  const VkDescriptorSetLayout layouts[]{p.bindings, scene};
  VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(Parameters)};
  VkPipelineLayoutCreateInfo l{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  l.setLayoutCount = 2;
  l.pSetLayouts = layouts;
  l.pushConstantRangeCount = 1;
  l.pPushConstantRanges = &push;
  check(vkCreatePipelineLayout(device, &l, nullptr, &p.layout));
  VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  shader.codeSize = sizeof(incident_diffuse_grid_comp_spv);
  shader.pCode = incident_diffuse_grid_comp_spv;
  VkShaderModule module{};
  check(vkCreateShaderModule(device, &shader, nullptr, &module));
  VkComputePipelineCreateInfo pipeline{
      VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  pipeline.layout = p.layout;
  pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  pipeline.stage.module = module;
  pipeline.stage.pName = "main";
  auto result = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &pipeline,
                                         nullptr, &p.pipeline);
  vkDestroyShaderModule(device, module, nullptr);
  check(result);
}
IncidentDiffuseGrid::~IncidentDiffuseGrid() = default;
void IncidentDiffuseGrid::invalidate(bool placement) {
  impl_->force |= placement ? 3u : 1u;
  ++impl_->forceSerial;
}
void IncidentDiffuseGrid::prepare(uint32_t ordinal, VkBuffer lights,
                                  uint32_t lightCount, uint32_t objects,
                                  uint64_t membership, bool shadows,
                                  uint32_t budget) {
  auto &p = *impl_;
  auto &s = p.slots.at(ordinal);
  if ((lightCount && !lights) || lightCount > 65535 || objects > (1u << 30) ||
      (uint64_t(objects) + 63) / 64 > p.limits.maxComputeWorkGroupCount[0])
    throw std::invalid_argument("Incident grid scene bounds invalid");
  if (!p.current || objects > p.current->objects ||
      lightCount > p.current->lights)
    p.current = p.generation(objects, lightCount);
  s.generation = p.current;
  s.membership = membership;
  s.forceSerial = p.forceSerial;
  auto &g = *s.generation;
  s.parameters = {{p.capacity, lightCount, p.options.samplesPerReceiver, 0},
                  {uint32_t(shadows), uint32_t(p.diagnostics),
                   p.force | uint32_t(p.membership != membership), 0},
                  {p.options.axis, g.objects, g.lights, 0},
                  g.offsets,
                  {budget ? std::min(budget, p.capacity) : p.capacity,
                   p.limits.maxComputeWorkGroupCount[0], objects, 0}};
  s.recorded = false;
  s.captured = false;
  if (p.diagnostics && !s.readback)
    s.readback = p.allocate(p.snapshotBytes(), true);
  VkDescriptorBufferInfo infos[]{
      g.receivers->info(),
      lightCount ? VkDescriptorBufferInfo{lights, 0,
                                          VkDeviceSize(lightCount) *
                                              sizeof(LightRecord)}
                 : p.empty->info(),
      g.records->info(), g.state->info(), g.work->info()};
  std::array<VkWriteDescriptorSet, 5> writes;
  for (uint32_t i = 0; i < 5; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = s.set;
    writes[i].dstBinding = i;
    writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].descriptorCount = 1;
    writes[i].pBufferInfo = &infos[i];
  }
  vkUpdateDescriptorSets(p.device, 5, writes.data(), 0, nullptr);
  p.field->prepare(ordinal, g.receivers->handle, p.capacity, lights, lightCount,
                   p.options.samplesPerReceiver, 0, shadows, g.records->info(),
                   g.work->info());
}
void IncidentDiffuseGrid::record(VkCommandBuffer cmd, uint32_t ordinal,
                                 VkDescriptorSet textures,
                                 VkDescriptorSet scene) {
  auto &p = *impl_;
  auto &s = p.slots.at(ordinal);
  if (!s.generation)
    throw std::logic_error("Incident grid not prepared");
  auto &g = *s.generation;
  if (!g.initialized)
    for (auto *b :
         {g.state.get(), g.records.get(), g.receivers.get(), g.work.get()})
      vkCmdFillBuffer(cmd, b->handle, 0, VK_WHOLE_SIZE, 0);
  dependency(
      cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT | VK_PIPELINE_STAGE_2_HOST_BIT,
      VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT |
          VK_ACCESS_2_TRANSFER_WRITE_BIT | VK_ACCESS_2_HOST_WRITE_BIT,
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
      VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  const VkDescriptorSet sets[]{s.set, scene};
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.pipeline);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0, 2,
                          sets, 0, nullptr);
  auto pass = [&](uint32_t phase, uint32_t count) {
    if (!count)
      return;
    auto parameters = s.parameters;
    parameters.control[3] = phase;
    vkCmdPushConstants(cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       sizeof(parameters), &parameters);
    vkCmdDispatch(cmd, (count + 63u) / 64u, 1, 1);
    dependency(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  };
  pass(0, 1);
  pass(1, s.parameters.scheduling[2]);
  pass(2, s.parameters.counts[1]);
  pass(3, p.capacity);
  pass(4, 1);
  p.field->record(cmd, ordinal, textures, scene);
  s.recorded = true;
}
void IncidentDiffuseGrid::submitted(uint32_t ordinal) {
  auto &p = *impl_;
  auto &s = p.slots.at(ordinal);
  if (!s.recorded)
    throw std::logic_error("Incident grid not recorded");
  s.generation->initialized = true;
  p.membership = s.membership;
  if (s.forceSerial == p.forceSerial)
    p.force = 0;
}
VkDescriptorBufferInfo IncidentDiffuseGrid::records(uint32_t slot) const {
  const auto &g = impl_->slots.at(slot).generation;
  if (!g)
    throw std::logic_error("Incident grid not prepared");
  return g->records->info();
}
VkDescriptorBufferInfo IncidentDiffuseGrid::receivers(uint32_t slot) const {
  const auto &g = impl_->slots.at(slot).generation;
  if (!g)
    throw std::logic_error("Incident grid not prepared");
  return g->receivers->info();
}
VkDescriptorBufferInfo IncidentDiffuseGrid::metadata(uint32_t slot) const {
  const auto &g = impl_->slots.at(slot).generation;
  if (!g)
    throw std::logic_error("Incident grid not prepared");
  return {g->state->handle, 0, 128};
}
void IncidentDiffuseGrid::capture(VkCommandBuffer cmd, uint32_t ordinal) {
  auto &p = *impl_;
  auto &s = p.slots.at(ordinal);
  if (!p.diagnostics || !s.recorded)
    throw std::logic_error("Incident grid capture unavailable");
  auto &g = *s.generation;
  dependency(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT,
             VK_ACCESS_2_TRANSFER_READ_BIT);
  VkDeviceSize offset = 0;
  for (auto pair : {std::pair{g.state.get(), VkDeviceSize(128)},
                    std::pair{g.receivers.get(), g.receivers->bytes},
                    std::pair{g.records.get(), g.records->bytes},
                    std::pair{g.work.get(), g.work->bytes}}) {
    VkBufferCopy copy{0, offset, pair.second};
    vkCmdCopyBuffer(cmd, pair.first->handle, s.readback->handle, 1, &copy);
    offset += pair.second;
  }
  dependency(cmd, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
             VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
  s.captured = true;
}
IncidentDiffuseGrid::Snapshot
IncidentDiffuseGrid::snapshot(uint32_t ordinal) const {
  auto &p = *impl_;
  auto &s = p.slots.at(ordinal);
  if (!p.diagnostics || !s.captured)
    throw std::logic_error("Incident grid snapshot not captured");
  Snapshot result;
  const auto *data = static_cast<const char *>(s.readback->mapped);
  std::memcpy(result.header.data(), data, 128);
  data += 128;
  uint64_t count =
      uint64_t(result.header[0]) * result.header[1] * result.header[2];
  if (count > p.capacity)
    throw std::runtime_error("Incident grid snapshot count invalid");
  result.receivers.resize(count);
  result.records.resize(count);
  if (count)
    std::memcpy(result.receivers.data(), data,
                count * sizeof(IncidentDiffuseField::Receiver));
  data += VkDeviceSize(p.capacity) * sizeof(IncidentDiffuseField::Receiver);
  if (count)
    std::memcpy(result.records.data(), data,
                count * sizeof(IncidentDiffuseField::Record));
  data += VkDeviceSize(p.capacity) * sizeof(IncidentDiffuseField::Record);
  std::memcpy(result.dispatch.data(), data, 16);
  data += 16;
  if (result.dispatch[3] > count)
    throw std::runtime_error("Incident grid queue invalid");
  result.queue.resize(result.dispatch[3]);
  if (!result.queue.empty())
    std::memcpy(result.queue.data(), data, result.queue.size() * 4);
  return result;
}
} // namespace ovr::detail
