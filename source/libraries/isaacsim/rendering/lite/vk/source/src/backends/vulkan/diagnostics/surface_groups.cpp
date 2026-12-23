// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "surface_groups.h"
#include "surface_groups_1_comp.h"
#include "surface_groups_4_comp.h"
#include <algorithm>
#include <charconv>
#include <cstdio>
#include <cstring>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if (r != VK_SUCCESS)
    throw std::runtime_error("Surface group profile Vulkan error " +
                             std::to_string(r));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags src,
             VkAccessFlags access, VkPipelineStageFlags dst,
             VkAccessFlags next) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = access;
  b.dstAccessMask = next;
  vkCmdPipelineBarrier(cmd, src, dst, 0, 1, &b, 0, nullptr, 0, nullptr);
}
} // namespace
std::vector<uint64_t>
SurfaceGroupProfile::parseSerials(std::string_view value) {
  std::vector<uint64_t> result;
  while (!value.empty()) {
    const auto comma = value.find(',');
    const auto token = value.substr(0, comma);
    uint64_t serial{};
    const auto parsed =
        std::from_chars(token.data(), token.data() + token.size(), serial);
    if (parsed.ec != std::errc{} || parsed.ptr != token.data() + token.size() ||
        !serial || result.size() == 32 ||
        std::find(result.begin(), result.end(), serial) != result.end())
      throw std::invalid_argument("OVR_PROFILE_SURFACE_GROUPS requires 1..32 "
                                  "unique positive frame serials");
    result.push_back(serial);
    if (comma == value.npos)
      break;
    value.remove_prefix(comma + 1);
    if (value.empty())
      throw std::invalid_argument(
          "OVR_PROFILE_SURFACE_GROUPS has a trailing comma");
  }
  std::sort(result.begin(), result.end());
  return result;
}
SurfaceGroupProfile::SurfaceGroupProfile(VkPhysicalDevice physical,
                                         VkDevice device, VkPipelineCache cache,
                                         VkSampleCountFlagBits samples,
                                         VkSampler sampler,
                                         AllocateGeometry allocate,
                                         std::vector<uint64_t> serials)
    : device_(device), sampler_(sampler), samples_(samples),
      allocate_(std::move(allocate)), serials_(std::move(serials)) {
  if ((samples != VK_SAMPLE_COUNT_1_BIT && samples != VK_SAMPLE_COUNT_4_BIT) ||
      !sampler || !allocate_ || serials_.empty() || serials_.size() > 32 ||
      !serials_.front() || !std::is_sorted(serials_.begin(), serials_.end()) ||
      std::adjacent_find(serials_.begin(), serials_.end()) != serials_.end())
    throw std::invalid_argument("Invalid surface group profile configuration");
  try {
    const VkDescriptorSetLayoutBinding binding{
        0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
        VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo l{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    l.bindingCount = 1;
    l.pBindings = &binding;
    check(vkCreateDescriptorSetLayout(device_, &l, nullptr, &imageLayout_));
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                    3};
    VkDescriptorPoolCreateInfo p{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    p.maxSets = 3;
    p.poolSizeCount = 1;
    p.pPoolSizes = &size;
    check(vkCreateDescriptorPool(device_, &p, nullptr, &pool_));
    const std::array layouts{imageLayout_, imageLayout_, imageLayout_};
    VkDescriptorSetAllocateInfo a{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    a.descriptorPool = pool_;
    a.descriptorSetCount = 3;
    a.pSetLayouts = layouts.data();
    check(vkAllocateDescriptorSets(device_, &a, images_.data()));
    const std::span<const uint32_t> code =
        samples == VK_SAMPLE_COUNT_4_BIT
            ? std::span<const uint32_t>(surface_groups_4_comp_spv)
            : std::span<const uint32_t>(surface_groups_1_comp_spv);
    program_ = std::make_unique<ComputeProgram>(physical, device, code, 1, 8, 1,
                                                cache, imageLayout_);
    if (program_->limits.maxComputeWorkGroupSize[1] < 8 ||
        program_->limits.maxComputeSharedMemorySize < 512)
      throw std::runtime_error(
          "Surface group profile compute limits unavailable");
  } catch (...) {
    destroy();
    throw;
  }
}
void SurfaceGroupProfile::destroy() {
  program_.reset();
  vkDestroyDescriptorPool(device_, pool_, nullptr);
  vkDestroyDescriptorSetLayout(device_, imageLayout_, nullptr);
}
SurfaceGroupProfile::~SurfaceGroupProfile() { destroy(); }
bool SurfaceGroupProfile::selected(uint64_t serial) const {
  return std::binary_search(serials_.begin(), serials_.end(), serial);
}
void SurfaceGroupProfile::prepare(unsigned index, uint64_t serial,
                                  VkImageView view, VkExtent2D extent) {
  auto &s = slots_.at(index);
  s.serial = 0;
  s.recorded = false;
  if (!selected(serial))
    return;
  if (!view || !extent.width || !extent.height ||
      uint64_t(extent.width) * extent.height > UINT32_MAX / 4u ||
      (uint64_t(extent.width) + 7) / 8 >
          program_->limits.maxComputeWorkGroupCount[0] ||
      (uint64_t(extent.height) + 7) / 8 >
          program_->limits.maxComputeWorkGroupCount[1])
    throw std::invalid_argument("Invalid surface group profile extent/image");
  if (!s.counters.owner)
    s.counters = allocate_(counterBytes,
                           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                               VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                               VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                           false);
  if (!s.readback.owner)
    s.readback =
        allocate_(counterBytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
  const auto valid = [](const GeometryAllocation &a) {
    return a.owner && a.buffer.buffer && a.buffer.range >= counterBytes &&
           a.buffer.range != VK_WHOLE_SIZE && a.buffer.offset % 4 == 0;
  };
  if (!valid(s.counters) || !valid(s.readback) || !s.readback.mapped ||
      s.counters.buffer.offset %
          program_->limits.minStorageBufferOffsetAlignment)
    throw std::runtime_error("Surface group profile allocation failed");
  const VkDescriptorBufferInfo counters{s.counters.buffer.buffer,
                                        s.counters.buffer.offset, counterBytes};
  const VkDescriptorImageInfo image{sampler_, view,
                                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
  VkWriteDescriptorSet writes[2]{};
  for (auto &w : writes) {
    w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    w.descriptorCount = 1;
  }
  writes[0].dstSet = program_->sets[index];
  writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[0].pBufferInfo = &counters;
  writes[1].dstSet = images_[index];
  writes[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  writes[1].pImageInfo = &image;
  vkUpdateDescriptorSets(device_, 2, writes, 0, nullptr);
  s.extent = extent;
  s.serial = serial;
}
void SurfaceGroupProfile::record(VkCommandBuffer cmd, unsigned index,
                                 uint64_t serial) {
  auto &s = slots_.at(index);
  if (!selected(serial))
    return;
  if (s.serial != serial || s.recorded)
    throw std::logic_error("Unprepared or repeated surface group profile");
  // Synchronize the previous use of counters/readback and the final ID raster.
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_WRITE_BIT | VK_ACCESS_MEMORY_READ_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT);
  vkCmdFillBuffer(cmd, s.counters.buffer.buffer, s.counters.buffer.offset,
                  counterBytes, 0);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  const VkDescriptorSet sets[]{program_->sets[index], images_[index]};
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                    program_->pipelines[0]);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_->layout,
                          0, 2, sets, 0, nullptr);
  const uint32_t push[]{s.extent.width, s.extent.height};
  vkCmdPushConstants(cmd, program_->layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(push), push);
  vkCmdDispatch(cmd, (push[0] + 7) / 8, (push[1] + 7) / 8, 1);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_READ_BIT);
  const VkBufferCopy copy{s.counters.buffer.offset, s.readback.buffer.offset,
                          counterBytes};
  vkCmdCopyBuffer(cmd, s.counters.buffer.buffer, s.readback.buffer.buffer, 1,
                  &copy);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_HOST_BIT, VK_ACCESS_HOST_READ_BIT);
  s.recorded = true;
}
std::optional<SurfaceGroupProfile::Counts>
SurfaceGroupProfile::counts(unsigned index, uint64_t serial) const {
  const auto &s = slots_.at(index);
  if (!serial || s.serial != serial || !s.recorded)
    return {};
  Counts result;
  std::memcpy(result.data(), s.readback.mapped, counterBytes);
  return result;
}
void SurfaceGroupProfile::report(unsigned index, uint64_t serial) const {
  const auto result = counts(index, serial);
  if (!result)
    return;
  const auto &s = slots_.at(index);
  std::fprintf(
      stderr,
      "OVRSURFACEGROUPS serial=%llu samples=%u width=%u height=%u counts=",
      static_cast<unsigned long long>(serial), uint32_t(samples_),
      s.extent.width, s.extent.height);
  for (size_t i = 0; i < result->size(); ++i)
    std::fprintf(stderr, "%s%u", i ? "," : "", (*result)[i]);
  std::fputc('\n', stderr);
}
} // namespace ovr::detail
