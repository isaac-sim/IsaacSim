// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "instance_transforms.h"
#include "instance_transforms_comp.h"
#include "instance_transforms_strict_comp.h"
#include "instance_transforms_raw_comp.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ovr::detail {
namespace {
bool affine(std::span<const double,16> matrix) {
  // Shape rejection must not inspect a signaling NaN using the caller's FP
  // exception mode. Both signed zero encodings are valid affine zeroes.
  for (unsigned i : {3u,7u,11u})
    if (std::bit_cast<uint64_t>(matrix[i]) & UINT64_C(0x7fffffffffffffff)) return false;
  return std::bit_cast<uint64_t>(matrix[15]) == UINT64_C(0x3ff0000000000000);
}
std::span<const uint32_t> shader(VkPhysicalDevice physical, FactorArithmetic mode, InstanceTransforms::Input input) {
  if (!InstanceTransforms::supported(physical, mode))
    throw std::invalid_argument("Unsupported GPU factor arithmetic mode");
  if (input==InstanceTransforms::Input::Binary64) {
    if (mode!=FactorArithmetic::StrictRte)
      throw std::invalid_argument("Binary64 factor input requires strict arithmetic");
    return instance_transforms_raw_comp_spv;
  }
  if (input!=InstanceTransforms::Input::Encoded) throw std::invalid_argument("Unknown factor input layout");
  if (mode == FactorArithmetic::StrictRte) return instance_transforms_strict_comp_spv;
  return instance_transforms_comp_spv;
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 src, VkAccessFlags2 sa,
             VkPipelineStageFlags2 dst, VkAccessFlags2 da) {
  VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  b.srcStageMask = src; b.srcAccessMask = sa;
  b.dstStageMask = dst; b.dstAccessMask = da;
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.memoryBarrierCount = 1; info.pMemoryBarriers = &b;
  vkCmdPipelineBarrier2(cmd, &info);
}
}
InstanceTransforms::Matrix InstanceTransforms::encode(std::span<const double, 16> m,
                                                      FactorArithmetic mode) {
  Matrix result;
  if (mode == FactorArithmetic::StrictRte && !affine(m))
    throw std::invalid_argument("Strict GPU factors must be affine");
  if (!encodeFactorMatrix(m, result, mode))
    throw std::invalid_argument("Unrepresentable GPU transform factor");
  return result;
}
void InstanceTransforms::encodeBatch(std::span<const std::array<double,16>> values,
                                     std::span<const uint32_t> indices,
                                     std::span<std::byte> output, FactorArithmetic mode) {
  if (mode == FactorArithmetic::StrictRte)
    for (uint32_t index : indices) {
      if (index >= values.size())
        throw std::invalid_argument("Invalid GPU transform factor index");
      if (!affine(values[index]))
        throw std::invalid_argument("Strict GPU factors must be affine");
    }
  if (!encodeFactorBatch(values, indices, output, mode))
    throw std::invalid_argument("Unrepresentable GPU transform factor batch");
}
void InstanceTransforms::encodeRows(std::span<const std::array<double,16>> values,
                                    std::span<const uint32_t> indices,unsigned firstRow,unsigned rowCount,
                                    std::span<std::byte> output,FactorArithmetic mode) {
  if (mode==FactorArithmetic::StrictRte)
    for (uint32_t index:indices) {
      if (index>=values.size() || !affine(values[index]))
        throw std::invalid_argument("Invalid strict GPU factor row source");
    }
  if (!encodeFactorRows(values,indices,firstRow,rowCount,output,mode))
    throw std::invalid_argument("Unrepresentable GPU factor rows");
}
bool InstanceTransforms::supported(VkPhysicalDevice physical, FactorArithmetic mode) {
  if (mode == FactorArithmetic::Baseline) return true;
  if (mode != FactorArithmetic::StrictRte || !physical) return false;
  VkPhysicalDeviceFloatControlsProperties controls{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FLOAT_CONTROLS_PROPERTIES};
  VkPhysicalDeviceProperties2 properties{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext = &controls;
  vkGetPhysicalDeviceProperties2(physical, &properties);
  return controls.shaderRoundingModeRTEFloat32 && controls.shaderSignedZeroInfNanPreserveFloat32;
}
InstanceTransforms::InstanceTransforms(VkPhysicalDevice physical, VkDevice device,
                                       FactorArithmetic mode, Input input, VkPipelineCache pipelineCache)
    : device_(device), program_(physical, device, shader(physical, mode, input),
                               1, 20, BindingCount, pipelineCache) {}
void InstanceTransforms::prepare(unsigned index,
    const std::array<VkDescriptorBufferInfo, BindingCount>& buffers,
    uint32_t parents, uint32_t locals, uint32_t instances) {
  auto& s = slots_.at(index);
  s.ready = false;
  if (!parents || !locals || !instances)
    throw std::invalid_argument("Empty GPU transform storage");
  const std::array<VkDeviceSize, BindingCount> minimum{
      VkDeviceSize(parents) * sizeof(Matrix), VkDeviceSize(locals) * sizeof(Matrix),
      VkDeviceSize(instances) * sizeof(uint32_t),
      VkDeviceSize(instances) * 64, 4};
  for (unsigned i = 0; i < BindingCount; ++i) {
    const auto& b = buffers[i];
    if (!b.buffer || b.range < minimum[i] ||
        b.range > program_.limits.maxStorageBufferRange ||
        (i<=Locals && b.range!=minimum[i]) ||
        (i==Status && b.offset%4) ||
        b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range)
      throw std::invalid_argument("Invalid GPU transform buffer");
    for (unsigned j = 0; j < i; ++j)
      if ((i >= Worlds || j >= Worlds) && b.buffer == buffers[j].buffer &&
          b.offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < b.offset + b.range)
        throw std::invalid_argument("Overlapping GPU transform buffers");
  }
  std::array<VkWriteDescriptorSet, BindingCount> writes{};
  for (unsigned i = 0; i < BindingCount; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = program_.sets[index]; writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, BindingCount, writes.data(), 0, nullptr);
  s = {buffers[Status], parents, locals, instances, true};
}
bool InstanceTransforms::record(VkCommandBuffer cmd, unsigned index,
                               std::span<const Range> ranges, bool clearStatus) const {
  const auto& s = slots_.at(index);
  if (!s.ready) throw std::logic_error("Unprepared GPU transform slot");
  uint64_t end = 0;
  for (const auto r : ranges) {
    if (!r.count || r.parent >= s.parents || r.first < end ||
        r.first >= s.instances || r.count > s.instances - r.first)
      throw std::invalid_argument("Invalid/overlapping GPU transform work");
    end = uint64_t(r.first) + r.count;
  }
  if (ranges.empty()) return false;
  if (clearStatus) {
    barrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
        VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
        VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
    vkCmdFillBuffer(cmd, s.status.buffer, s.status.offset, 4, 0);
  }
  // Covers preceding factor uploads and earlier use of the output stream.
  barrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
      VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
      VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[0]);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                         0, 1, &program_.sets[index], 0, nullptr);
  const uint64_t maximum = uint64_t(program_.limits.maxComputeWorkGroupCount[0]) * 64;
  for (auto r : ranges) {
    while (r.count) {
      const uint32_t count = uint32_t(std::min<uint64_t>(r.count, maximum));
      const uint32_t push[]{r.first, count, r.parent, s.locals, uint32_t(!clearStatus)};
      vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT,
                         0, sizeof(push), push);
      vkCmdDispatch(cmd, uint32_t((uint64_t(count) + 63) / 64), 1, 1);
      r.first += count; r.count -= count;
    }
  }
  // All dispatches have disjoint world destinations. Publish once for culling,
  // visibility, motion and graphics consumers in the same command stream.
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
      VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT);
  return true;
}
} // namespace ovr::detail
