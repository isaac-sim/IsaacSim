// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "view_requests.h"
#include "coverage_view_requests_comp.h"
#include <algorithm>
#include <cmath>
#include <ovr/scene.h>
#include <vector>

namespace ovr::detail {
static_assert(sizeof(Instance) == 208);
namespace {
struct Push {
  std::array<float, 16> matrix;
  std::array<float, 4> eye, viewport;
  std::array<uint32_t, 4> limits;
};
static_assert(sizeof(Push) == 112);
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags from,
             VkPipelineStageFlags destination, VkAccessFlags to) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = from; b.dstAccessMask = to;
  vkCmdPipelineBarrier(cmd, source, destination, 0, 1, &b, 0, nullptr, 0, nullptr);
}
} // namespace
std::array<VkDeviceSize, CoverageViewRequests::BindingCount>
CoverageViewRequests::bufferBytes(Limits l) {
  if (l.candidates > (1u << 20) || l.prototypes > (1u << 20) ||
      l.instances > (1u << 20) || l.directions > 4096 || l.firstMip >= CoverageLayerPreparation::levels)
    throw std::invalid_argument("Invalid coverage request limits");
  return {VkDeviceSize(std::max(1u,l.candidates))*sizeof(Candidate),
          VkDeviceSize(std::max(1u,l.prototypes))*sizeof(CoverageCapture::Prototype),
          VkDeviceSize(std::max(1u,l.instances))*sizeof(Instance),
          VkDeviceSize(std::max(1u,l.directions))*16,
          VkDeviceSize(std::max(1u,l.candidates))*sizeof(CoverageViewCache::Request)};
}
CoverageViewRequests::CoverageViewRequests(VkPhysicalDevice physical, VkDevice device, VkPipelineCache cache)
    : device_(device), program_(physical,device,coverage_view_requests_comp_spv,1,sizeof(Push),BindingCount,cache) {}
void CoverageViewRequests::prepare(unsigned frame,
    const std::array<VkDescriptorBufferInfo, BindingCount>& buffers, Limits limits) {
  auto& s = frames_.at(frame); s.ready = false;
  const auto bytes = bufferBytes(limits);
  if ((limits.candidates + 63) / 64 > program_.limits.maxComputeWorkGroupCount[0])
    throw ComputeProgram::Unavailable("Coverage request dispatch exceeds device limits");
  for (unsigned i = 0; i < BindingCount; ++i) {
    const auto& b = buffers[i];
    if (!b.buffer || b.range < bytes[i] || b.range > program_.limits.maxStorageBufferRange ||
        b.offset % 4 || b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range || (i == Instances && b.range != bytes[i]))
      throw std::invalid_argument("Invalid coverage request buffer");
    const auto& output = buffers[Requests];
    if (i != Requests && b.buffer == output.buffer &&
        b.offset < output.offset + output.range && output.offset < b.offset + b.range)
      throw std::invalid_argument("Aliased coverage request output");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for (unsigned i = 0; i < BindingCount; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = program_.sets[frame]; writes[i].dstBinding = i;
    writes[i].descriptorCount = 1; writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  s = {limits,true};
}
void CoverageViewRequests::record(VkCommandBuffer cmd, unsigned frame, const Camera& camera) {
  const auto& s = frames_.at(frame);
  auto finite = [](float x) { return std::isfinite(x); };
  if (!cmd || !s.ready || !std::all_of(camera.viewProjection.begin(),camera.viewProjection.end(),finite) ||
      !std::all_of(camera.eye.begin(),camera.eye.end(),finite) || !finite(camera.width) ||
      !finite(camera.height) || !finite(camera.maxSourcePixels) || camera.width <= 0 ||
      camera.height <= 0 || camera.maxSourcePixels <= 0)
    throw std::invalid_argument("Invalid coverage request camera/recording");
  if (!s.limits.candidates) return;
  const Push push{camera.viewProjection,camera.eye,
      {camera.width,camera.height,camera.maxSourcePixels,float(CoverageLayerPreparation::side >> s.limits.firstMip)},
      {s.limits.candidates,s.limits.prototypes,s.limits.instances,s.limits.directions}};
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[frame],0,nullptr);
  vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
  vkCmdDispatch(cmd,(s.limits.candidates+63)/64,1,1);
  barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT);
}
std::span<const std::array<float, 4>> CoverageViewRequests::directionGrid() {
  static const auto directions = [] {
    std::vector<std::array<float,4>> result; result.reserve(866);
    const auto append = [&](int x,int y,int z) {
      const double n = std::sqrt(double(x*x+y*y+z*z));
      result.push_back({float(x/n),float(y/n),float(z/n),0});
    };
    for (int z : {-6,0,6}) for (int y : {-6,0,6}) for (int x : {-6,0,6})
      if (x || y || z) append(x,y,z);
    for (int z = -6; z <= 6; ++z) for (int y = -6; y <= 6; ++y) for (int x = -6; x <= 6; ++x)
      if (std::max({std::abs(x),std::abs(y),std::abs(z)}) == 6 &&
          !(x % 6 == 0 && y % 6 == 0 && z % 6 == 0)) append(x,y,z);
    return result;
  }();
  return directions;
}
} // namespace ovr::detail
