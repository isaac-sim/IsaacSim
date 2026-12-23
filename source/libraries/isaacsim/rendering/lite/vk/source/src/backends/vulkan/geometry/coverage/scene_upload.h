// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../allocation.h"
#include "../../compute/program.h"
#include <ovr/retained_records.h>
#include <algorithm>
#include <cstring>

namespace ovr::detail::coverage_scene {
inline void dependency(VkCommandBuffer cmd,VkPipelineStageFlags from,VkAccessFlags access,
                VkPipelineStageFlags to,VkAccessFlags target) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};b.srcAccessMask=access;b.dstAccessMask=target;
  vkCmdPipelineBarrier(cmd,from,to,0,1,&b,0,nullptr,0,nullptr);
}
inline bool ensure(GeometryAllocation& a,VkDeviceSize bytes,VkBufferUsageFlags usage,bool mapped,const AllocateGeometry& allocate) {
  bytes=std::max<VkDeviceSize>(bytes,16);
  if(a.owner && a.buffer.range>=bytes)return false;
  auto next=allocate(bytes,usage|VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,mapped);
  if(!next.owner)throw ComputeProgram::Unavailable("Coverage scene allocation declined");
  if(!next.buffer.buffer || next.buffer.range<bytes || (mapped && !next.mapped))
    throw std::invalid_argument("Invalid coverage scene allocation");
  a=std::move(next);return true;
}
template<class T> struct Upload {
  GeometryAllocation staging,device;
  typename RetainedRecords<T>::Version committed{},pending{};
  std::vector<typename RetainedRecords<T>::Range> ranges;
  std::vector<VkBufferCopy> copies;
  VkDescriptorBufferInfo descriptor{};
  void prepare(const RetainedRecords<T>& records,const AllocateGeometry& allocate) {
    const auto bytes=VkDeviceSize(std::max(size_t(1),records.size()))*sizeof(T);
    if(ensure(device,bytes,VK_BUFFER_USAGE_TRANSFER_DST_BIT,false,allocate))committed={};
    ensure(staging,bytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,true,allocate);
    descriptor=device.buffer;descriptor.range=bytes;copies.clear();
    if(!records.changesSince(committed,ranges))ranges={{0,records.size()}};
    for(auto r:ranges)if(r.count) {
      const auto offset=VkDeviceSize(r.first)*sizeof(T),count=VkDeviceSize(r.count)*sizeof(T);
      std::memcpy(static_cast<std::byte*>(staging.mapped)+offset,records.data()+r.first,count);
      copies.push_back({staging.buffer.offset+offset,device.buffer.offset+offset,count});
    }
    pending=records.version();
  }
  void record(VkCommandBuffer cmd) const {
    if(!copies.empty())vkCmdCopyBuffer(cmd,staging.buffer.buffer,device.buffer.buffer,uint32_t(copies.size()),copies.data());
  }
  void submitted(){committed=pending;}
};
} // namespace ovr::detail::coverage_scene
