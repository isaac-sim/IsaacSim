// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "camera_work.h"
#include <algorithm>
#include <stdexcept>

namespace ovr::detail {
void CameraWork::prepareBatches(Plan &plan) {
  plan.batches.clear();plan.batchGroups.clear();plan.prefixGroups.clear();
  const auto compatible=[](const Batch& a,const Batch& b) {
    return a.opacity==b.opacity && a.cull==b.cull &&
        a.clockwise==b.clockwise && a.materialClass==b.materialClass &&
        a.rebasedIndices==b.rebasedIndices;
  };
  const uint32_t bins=plan.classified?3:1;
  const uint32_t blocks=uint32_t(plan.blocks.size()),virtualBlocks=plan.outputBlocks;
  uint32_t i=0;
  for(uint32_t bin=0;bin<bins;++bin) for(auto block:plan.blocks) {
    if(bin && !block.cull)continue;
    block.countIndex=i;
    block.firstCommand=i*blockSize*plan.commandRuns;
    if(bin==1)block.clockwise=!block.clockwise;
    if(bin==2)block.cull=false;
    if(mode_==Mode::Indexed && !plan.batches.empty() &&
        compatible(plan.batches.back(),block) &&
        uint64_t(block.maxCommands)+plan.batches.back().maxCommands<=maxDraws_) {
      plan.batches.back().maxCommands+=block.maxCommands;
      ++plan.batchGroups.back()[1];
    } else {
      plan.batches.push_back(block);
      plan.batchGroups.push_back({i,1,0,0});
    }
    ++i;
  }
  if(i!=virtualBlocks)throw std::logic_error("Camera output plane count differs from plan");
  size_t compactGroups=0;
  for(uint32_t i=0;i<plan.batches.size();++i) {
    auto group=plan.batchGroups[i];
    // A singleton already has contiguous commands and a valid source count.
    // Leave it untouched instead of scheduling a workgroup to copy its count.
    if(group[1]==1) {
      if(mode_==Mode::Indexed) {group[2]=group[0];plan.prefixGroups.push_back(group);}
      continue;
    }
    plan.batches[i].countIndex=virtualBlocks+uint32_t(compactGroups);
    group[2]=plan.batches[i].countIndex;
    plan.batchGroups[compactGroups++]=group;
  }
  plan.batchGroups.resize(compactGroups);
  plan.prefixGroups.insert(plan.prefixGroups.begin(),plan.batchGroups.begin(),plan.batchGroups.end());
  // The existing auxiliary binding holds optional diagnostics followed by
  // immutable group metadata. Reserve for worst-case group count so state
  // changes need no allocation while the record capacity remains sufficient.
  plan.groupOffsetWords=profile_?uint32_t(plan.inputs->scratch.size()*(meshletMode_?3:1)):0;
  plan.classStateOffsetWords=plan.groupOffsetWords+virtualBlocks*4;
  plan.auxiliaryBytes=VkDeviceSize(plan.classStateOffsetWords)*4+(bins>1?blocks*4:0);
  if(plan.inputs->workEstimate.rebasedRecords) {
    plan.vertexOffsetWords=uint32_t(plan.auxiliaryBytes/4);
    plan.auxiliaryBytes+=plan.inputs->vertexOffsets.size()*sizeof(int32_t);
  }
  if(plan.auxiliaryBytes>maxRange_) {
    if(plan.inputs->workEstimate.rebasedRecords)
      throw Unavailable("Rebased camera metadata exceeds device storage range");
    throw std::runtime_error("Camera batch metadata exceeds device storage range");
  }
  // The existing fourth group word names the optional base-vertex array.
  // It is otherwise zero and is ignored by both compaction algorithms.
  for(auto& group:plan.prefixGroups)group[3]=plan.vertexOffsetWords;
}

void CameraWork::recordCompaction(VkCommandBuffer command,const Slot &slot) {
  const auto& plan=*slot.plan;
  if(plan.batchGroups.empty())return;
  VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  barrier.srcStageMask=barrier.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.srcAccessMask=VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  barrier.dstAccessMask=VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount=1;dependency.pMemoryBarriers=&barrier;
  vkCmdPipelineBarrier2(command,&dependency);
  if (slot.parallelCompact) {
    vkCmdBindPipeline(command,VK_PIPELINE_BIND_POINT_COMPUTE,compactPrefixPipeline_);
    vkCmdBindDescriptorSets(command,VK_PIPELINE_BIND_POINT_COMPUTE,compactComputeLayout_,0,1,&slot.compactSet,0,nullptr);
    for(uint32_t first=0;first<plan.prefixGroups.size();) {
      const uint32_t count=std::min<uint32_t>(maxGroups_,uint32_t(plan.prefixGroups.size())-first);
      const uint32_t settings[]{plan.commandRuns,plan.groupOffsetWords+first*4,plan.outputBlocks*2,0};
      vkCmdPushConstants(command,compactComputeLayout_,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(settings),settings);
      vkCmdDispatch(command,count,1,1);first+=count;
    }
    vkCmdPipelineBarrier2(command,&dependency);
    vkCmdBindPipeline(command,VK_PIPELINE_BIND_POINT_COMPUTE,compactScatterPipeline_);
    for(uint32_t first=0;first<plan.outputBlocks;) {
      const uint32_t count=std::min(maxGroups_,plan.outputBlocks-first);
      const uint32_t settings[]{plan.commandRuns,plan.groupOffsetWords,plan.outputBlocks*2,first};
      vkCmdPushConstants(command,compactComputeLayout_,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(settings),settings);
      vkCmdDispatch(command,count,1,1);first+=count;
    }
    return;
  }
  vkCmdBindPipeline(command,VK_PIPELINE_BIND_POINT_COMPUTE,compactPipeline_);
  vkCmdBindDescriptorSets(command,VK_PIPELINE_BIND_POINT_COMPUTE,computeLayout_,0,1,&slot.set,0,nullptr);
  for(uint32_t first=0;first<plan.batchGroups.size();) {
    const uint32_t count=std::min<uint32_t>(maxGroups_,uint32_t(plan.batchGroups.size())-first);
    const uint32_t settings[]{plan.commandRuns,plan.groupOffsetWords+first*4};
    vkCmdPushConstants(command,computeLayout_,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(settings),settings);
    vkCmdDispatch(command,count,1,1);first+=count;
  }
}
} // namespace ovr::detail
