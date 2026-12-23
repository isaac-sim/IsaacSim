// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "regional_scene.h"
#include <stdexcept>

namespace ovr::detail {
namespace {
void transferBarrier(VkCommandBuffer cmd,bool before) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=before?VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT:VK_ACCESS_TRANSFER_WRITE_BIT;
  b.dstAccessMask=before?VK_ACCESS_TRANSFER_READ_BIT|VK_ACCESS_TRANSFER_WRITE_BIT:
      VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,before?VK_PIPELINE_STAGE_ALL_COMMANDS_BIT:VK_PIPELINE_STAGE_TRANSFER_BIT,
      before?VK_PIPELINE_STAGE_TRANSFER_BIT:VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,1,&b,0,nullptr,0,nullptr);
}
VkDeviceSize prefixBytes(uint32_t requests) {
  // Command generation mutates header/status only. The request class plane,
  // compact-source map, requests/specifications and selected masks stay in place.
  return VkDeviceSize(RegionalWork::headerWords+requests)*sizeof(uint32_t);
}
}
bool RegionalScene::prepareSelectionRetention(unsigned index) {
  auto& s=slots_.at(index);
  if(!s.active || s.seedExcluded || s.selected || s.finalized)
    throw std::logic_error("Invalid regional selection retention preparation");
  const auto bytes=prefixBytes(s.work.requests);
  if(!s.selectionPrefix.owner || s.selectionPrefix.buffer.range<bytes)s.selectionValid=false;
  if(!ensure(s.selectionPrefix,bytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,false))
    return false;
  // The caller records a seed that excludes all potentially replaced sources,
  // not just current acceptances. Admission must also include all candidates.
  overrideAdmissionCandidates(index,s.candidates.buffer);
  s.selectionPrepared=true;
  return true;
}
void RegionalScene::saveSelection(VkCommandBuffer cmd,unsigned index) {
  auto& s=slots_.at(index);
  if(!s.selectionPrepared || !s.selected || s.finalized || s.selectionRecorded)
    throw std::logic_error("Invalid regional selection save order");
  transferBarrier(cmd,true);
  const VkBufferCopy copy{0,0,prefixBytes(s.work.requests)};
  vkCmdCopyBuffer(cmd,s.control.buffer.buffer,s.selectionPrefix.buffer.buffer,1,&copy);
  transferBarrier(cmd,false);
  s.selectionRecorded=true;
}
void RegionalScene::restoreSelection(VkCommandBuffer cmd,unsigned index,VkQueryPool queries,uint32_t first) {
  auto& s=slots_.at(index);
  if(!s.selectionPrepared || !s.selectionValid || s.selected || s.finalized || s.selectionRecorded)
    throw std::logic_error("Invalid regional selection restore order");
  if(queries)vkCmdWriteTimestamp(cmd,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,queries,first);
  transferBarrier(cmd,true);
  const VkBufferCopy copy{0,0,prefixBytes(s.work.requests)};
  vkCmdCopyBuffer(cmd,s.selectionPrefix.buffer.buffer,s.control.buffer.buffer,1,&copy);
  // Seed exclusion cleared these flags. Status scatter covers only admitted
  // requests: unadmitted sources must retain ordinary fallback every frame.
  const auto flags=conditionFlags(index);
  vkCmdFillBuffer(cmd,flags.buffer,flags.offset,flags.range,RegionalAdmission::fallbackStatus);
  transferBarrier(cmd,false);
  for(uint32_t i=1;i<4;++i)
    if(queries)vkCmdWriteTimestamp(cmd,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,queries,first+i);
  s.selected=s.selectionRecorded=true;
  s.nodeOcclusionUsed=s.seedExcluded && s.workOcclusionReady;
}
} // namespace ovr::detail
