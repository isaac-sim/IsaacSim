// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "scene.h"
#include "scene_upload.h"
#include "aggregate_plan.h"
#include "exclusion.h"
#include "diagnostics.h"
#include "radiance.h"
#include "source_raster.h"
#include "../../hdr_display.h"
#include <cmath>
#include <cstdio>
#include <numeric>
#include <ovr/detail/immutable_span.h>
#include <string>

namespace ovr::detail {
using namespace coverage_scene;
namespace {
struct Mapping {
  std::shared_ptr<const void> regional;
  std::vector<uint32_t> map,conditions;
};
std::vector<std::array<float,4>> directions() {
  std::vector<std::array<float,4>> result;result.reserve(386);
  for(int z=-4;z<=4;++z)for(int y=-4;y<=4;++y)for(int x=-4;x<=4;++x)
    if(std::max({std::abs(x),std::abs(y),std::abs(z)})==4) {
      const auto scale=1.f/std::sqrt(float(x*x+y*y+z*z));
      result.push_back({x*scale,y*scale,z*scale,0});
    }
  return result;
}
void imageBarrier(VkCommandBuffer cmd,VkImage image,VkImageLayout before,VkImageLayout after) {
  VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
  b.srcAccessMask=before==VK_IMAGE_LAYOUT_UNDEFINED?0:VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.oldLayout=before;b.newLayout=after;b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
  b.image=image;b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,0,nullptr,0,nullptr,1,&b);
}
}
struct CoverageScene::Impl {
  VkPhysicalDevice physical;VkDevice device;VkPipelineCache pipelineCache;
  AllocateGeometry allocate;AllocateGeometryImage allocateImage;
  VkDeviceSize maxStorageRange{};
  bool profile{};
  uint32_t maxDraws{};
  std::shared_ptr<CoverageGeometryResidency> geometry;
  CoverageSourcePlan plan{{}};
  CoverageAggregatePlan aggregate{{}};
  ImmutableSpanIdentity transparentIdentity;
  RetainedRecords<CoverageExclusion::Blocker> blockers;
  CoverageExclusion exclusion;
  std::unique_ptr<CoverageDiagnostics> diagnostics;
  CoverageResidency residency;
  CoverageHierarchyWork hierarchy;
  CoverageFootprintWork work;
  CoverageFootprintLists lists;
  CoverageRadiance radiance;
  CoverageSourceMask mask;
  CoverageSourceRaster raster;
  CoverageComposition composition;
  HdrDisplay display;
  GeometryAllocation directions;
  std::shared_ptr<Mapping> mapping;
  struct Decisions {
    InstanceView::Version instances;
    RetainedRecords<CoverageHierarchyWork::Candidate>::Version candidates;
    RetainedRecords<geometry::HierarchyNode>::Version nodes;
    RetainedRecords<CoverageCapture::Prototype>::Version prototypes;
    RetainedRecords<CoverageExclusion::Blocker>::Version blockers;
    VkDescriptorBufferInfo instanceBuffer{};
    std::array<float,16> matrix{};
    std::array<float,4> eye{};
    float cameraWidth{},cameraHeight{},maxPixels{};
    uint32_t width{},height{};
    bool same(const Decisions& b) const {
      return instances==b.instances&&candidates==b.candidates&&nodes==b.nodes&&prototypes==b.prototypes&&
        blockers==b.blockers&&instanceBuffer.buffer==b.instanceBuffer.buffer&&instanceBuffer.offset==b.instanceBuffer.offset&&
        instanceBuffer.range==b.instanceBuffer.range&&matrix==b.matrix&&eye==b.eye&&cameraWidth==b.cameraWidth&&
        cameraHeight==b.cameraHeight&&maxPixels==b.maxPixels&&width==b.width&&height==b.height;
    }
  };
  struct Slot {
    Upload<CoverageViewRequests::Candidate> originals;
    Upload<CoverageCapture::Prototype> originalPrototypes;
    Upload<CoverageHierarchyWork::Candidate> candidates;
    Upload<geometry::HierarchyNode> nodes;
    Upload<CoverageCapture::Prototype> prototypes;
    Upload<CoverageMomentTable::Range> ranges;
    Upload<CoverageExclusion::Blocker> blockers;
    GeometryAllocation exclusionMask,filtered,map,masked,flags,statistics,counts,emptyControl;
    GeometryAllocation cuts,requests,selection,outcomes,commands,footprints,control,accepted,heads,links,listState,light,dispatch;
    GeometryImageAllocation image;
    std::shared_ptr<VkImageView> imageView;
    CoverageComposition::Image composed;
    std::shared_ptr<Mapping> mapping;
    VkDescriptorSet materials{};
    bool active{},recorded{},ready{},excluded{},tracked{},reusedDecisions{},composedFrame{};
    Decisions pendingDecisions;
    std::optional<Decisions> decisions;
    uint64_t serial{};
  };
  std::array<Slot,3> slots;
  Impl(VkPhysicalDevice p,VkDevice d,VkPipelineCache c,VkDescriptorSetLayout materials,
       VkDescriptorSetLayout lighting,bool split,bool common,AllocateGeometry a,
       AllocateGeometryImage images,std::shared_ptr<CoverageGeometryResidency> g,bool profiling)
      :physical(p),device(d),pipelineCache(c),allocate(a),allocateImage(images),profile(profiling),geometry(std::move(g)),
       exclusion(p,d,c),residency(p,d,c,materials,split,common,a,images,{8,8,4096,0,0},
         CoverageCapture::Output::DiffuseSurface,CoverageResidency::Representation::Moments),
       hierarchy(p,d,c),work(p,d,c),lists(p,d,c),radiance(p,d,c),mask(p,d,c),
       raster(p,d,c,lighting,materials,{VK_FORMAT_R8G8B8A8_UNORM,VK_FORMAT_R16G16B16A16_SFLOAT},split,common),
       composition(p,d,c),display(d,lighting,HdrDisplay::Input::Coverage) {
    if(!geometry)throw std::invalid_argument("Missing aggregate geometry publisher");
    VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(p,&properties);
    maxStorageRange=properties.limits.maxStorageBufferRange;maxDraws=std::min(65535u,properties.limits.maxDrawIndirectCount);
    const auto grid=ovr::detail::directions();
    ensure(directions,grid.size()*sizeof(grid[0]),0,true,allocate);
    std::memcpy(directions.mapped,grid.data(),grid.size()*sizeof(grid[0]));
  }
  void prepareConsumers(unsigned,const Input&,uint32_t,uint32_t,VkDescriptorBufferInfo);
};
CoverageScene::CoverageScene(VkPhysicalDevice p,VkDevice d,VkPipelineCache cache,VkDescriptorSetLayout materials,
    VkDescriptorSetLayout lighting,bool split,bool common,AllocateGeometry a,
    AllocateGeometryImage images,std::shared_ptr<CoverageGeometryResidency> geometry,bool profile)
    :impl_(std::make_unique<Impl>(p,d,cache,materials,lighting,split,common,std::move(a),std::move(images),std::move(geometry),profile)) {}
CoverageScene::~CoverageScene()=default;
bool CoverageScene::prepare(unsigned slot,std::span<const Draw> draws,InstanceView instances,const Input& input) {
  auto& p=*impl_;auto& s=p.slots.at(slot);
  if(s.active)throw std::logic_error("Coverage scene slot was not retired");
  if(!input.linearColor || input.instances.range>p.maxStorageRange)return false;
  try {
    if(!p.plan.prepare(draws,instances,input.plan) || p.plan.candidates().empty())return false;
    p.aggregate.prepare(p.plan,*p.geometry);
    p.geometry->prepare(slot);
    if(!p.transparentIdentity.matches(input.plan.drawsOwner,input.transparent)) {
      uint64_t total=0;
      for(const auto& draw:input.transparent)if(draw.indexCount) {
        total+=draw.instanceCount;
        if(total>(1u<<20) || uint64_t(draw.firstInstance)+draw.instanceCount>instances.size())
          throw ComputeProgram::Unavailable("Aggregate transparent inventory exceeds budget");
      }
      std::vector<CoverageExclusion::Blocker> next;next.reserve(size_t(total));
      for(const auto& draw:input.transparent)if(draw.indexCount)
        for(uint32_t i=0;i<draw.instanceCount;++i)next.push_back({draw.boundsMin,draw.firstInstance+i,draw.boundsMax,0});
      p.blockers.replace(std::move(next));p.transparentIdentity.remember(input.plan.drawsOwner,input.transparent);
    }
    const auto count=uint32_t(p.aggregate.candidates().size());
    if(input.regionalIdentity && input.regionalMap.size()!=count)
      throw std::invalid_argument("Coverage and regional source domains differ");
    if(!p.mapping || p.mapping->conditions.size()!=count || p.mapping->regional!=input.regionalIdentity) {
      auto next=std::make_shared<Mapping>();next->regional=input.regionalIdentity;
      if(input.regionalIdentity)next->map.assign(input.regionalMap.begin(),input.regionalMap.end());
      else next->map.assign(count,UINT32_MAX);
      CoverageSourceMask::validateMapping(next->map,input.regionalCount);
      next->conditions.resize(count);std::iota(next->conditions.begin(),next->conditions.end(),0u);p.mapping=std::move(next);
    }
    s.candidates.prepare(p.aggregate.candidates(),p.allocate);
    s.ready=p.aggregate.activeNodes()!=0;s.excluded=s.ready&&!p.blockers.empty();s.composedFrame=false;
    auto candidates=s.candidates.descriptor;
    if(s.ready) {
      s.nodes.prepare(p.aggregate.nodes(),p.allocate);s.prototypes.prepare(p.aggregate.prototypes(),p.allocate);
      s.ranges.prepare(p.aggregate.ranges(),p.allocate);
      if(s.excluded) {
        s.blockers.prepare(p.blockers,p.allocate);
        const CoverageExclusion::Limits l{count,uint32_t(p.aggregate.nodes().size()),uint32_t(instances.size()),
          uint32_t(p.blockers.size()),input.width,input.height,0,true};
        const auto bytes=CoverageExclusion::bufferBytes(l);
        ensure(s.exclusionMask,bytes[CoverageExclusion::Mask],VK_BUFFER_USAGE_TRANSFER_DST_BIT,false,p.allocate);
        ensure(s.filtered,bytes[CoverageExclusion::Filtered],0,false,p.allocate);
        p.exclusion.prepare(slot,{candidates,s.prototypes.descriptor,input.instances,s.blockers.descriptor,
          s.exclusionMask.buffer,s.filtered.buffer},l);candidates=s.filtered.buffer;
      }
      p.prepareConsumers(slot,input,count,uint32_t(instances.size()),candidates);
    } else {
      // Cold frames still submit geometry publication. No new renderer owns
      // these candidates until a complete tree is visible in a later frame.
      ensure(s.accepted,VkDeviceSize(count)*4,VK_BUFFER_USAGE_TRANSFER_DST_BIT,false,p.allocate);
    }
    if(ensure(s.map,VkDeviceSize(count)*4,0,true,p.allocate)||s.mapping!=p.mapping)
      std::memcpy(s.map.mapped,p.mapping->map.data(),size_t(count)*4);
    s.mapping=p.mapping;
    if(p.profile) {
      if(!p.diagnostics)p.diagnostics=std::make_unique<CoverageDiagnostics>(p.physical,p.device,p.pipelineCache);
      s.originals.prepare(p.plan.candidates(),p.allocate);s.originalPrototypes.prepare(p.plan.prototypes(),p.allocate);
      constexpr auto bytes=CoverageDiagnostics::ReasonCount*sizeof(CoverageDiagnostics::Count);
      ensure(s.statistics,sizeof(CoverageFootprintWork::Control)+32+bytes,VK_BUFFER_USAGE_TRANSFER_DST_BIT,true,p.allocate);
      ensure(s.counts,bytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,false,p.allocate);
      p.diagnostics->prepare(slot,{s.originals.descriptor,candidates,s.originalPrototypes.descriptor,
        p.directions.buffer,p.directions.buffer,s.accepted.buffer,s.counts.buffer},
        {count,uint32_t(p.plan.prototypes().size()),0,true});
    }
    const CoverageSourceMask::Limits ml{count,input.regionalCount,input.regionalFlagsFirst,
      input.regionalRequests,input.regionalRequestSourcesFirst,true};
    const auto mb=CoverageSourceMask::bufferBytes(ml);
    ensure(s.masked,mb[CoverageSourceMask::MaskedCandidates],0,false,p.allocate);
    ensure(s.flags,mb[CoverageSourceMask::SourceFlags],VK_BUFFER_USAGE_TRANSFER_SRC_BIT,false,p.allocate);
    if(!input.regionalCount)ensure(s.emptyControl,mb[CoverageSourceMask::SelectionControl],0,false,p.allocate);
    p.mask.prepare(slot,{s.accepted.buffer,s.map.buffer,input.regionalCount?input.regionalCandidates:p.directions.buffer,
      input.regionalCount?input.regionalScratch:p.directions.buffer,s.masked.buffer,s.flags.buffer,candidates,
      input.regionalCount?input.regionalControl:s.emptyControl.buffer},ml);
    s.pendingDecisions={.instances=instances.version(),.candidates=p.aggregate.candidates().version(),
      .nodes=p.aggregate.nodes().version(),.prototypes=p.aggregate.prototypes().version(),.blockers=p.blockers.version(),
      .instanceBuffer=input.instances,.width=input.width,.height=input.height};
    s.materials=input.materials;s.tracked=instances.tracked();s.reusedDecisions=false;s.active=true;return true;
  } catch(const ComputeProgram::Unavailable&) {abort(slot);return false;}
    catch(const std::bad_alloc&) {abort(slot);return false;}
    catch(...) {abort(slot);throw;}
}
void CoverageScene::Impl::prepareConsumers(unsigned slot,const Input& input,uint32_t count,uint32_t instanceCount,
    VkDescriptorBufferInfo candidates) {
  auto& s=slots[slot];const auto nodeCount=uint32_t(aggregate.nodes().size());
  // Explicit bounded work storage. Exhaustion retains ordinary regional LOD;
  // no count readback, resize/resubmit loop or per-instance host allocation.
  const auto cutCount=uint32_t(std::min<uint64_t>({524288,maxStorageRange/sizeof(CoverageHierarchyWork::Cut),
    std::max<uint64_t>(4096,aggregate.cutBound())}));
  const auto sourceCount=std::max(count,cutCount),requestCount=std::min(65536u,std::max(1024u,count*4));
  const auto footprintCount=std::min(cutCount,262144u);
  const auto linkCount=uint32_t(std::min<uint64_t>({uint64_t(input.width)*input.height*4,8u<<20,maxStorageRange/8}));
  const auto usage=VK_BUFFER_USAGE_TRANSFER_DST_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT;
  CoverageHierarchyWork::Limits hl{count,nodeCount,instanceCount,386,65536,cutCount,requestCount,4,1};
  const auto hb=CoverageHierarchyWork::bufferBytes(hl);
  ensure(s.cuts,hb[CoverageHierarchyWork::Cuts],usage,false,allocate);
  ensure(s.requests,hb[CoverageHierarchyWork::Requests],usage,false,allocate);
  ensure(s.selection,hb[CoverageHierarchyWork::State],usage|VK_BUFFER_USAGE_TRANSFER_SRC_BIT,false,allocate);
  ensure(s.outcomes,hb[CoverageHierarchyWork::Outcomes],0,false,allocate);
  auto geometryInput=input.geometry;geometryInput.indices=aggregate.indices().buffer.buffer;
  geometryInput.indexOffset=aggregate.indices().buffer.offset;
  CoverageResidency::Source source{input.sourceOwner,candidates,s.prototypes.descriptor,directions.buffer,input.instances,
    input.materials,geometryInput,requestCount,nodeCount,386,instanceCount,uint32_t(geometry->usedBytes()/4),
    CoverageResidency::MomentSource{aggregate.identity(),s.ranges.descriptor,s.requests.buffer,65536,4}};
  if(!residency.prepare(slot,std::move(source)))throw ComputeProgram::Unavailable("Aggregate residency declined");
  const auto output=*residency.output(slot);hl.epoch=output.momentEpoch;
  hierarchy.prepare(slot,{candidates,s.nodes.descriptor,input.instances,directions.buffer,s.ranges.descriptor,output.moments,
    s.cuts.buffer,s.requests.buffer,s.selection.buffer,output.momentUsage,s.outcomes.buffer},hl);
  const CoverageFootprintWork::Limits wl{count,nodeCount,instanceCount,cutCount,sourceCount,footprintCount,maxDraws};
  const auto wb=CoverageFootprintWork::bufferBytes(wl);
  ensure(s.commands,wb[CoverageFootprintWork::Commands],usage,false,allocate);
  ensure(s.footprints,wb[CoverageFootprintWork::Footprints],usage,false,allocate);
  ensure(s.control,wb[CoverageFootprintWork::ControlBuffer],usage|VK_BUFFER_USAGE_TRANSFER_SRC_BIT,false,allocate);
  ensure(s.accepted,wb[CoverageFootprintWork::Accepted],usage,false,allocate);
  work.prepare(slot,{candidates,s.nodes.descriptor,input.instances,s.cuts.buffer,s.selection.buffer,s.commands.buffer,
    s.footprints.buffer,s.control.buffer,s.accepted.buffer,s.outcomes.buffer},wl);
  const CoverageFootprintLists::Limits ll{input.width,input.height,footprintCount,linkCount};
  const auto lb=CoverageFootprintLists::bufferBytes(ll);
  ensure(s.heads,lb[CoverageFootprintLists::Heads],usage,false,allocate);
  ensure(s.links,lb[CoverageFootprintLists::Entries],usage,false,allocate);
  ensure(s.listState,lb[CoverageFootprintLists::State],usage,false,allocate);
  lists.prepare(slot,{s.footprints.buffer,s.control.buffer,s.heads.buffer,s.links.buffer,s.listState.buffer},ll);
  const CoverageRadiance::Limits rl{footprintCount,cutCount,nodeCount,instanceCount,input.lightCount,input.cells,input.lightIndices};
  const auto rb=CoverageRadiance::bufferBytes(rl);
  ensure(s.light,rb[CoverageRadiance::Radiance],usage,false,allocate);
  ensure(s.dispatch,rb[CoverageRadiance::Dispatch],usage,false,allocate);
  radiance.prepare(slot,{s.footprints.buffer,s.control.buffer,s.cuts.buffer,s.nodes.descriptor,input.instances,input.lights,
    s.light.buffer,s.dispatch.buffer,input.clusterCounts,input.clusterIndices},input.lighting,input.clusters,rl);
  raster.prepare(slot,{input.instances,s.prototypes.descriptor,s.commands.buffer,s.control.buffer},geometryInput,
    {instanceCount,nodeCount,sourceCount,maxDraws});
  if(!s.image.owner||s.composed.width!=input.width||s.composed.height!=input.height) {
    VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};info.imageType=VK_IMAGE_TYPE_2D;
    info.format=VK_FORMAT_R16G16B16A16_SFLOAT;info.extent={input.width,input.height,1};info.mipLevels=info.arrayLayers=1;
    info.samples=VK_SAMPLE_COUNT_1_BIT;info.tiling=VK_IMAGE_TILING_OPTIMAL;
    info.usage=VK_IMAGE_USAGE_STORAGE_BIT|VK_IMAGE_USAGE_SAMPLED_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    auto image=allocateImage(info);if(!image.owner)throw ComputeProgram::Unavailable("Aggregate composition image declined");
    auto view=std::shared_ptr<VkImageView>(new VkImageView{},[d=device](VkImageView* v){vkDestroyImageView(d,*v,nullptr);delete v;});
    VkImageViewCreateInfo create{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};create.image=image.image;
    create.viewType=VK_IMAGE_VIEW_TYPE_2D;create.format=info.format;create.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
    const auto result=vkCreateImageView(device,&create,nullptr,view.get());
    if(result==VK_ERROR_OUT_OF_DEVICE_MEMORY||result==VK_ERROR_OUT_OF_HOST_MEMORY)
      throw ComputeProgram::Unavailable("Aggregate output view allocation declined");
    if(result!=VK_SUCCESS)throw std::runtime_error("Aggregate output view Vulkan error "+std::to_string(result));
    s.imageView=std::move(view);s.image=std::move(image);
  }
  s.composed={s.image.image,{VK_NULL_HANDLE,*s.imageView,VK_IMAGE_LAYOUT_GENERAL},input.width,input.height,VK_FORMAT_R16G16B16A16_SFLOAT};
  composition.prepare(slot,{s.footprints.buffer,s.control.buffer,s.heads.buffer,s.links.buffer,s.light.buffer},
    input.sourceColor,input.sourceDepth,s.composed,{input.width,input.height,footprintCount,linkCount,1,true});
  display.prepareCoverage(slot,*s.imageView,input.sourceDepth.view.imageView,s.control.buffer,s.heads.buffer);

}
void CoverageScene::record(VkCommandBuffer cmd,unsigned slot,const CoverageViewRequests::Camera& camera,
    VkQueryPool queries,uint32_t queryBase) {
  auto& p=*impl_;auto& s=p.slots.at(slot);
  if(!s.active||s.recorded)throw std::logic_error("Invalid coverage scene recording order");
  const auto stamp=[&](unsigned offset){if(queries)vkCmdWriteTimestamp2(cmd,VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,queries,queryBase+offset);};
  stamp(0);
  dependency(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
    VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT);
  p.geometry->record(cmd,slot);s.candidates.record(cmd);
  if(p.profile){s.originals.record(cmd);s.originalPrototypes.record(cmd);}
  if(s.ready){s.nodes.record(cmd);s.prototypes.record(cmd);s.ranges.record(cmd);if(s.excluded)s.blockers.record(cmd);}
  else vkCmdFillBuffer(cmd,s.accepted.buffer.buffer,s.accepted.buffer.offset,s.mapping->conditions.size()*4,0);
  dependency(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT);
  auto& key=s.pendingDecisions;key.matrix=camera.viewProjection;key.eye=camera.eye;
  key.cameraWidth=camera.width;key.cameraHeight=camera.height;key.maxPixels=camera.maxSourcePixels;
  s.reusedDecisions=s.tracked&&s.decisions&&key.same(*s.decisions);stamp(1);
  if(s.ready) {
    if(s.excluded&&!s.reusedDecisions)p.exclusion.record(cmd,slot,camera.viewProjection);
    stamp(2);
    p.residency.recordMoments(cmd,slot,[&](VkCommandBuffer command,const CoverageResidency::Output&) {
      CoverageHierarchyWork::Camera c;static_cast<CoverageViewRequests::Camera&>(c)=camera;
      p.hierarchy.record(command,slot,c);
    },queries,queryBase+3);
    // Footprints use reversed camera depth, matching ordinary source depth.
    auto reversed=camera.viewProjection;
    for(unsigned c=0;c<4;++c)reversed[c*4+2]=reversed[c*4+3]-reversed[c*4+2];
    p.work.record(cmd,slot,{reversed,camera.width,camera.height,-1,.25f/16},[&](VkCommandBuffer command) {
      p.lists.record(command,slot);stamp(9);p.radiance.record(command,slot);
    });stamp(10);
  } else for(unsigned i=2;i<=10;++i)stamp(i);
  p.mask.recordRegional(cmd,slot);stamp(11);
  if(p.profile) {
    p.diagnostics->record(cmd,slot);
    if(s.ready) {
    dependency(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_WRITE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_READ_BIT);
    const VkBufferCopy copy{s.control.buffer.offset,s.statistics.buffer.offset,sizeof(CoverageFootprintWork::Control)};
    vkCmdCopyBuffer(cmd,s.control.buffer.buffer,s.statistics.buffer.buffer,1,&copy);
    const auto cache=p.residency.output(slot)->cacheCounts;
    const VkBufferCopy counts{cache.offset,s.statistics.buffer.offset+sizeof(CoverageFootprintWork::Control),16};
    vkCmdCopyBuffer(cmd,cache.buffer,s.statistics.buffer.buffer,1,&counts);
    const VkBufferCopy selection{s.selection.buffer.offset,s.statistics.buffer.offset+sizeof(CoverageFootprintWork::Control)+16,16};
    vkCmdCopyBuffer(cmd,s.selection.buffer.buffer,s.statistics.buffer.buffer,1,&selection);
    } else vkCmdFillBuffer(cmd,s.statistics.buffer.buffer,s.statistics.buffer.offset,sizeof(CoverageFootprintWork::Control)+32,0);
    const VkBufferCopy diagnosticCopy{s.counts.buffer.offset,s.statistics.buffer.offset+sizeof(CoverageFootprintWork::Control)+32,
      CoverageDiagnostics::ReasonCount*sizeof(CoverageDiagnostics::Count)};
    vkCmdCopyBuffer(cmd,s.counts.buffer.buffer,s.statistics.buffer.buffer,1,&diagnosticCopy);
    dependency(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_HOST_BIT,VK_ACCESS_HOST_READ_BIT);
  }
  stamp(12);s.recorded=true;
}
void CoverageScene::recordFlags(VkCommandBuffer cmd,unsigned slot,bool retainedSeed) const {
  if(retainedSeed)impl_->mask.recordSeedFlags(cmd,slot);else impl_->mask.recordFlags(cmd,slot);
}
void CoverageScene::recordSelectionMask(VkCommandBuffer cmd,unsigned slot) const {impl_->mask.recordSelection(cmd,slot);}
bool CoverageScene::decisionsReused(unsigned slot) const {return impl_->slots.at(slot).reusedDecisions;}
void CoverageScene::draw(VkCommandBuffer cmd,unsigned slot,VkDescriptorSet lighting,std::span<const float,16> camera) const {
  const auto& s=impl_->slots.at(slot);if(s.ready)impl_->raster.draw(cmd,slot,lighting,s.materials,camera);
}
void CoverageScene::compose(VkCommandBuffer cmd,unsigned slot,VkDescriptorSet lighting,VkImageView output) {
  auto& p=*impl_;auto& s=p.slots.at(slot);if(!s.ready)return;
  imageBarrier(cmd,s.image.image,VK_IMAGE_LAYOUT_UNDEFINED,VK_IMAGE_LAYOUT_GENERAL);
  p.composition.record(cmd,slot);
  imageBarrier(cmd,s.image.image,VK_IMAGE_LAYOUT_GENERAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
  p.display.record(cmd,slot,lighting,output,s.composed.width,s.composed.height,{});s.composedFrame=true;
}
VkImage CoverageScene::linearImage(unsigned slot) const {
  const auto& s=impl_->slots.at(slot);return s.composedFrame?s.image.image:VK_NULL_HANDLE;
}
void CoverageScene::submitted(unsigned slot,uint64_t serial) {
  auto& p=*impl_;auto& s=p.slots.at(slot);
  if(!s.active||!s.recorded)throw std::logic_error("Invalid coverage submission");
  if(s.ready){p.residency.submitted(slot);s.nodes.submitted();s.prototypes.submitted();s.ranges.submitted();if(s.excluded)s.blockers.submitted();}
  p.geometry->submitted(slot);s.candidates.submitted();
  if(p.profile){s.originals.submitted();s.originalPrototypes.submitted();}
  s.decisions=s.tracked?std::optional(s.pendingDecisions):std::nullopt;s.serial=serial;
}
void CoverageScene::abort(unsigned slot) {
  auto& p=*impl_;p.residency.abort(slot);p.geometry->abort(slot);
  auto& s=p.slots.at(slot);s.active=s.recorded=s.composedFrame=false;
}
void CoverageScene::retire(unsigned slot) {
  auto& p=*impl_;p.residency.retire(slot);auto& s=p.slots.at(slot);
  if(p.profile&&s.active&&s.recorded) {
    CoverageFootprintWork::Control control{};std::array<uint32_t,4> cache{},selection{};
    if(s.ready){std::memcpy(&control,s.statistics.mapped,sizeof(control));
      std::memcpy(cache.data(),static_cast<std::byte*>(s.statistics.mapped)+sizeof(control),16);
      std::memcpy(selection.data(),static_cast<std::byte*>(s.statistics.mapped)+sizeof(control)+16,16);}
    std::fprintf(stderr,"OVRCOVERAGEREUSE serial=%llu reused=%u tracked=%u\n",
      static_cast<unsigned long long>(s.serial),unsigned(s.reusedDecisions),unsigned(s.tracked));
    std::fprintf(stderr,"OVRAGGREGATE serial=%llu sources=%zu source-draws=%u footprints=%u flags=%u ready=%u jobs=%u miss-keys=%u probe-exhausted=%u cuts=%u requests=%u selection-flags=%u complete-candidates=%u\n",
      static_cast<unsigned long long>(s.serial),s.mapping->conditions.size(),control.sourceCount,control.footprintCount,
      control.flags,unsigned(s.ready),cache[0],cache[1],cache[2],selection[0],selection[1],selection[2],selection[3]);
    std::array<CoverageDiagnostics::Count,4> decisions{};
    std::memcpy(decisions.data(),static_cast<std::byte*>(s.statistics.mapped)+sizeof(control)+32,sizeof(decisions));
    constexpr const char* names[]{"disabled","bypass","ordinary","owned"};
    std::fprintf(stderr,"OVRAGGREGATEDECISIONS serial=%llu sources=%zu",static_cast<unsigned long long>(s.serial),s.mapping->conditions.size());
    for(unsigned i=0;i<decisions.size();++i)std::fprintf(stderr," %s=%u %s-indices=%llu",names[i],decisions[i].sources,names[i],
      static_cast<unsigned long long>(decisions[i].indices()));
    std::fprintf(stderr,"\n");
  }
  s.active=s.recorded=false;
}
std::span<const uint32_t> CoverageScene::conditions(unsigned slot) const {return impl_->slots.at(slot).mapping->conditions;}
std::shared_ptr<const void> CoverageScene::conditionIdentity(unsigned slot) const {return impl_->slots.at(slot).mapping;}
VkDescriptorBufferInfo CoverageScene::flags(unsigned slot) const {
  const auto& s=impl_->slots.at(slot);auto b=s.flags.buffer;b.range=s.mapping->conditions.size()*4;return b;
}
VkDescriptorBufferInfo CoverageScene::candidates(unsigned slot) const {return impl_->slots.at(slot).masked.buffer;}
} // namespace ovr::detail
