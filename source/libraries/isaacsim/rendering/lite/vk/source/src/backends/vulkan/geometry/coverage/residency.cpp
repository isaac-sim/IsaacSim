// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "residency.h"
#include <algorithm>
#include <string>

namespace ovr::detail {
namespace {
using Cache = CoverageViewCache;
using Layers = CoverageLayerPreparation;
using Capture = CoverageCapture;
enum Buffer { Work, Jobs, Done, Statistics, Counts, Views, Status, SurfaceSums, MomentPartials, MomentRecords, BufferCount };
enum class State { Retired, Prepared, Recording, Recorded, Submitted };
bool sameOwner(const std::shared_ptr<const void>& a,const std::shared_ptr<const void>& b) {
  return a.get()==b.get() && !a.owner_before(b) && !b.owner_before(a);
}
void check(VkResult r) {
  if (r == VK_ERROR_OUT_OF_HOST_MEMORY || r == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      r == VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Coverage residency unavailable");
  if (r != VK_SUCCESS) throw std::runtime_error("Coverage residency Vulkan " + std::to_string(r));
}
struct ImageViews {
  VkDevice device{};
  GeometryImageAllocation allocation;
  std::vector<VkImageView> views;
  VkSampler sampler{};
  ~ImageViews() {
    vkDestroySampler(device, sampler, nullptr);
    for (auto view : views) vkDestroyImageView(device, view, nullptr);
  }
  ImageViews(VkDevice d, GeometryImageAllocation a, VkFormat format,
             VkImageAspectFlags aspect, uint32_t n, bool mipViews) : device(d), allocation(std::move(a)) {
    try {
      views.resize(n);
      for (uint32_t i = 0; i < n; ++i) {
        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = allocation.image; view.format = format;
        view.viewType = mipViews ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
        view.subresourceRange = {aspect, mipViews ? i : 0, 1, mipViews ? 0 : i,
                                mipViews ? VK_REMAINING_ARRAY_LAYERS : 1};
        check(vkCreateImageView(device, &view, nullptr, &views[i]));
      }
      VkSamplerCreateInfo samplerInfo{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
      samplerInfo.magFilter = samplerInfo.minFilter = mipViews ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
      samplerInfo.mipmapMode = mipViews ? VK_SAMPLER_MIPMAP_MODE_LINEAR : VK_SAMPLER_MIPMAP_MODE_NEAREST;
      samplerInfo.maxLod = mipViews ? float(n - 1) : 0;
      samplerInfo.addressModeU = samplerInfo.addressModeV = samplerInfo.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
      check(vkCreateSampler(device, &samplerInfo, nullptr, &sampler));
    } catch (...) {
      for (auto view : views) vkDestroyImageView(device, view, nullptr);
      throw;
    }
  }
  void initialize(VkCommandBuffer cmd, VkImageAspectFlags aspect) const {
    VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED; b.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = allocation.image; b.subresourceRange = {aspect, 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};
    b.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                         0, 0, nullptr, 0, nullptr, 1, &b);
    // Capture's indirect clears initialize only active jobs. Unready atlas slots
    // are never sampled. No full-image clear or upload is required at creation.
  }
};
} // namespace
struct CoverageResidency::Atlas {
  GeometryAllocation entries, metadata, moments, momentUsage;
  std::unique_ptr<ImageViews> image, albedo, normals;
  std::shared_ptr<const void> layout;
  uint32_t momentCount{}, momentWays{}, nodeCount{}, directionCount{};
  uint64_t generation{};
  bool initialized{};
};
struct CoverageResidency::Scratch {
  std::array<GeometryAllocation, BufferCount> buffers;
  std::unique_ptr<ImageViews> depth, albedo, normals;
  bool initialized{};
};
struct CoverageResidency::Frame {
  GeometryAllocation requests, results;
  std::shared_ptr<Atlas> atlas;
  Source source;
  uint32_t epoch{};
  State state{State::Retired};
};
CoverageResidency::CoverageResidency(VkPhysicalDevice physical, VkDevice device, VkPipelineCache pipelineCache,
    VkDescriptorSetLayout materials, bool split, bool common, AllocateGeometry allocate,
    AllocateGeometryImage allocateImage, Limits limits, Capture::Output output, Representation representation)
    : device_(device), allocate_(std::move(allocate)), allocateImage_(std::move(allocateImage)), limits_(limits),
      output_(output), cache_(physical, device, pipelineCache),
      capture_(physical, device, pipelineCache, materials, split, common, output), scratch_(std::make_unique<Scratch>()) {
  Cache::bufferBytes({0, limits.slots, limits.buckets, limits.budget, 1});
  Layers::bufferBytes({limits.budget, limits.slots, limits.firstMip});
  if(limits.surfaceMipOffset>=Layers::levels-limits.firstMip)
    throw std::invalid_argument("Coverage material mip range is empty");
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  const bool moments = representation == Representation::Moments;
  if (moments && (output != Capture::Output::DiffuseSurface || !limits.momentBytes))
    throw std::invalid_argument("Aggregate moments require surface capture and a storage budget");
  if ((!moments && (limits.slots > properties.limits.maxImageArrayLayers ||
      (output == Capture::Output::DiffuseSurface && limits.slots > properties.limits.maxImageArrayLayers / 4))) ||
      limits.budget > properties.limits.maxImageArrayLayers ||
      Layers::captureSide > properties.limits.maxImageDimension2D)
    throw ComputeProgram::Unavailable("Coverage atlas exceeds image limits");
  if (!allocate_ || !allocateImage_) throw std::invalid_argument("Missing coverage allocators");
  if (moments) {
    momentPreparation_=std::make_unique<CoverageMomentPreparation>(physical,device,pipelineCache);
    momentTable_=std::make_unique<CoverageMomentTable>(physical,device,pipelineCache);
  } else {
    requests_=std::make_unique<CoverageViewRequests>(physical,device,pipelineCache);
    layers_=std::make_unique<Layers>(physical,device,pipelineCache,output == Capture::Output::DiffuseSurface);
  }
  for (auto& frame : frames_) frame = std::make_unique<Frame>();
}
CoverageResidency::~CoverageResidency() = default;
void CoverageResidency::ensure(GeometryAllocation& allocation, VkDeviceSize bytes, VkBufferUsageFlags usage) {
  if (allocation.owner && allocation.buffer.range >= bytes) return;
  auto next = allocate_(bytes, usage | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
  if (!next.owner) throw ComputeProgram::Unavailable("Coverage buffer allocation declined");
  if (!next.buffer.buffer || next.buffer.range < bytes)
    throw std::invalid_argument("Invalid coverage allocator result");
  allocation = std::move(next);
}
GeometryImageAllocation CoverageResidency::image(VkFormat format, VkImageUsageFlags usage,
    uint32_t side, uint32_t layers, uint32_t mips, bool mutableFormat) {
  VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  info.flags = mutableFormat ? VK_IMAGE_CREATE_MUTABLE_FORMAT_BIT : 0;
  info.imageType = VK_IMAGE_TYPE_2D; info.format = format; info.extent = {side, side, 1};
  info.mipLevels = mips; info.arrayLayers = std::max(1u, layers); info.samples = VK_SAMPLE_COUNT_1_BIT;
  info.tiling = VK_IMAGE_TILING_OPTIMAL; info.usage = usage;
  auto result = allocateImage_(info);
  if (!result.owner) throw ComputeProgram::Unavailable("Coverage image allocation declined");
  if (!result.image || !result.view || !result.bytes)
    throw std::invalid_argument("Invalid coverage image allocator result");
  return result;
}
std::shared_ptr<CoverageResidency::Atlas> CoverageResidency::makeAtlas(const Source& source) {
  auto next = std::make_shared<Atlas>(); next->generation = generation_;
  ensure(next->entries, limits_.slots * sizeof(Cache::Entry), VK_BUFFER_USAGE_TRANSFER_DST_BIT);
  if (momentTable_) {
    const auto& m=*source.moments;
    ensure(next->moments,VkDeviceSize(m.records)*sizeof(CoverageMomentTable::Record),VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    ensure(next->momentUsage,CoverageMomentTable::usageBytes(m.records,m.ways),VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    next->layout=m.layout;next->momentCount=m.records;next->momentWays=m.ways;
    next->nodeCount=source.prototypeCount;next->directionCount=source.directionCount;
    return next;
  }
  ensure(next->metadata, limits_.slots * sizeof(Layers::Metadata), 0);
  next->image = std::make_unique<ImageViews>(device_,
      image(VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            Layers::side >> limits_.firstMip, limits_.slots, Layers::levels - limits_.firstMip, true),
      VK_FORMAT_R16G16B16A16_UINT, VK_IMAGE_ASPECT_COLOR_BIT, Layers::levels - limits_.firstMip, true);
  if (output_ == Capture::Output::DiffuseSurface) for (auto* target : {&next->albedo, &next->normals})
    *target = std::make_unique<ImageViews>(device_,
        image(VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
              Layers::side >> (limits_.firstMip+limits_.surfaceMipOffset), limits_.slots * 4,
              Layers::levels-limits_.firstMip-limits_.surfaceMipOffset, true),
        VK_FORMAT_R16G16B16A16_UINT, VK_IMAGE_ASPECT_COLOR_BIT,
        Layers::levels-limits_.firstMip-limits_.surfaceMipOffset, true);
  return next;
}
bool CoverageResidency::prepare(unsigned frame, Source source) {
  auto& s = *frames_.at(frame);
  if (recorded_ || s.state == State::Submitted || s.state == State::Recorded)
    throw std::logic_error("Coverage preparation requires a retired slot and no pending submission");
  s.state = State::Retired; s.source = {}; s.atlas.reset();
  if (!source.owner) throw std::invalid_argument("Coverage source snapshot has no owner");
  const bool moments=bool(momentTable_);
  if(moments!=source.moments.has_value())throw std::invalid_argument("Coverage representation/source mismatch");
  if(moments) {
    const auto& m=*source.moments;
    if(!m.layout || !m.records || !source.prototypeCount || !source.directionCount)
      throw std::invalid_argument("Invalid aggregate moment namespace");
    if(VkDeviceSize(m.records)*sizeof(CoverageMomentTable::Record)+CoverageMomentTable::usageBytes(m.records,m.ways)>limits_.momentBytes)return false;
    if(current_ && (!sameOwner(current_->layout,m.layout) || current_->momentCount!=m.records ||
        current_->momentWays!=m.ways || current_->nodeCount!=source.prototypeCount || current_->directionCount!=source.directionCount))reset();
  }
  if (epoch_ == UINT32_MAX) reset();
  const Cache::Limits cl{source.candidateCount, limits_.slots, limits_.buckets, limits_.budget, epoch_++};
  const CoverageViewRequests::Limits rl{source.candidateCount, source.prototypeCount, source.instanceCount,
                                       source.directionCount, limits_.firstMip};
  if(!moments)CoverageViewRequests::bufferBytes(rl);
  const auto cb = Cache::bufferBytes(cl);
  const auto lb = Layers::bufferBytes({limits_.budget, limits_.slots, limits_.firstMip});
  const Capture::Limits captureLimits{limits_.budget, limits_.slots, source.prototypeCount,
      source.directionCount, source.instanceCount, source.indexCount};
  const auto gb = Capture::bufferBytes(captureLimits);
  const auto mb = moments ? CoverageMomentPreparation::bufferBytes({limits_.budget,limits_.slots}) :
      std::array<VkDeviceSize,CoverageMomentPreparation::BindingCount>{};
  const bool surface = output_ == Capture::Output::DiffuseSurface;
  auto& scratch = *scratch_;
  try {
    const auto atlas = current_ ? current_ : makeAtlas(source);
    const VkDeviceSize bytes[]{cb[Cache::Scratch], cb[Cache::Jobs], cb[Cache::Completions],
        moments ? 0 : lb[Layers::Statistics], moments ? 0 : lb[Layers::Counts], gb[Capture::Views], gb[Capture::Status],
        surface && !moments ? Layers::surfaceBytes({limits_.budget, limits_.slots, limits_.firstMip}) : 0,
        mb[CoverageMomentPreparation::Partials],mb[CoverageMomentPreparation::Records]};
    for (unsigned i = 0; i < BufferCount; ++i) if (bytes[i])
      ensure(scratch.buffers[i], bytes[i], i == Work ? VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT :
          i == Jobs || i == Done ? VK_BUFFER_USAGE_TRANSFER_DST_BIT : i == Views ? VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT : 0);
    if(!moments)ensure(s.requests, cb[Cache::Requests], 0);
    ensure(s.results, cb[Cache::Results], 0);
    if (!scratch.depth) scratch.depth = std::make_unique<ImageViews>(device_,
        image(VK_FORMAT_D32_SFLOAT, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
              Layers::captureSide, limits_.budget, 1, false),
        VK_FORMAT_D32_SFLOAT, VK_IMAGE_ASPECT_DEPTH_BIT, std::max(1u, limits_.budget), false);
    std::array<Capture::SurfaceTarget,Cache::maxBudget> surfaces{};
    Layers::Surface payload;
    if (surface) {
      for (auto* target : {&scratch.albedo, &scratch.normals}) if (!*target)
        *target = std::make_unique<ImageViews>(device_,
            image(VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                  Layers::captureSide, limits_.budget, 1, false),
            VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_ASPECT_COLOR_BIT, std::max(1u, limits_.budget), false);
      for (unsigned i = 0; i < limits_.budget; ++i)
        surfaces[i] = {scratch.albedo->views[i],scratch.normals->views[i]};
      if(!moments)payload = {scratch.buffers[SurfaceSums].buffer,
          {scratch.albedo->sampler,scratch.albedo->allocation.view,VK_IMAGE_LAYOUT_GENERAL},
          {scratch.normals->sampler,scratch.normals->allocation.view,VK_IMAGE_LAYOUT_GENERAL},
          atlas->albedo->views,atlas->normals->views,limits_.surfaceMipOffset};
    }
    if(requests_)requests_->prepare(frame, {source.candidates, source.prototypes, source.instances, source.directions,
        s.requests.buffer}, rl);
    cache_.prepare(frame, {moments ? source.moments->requests : s.requests.buffer, atlas->entries.buffer, scratch.buffers[Work].buffer,
        scratch.buffers[Jobs].buffer, scratch.buffers[Done].buffer, s.results.buffer}, cl);
    if(moments) {
      const auto writable=source.moments->requests;
      for(auto read : {source.moments->ranges,source.prototypes,source.directions,source.instances,atlas->moments.buffer,atlas->momentUsage.buffer})
        if(writable.buffer==read.buffer && writable.offset<read.offset+read.range && read.offset<writable.offset+writable.range)
          throw std::invalid_argument("Aggregate requests alias source or resident records");
    }
    capture_.prepare(frame, {source.prototypes, source.directions, scratch.buffers[Jobs].buffer,
        atlas->entries.buffer, scratch.buffers[Views].buffer, scratch.buffers[Status].buffer},
        source.instances, source.materials, source.geometry,
        std::span(scratch.depth->views).first(limits_.budget), captureLimits,
        std::span(surfaces).first(surface ? limits_.budget : 0));
    if(moments) {
      momentPreparation_->prepare(frame,{scratch.buffers[Jobs].buffer,atlas->entries.buffer,
          scratch.buffers[Views].buffer,scratch.buffers[Status].buffer,scratch.buffers[MomentPartials].buffer,
          scratch.buffers[MomentRecords].buffer},scratch.buffers[Work].buffer,
          {{{scratch.depth->sampler,scratch.depth->allocation.view,VK_IMAGE_LAYOUT_GENERAL},
            {scratch.albedo->sampler,scratch.albedo->allocation.view,VK_IMAGE_LAYOUT_GENERAL},
            {scratch.normals->sampler,scratch.normals->allocation.view,VK_IMAGE_LAYOUT_GENERAL}}},
          {limits_.budget,limits_.slots});
      momentTable_->prepare(frame,{source.moments->ranges,scratch.buffers[Jobs].buffer,atlas->entries.buffer,
          scratch.buffers[MomentRecords].buffer,atlas->moments.buffer,scratch.buffers[Done].buffer,atlas->momentUsage.buffer},
          scratch.buffers[Work].buffer,{limits_.budget,limits_.slots,source.prototypeCount,source.moments->records,source.moments->ways,cl.epoch});
    } else layers_->prepare(frame, {scratch.buffers[Statistics].buffer, scratch.buffers[Counts].buffer, scratch.buffers[Jobs].buffer,
        atlas->entries.buffer, scratch.buffers[Done].buffer, atlas->metadata.buffer, scratch.buffers[Status].buffer},
        scratch.buffers[Work].buffer, {scratch.depth->sampler, scratch.depth->allocation.view, VK_IMAGE_LAYOUT_GENERAL},
        atlas->image->views, {limits_.budget, limits_.slots, limits_.firstMip}, surface ? &payload : nullptr);
    s.atlas = atlas; s.source = std::move(source); s.epoch=cl.epoch; s.state = State::Prepared; current_ = atlas;
    return true;
  } catch (const ComputeProgram::Unavailable&) { return false; }
    catch (const std::bad_alloc&) { return false; }
}
void CoverageResidency::record(VkCommandBuffer cmd, unsigned frame, const CoverageViewRequests::Camera& camera,
    VkQueryPool queries,uint32_t queryBase,bool reuseRequests) {
  if(!requests_)throw std::logic_error("Moment residency requires GPU request recording");
  recordTransaction(cmd,frame,[&](auto command,const Output&) {
    if(reuseRequests) {
      VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};b.srcAccessMask=VK_ACCESS_MEMORY_WRITE_BIT;
      b.dstAccessMask=VK_ACCESS_SHADER_READ_BIT;
      vkCmdPipelineBarrier(command,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
        0,1,&b,0,nullptr,0,nullptr);
    } else requests_->record(command,frame,camera);
  },queries,queryBase);
}
void CoverageResidency::recordMoments(VkCommandBuffer cmd,unsigned frame,const RequestRecorder& requests,
                                    VkQueryPool queries,uint32_t queryBase) {
  if(!momentTable_)throw std::logic_error("Layered residency requires camera request recording");
  recordTransaction(cmd,frame,requests,queries,queryBase);
}
void CoverageResidency::recordTransaction(VkCommandBuffer cmd,unsigned frame,const RequestRecorder& requests,
                                        VkQueryPool queries,uint32_t queryBase) {
  auto& s = *frames_.at(frame);
  if (!cmd || !requests || recorded_ || s.state != State::Prepared)
    throw std::logic_error("Invalid coverage residency record order");
  // A partially recorded transaction must be discarded too if a later helper
  // fails. Image initialization is still committed only by submitted().
  s.state = State::Recording; recorded_ = frame;
  if (!s.atlas->initialized) {
    if(s.atlas->image)s.atlas->image->initialize(cmd, VK_IMAGE_ASPECT_COLOR_BIT);
    if (s.atlas->albedo) {
      s.atlas->albedo->initialize(cmd, VK_IMAGE_ASPECT_COLOR_BIT);
      s.atlas->normals->initialize(cmd, VK_IMAGE_ASPECT_COLOR_BIT);
    }
    cache_.recordReset(cmd, frame);
    if(momentTable_)momentTable_->recordReset(cmd,frame);
  }
  if (!scratch_->initialized) {
    scratch_->depth->initialize(cmd, VK_IMAGE_ASPECT_DEPTH_BIT);
    if (scratch_->albedo) {
      scratch_->albedo->initialize(cmd, VK_IMAGE_ASPECT_COLOR_BIT);
      scratch_->normals->initialize(cmd, VK_IMAGE_ASPECT_COLOR_BIT);
    }
  }
  const auto stamp=[&](unsigned offset) {if(queries)vkCmdWriteTimestamp2(cmd,VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,queries,queryBase+offset);};
  stamp(0);
  requests(cmd,*output(frame));
  stamp(1);
  // Sparse selection is authoritative for residency. A transient capture-cache
  // Ready entry may refer to a row since evicted from the retained table.
  if(s.atlas->momentWays)cache_.recordReset(cmd,frame);
  cache_.recordAcquire(cmd, frame);stamp(2);
  capture_.record(cmd, frame);stamp(3);
  if(momentTable_) {
    momentPreparation_->record(cmd,frame);
    momentTable_->record(cmd,frame);
  } else layers_->record(cmd, frame);
  stamp(4);
  cache_.recordResolve(cmd, frame);stamp(5);
  s.state=State::Recorded;
}
void CoverageResidency::submitted(unsigned frame) {
  auto& s = *frames_.at(frame);
  if (recorded_ != frame || s.state != State::Recorded)
    throw std::logic_error("Coverage submission does not match recorded work");
  s.atlas->initialized = scratch_->initialized = true;
  s.state = State::Submitted; recorded_.reset();
}
void CoverageResidency::abort(unsigned frame) {
  auto& s = *frames_.at(frame);
  if (s.state == State::Submitted) throw std::logic_error("Cannot abort submitted coverage work");
  if (recorded_ == frame) { cache_.discard(); recorded_.reset(); }
  s.state = State::Retired; s.source = {}; s.atlas.reset();
}
void CoverageResidency::retire(unsigned frame) {
  auto& s = *frames_.at(frame);
  if (s.state != State::Submitted && s.state != State::Retired)
    throw std::logic_error("Coverage retirement requires submission or abort");
  s.state = State::Retired; s.source = {}; s.atlas.reset();
}
void CoverageResidency::reset() {
  if (recorded_) throw std::logic_error("Discard or submit coverage work before reset");
  if (generation_ == UINT64_MAX) throw std::overflow_error("Coverage generations exhausted");
  current_.reset(); ++generation_; epoch_ = 1;
}
std::optional<CoverageResidency::Output> CoverageResidency::output(unsigned frame) const {
  const auto& s = *frames_.at(frame);
  if (s.state == State::Retired) return {};
  const auto surfaceImage = [](const auto& image) -> VkDescriptorImageInfo {
    return image ? VkDescriptorImageInfo{image->sampler,image->allocation.view,VK_IMAGE_LAYOUT_GENERAL} : VkDescriptorImageInfo{};
  };
  return Output{s.atlas->entries.buffer, s.atlas->metadata.buffer, s.results.buffer,
      s.source.moments ? s.source.moments->requests : s.requests.buffer,
      surfaceImage(s.atlas->image),
      surfaceImage(s.atlas->albedo),surfaceImage(s.atlas->normals),
      s.atlas->generation, s.source.candidateCount, limits_.slots, limits_.firstMip,
      s.source.moments ? s.source.owner : s.requests.owner,
      {scratch_->buffers[Work].buffer.buffer,scratch_->buffers[Work].buffer.offset,4*sizeof(uint32_t)},
      s.atlas->moments.buffer,s.atlas->momentCount,s.atlas->momentWays,s.epoch,s.atlas->momentUsage.buffer};
}
VkDeviceSize CoverageResidency::residentBytes() const {
  VkDeviceSize bytes = 0;
  std::array<const Atlas*, 4> atlases{current_.get(), frames_[0]->atlas.get(), frames_[1]->atlas.get(), frames_[2]->atlas.get()};
  for (unsigned i = 0; i < atlases.size(); ++i) {
    const auto* atlas = atlases[i];
    if (atlas && std::find(atlases.begin(), atlases.begin() + i, atlas) == atlases.begin() + i) {
      bytes += atlas->entries.buffer.range + atlas->metadata.buffer.range + atlas->moments.buffer.range + atlas->momentUsage.buffer.range;
      if(atlas->image)bytes+=atlas->image->allocation.bytes;
      if (atlas->albedo) bytes += atlas->albedo->allocation.bytes + atlas->normals->allocation.bytes;
    }
  }
  for (const auto& frame : frames_) {
    bytes += frame->requests.buffer.range + frame->results.buffer.range;
  }
  for (const auto& b : scratch_->buffers) bytes += b.buffer.range;
  if (scratch_->depth) bytes += scratch_->depth->allocation.bytes;
  if (scratch_->albedo) bytes += scratch_->albedo->allocation.bytes;
  if (scratch_->normals) bytes += scratch_->normals->allocation.bytes;
  return bytes;
}
} // namespace ovr::detail
