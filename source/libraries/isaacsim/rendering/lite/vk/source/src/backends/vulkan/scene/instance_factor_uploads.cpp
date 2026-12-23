// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "instance_factor_uploads.h"
#include "instance_pose_transforms.h"
#include "../../../core/wall_profile.h"
#include <algorithm>
#include <bit>
#include <cstring>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>

namespace ovr::detail {
namespace {
using Source = InstanceTransformSource;
using Range = InstanceFactorUploads::Range;
using Allocation = InstanceFactorUploads::Allocation;
template<class T> bool equal(std::span<const T> a, std::span<const T> b) {
  return a.size()==b.size() && std::equal(a.begin(),a.end(),b.begin());
}
void barrier(VkCommandBuffer cmd,VkPipelineStageFlags2 src,VkAccessFlags2 read,
             VkPipelineStageFlags2 dst,VkAccessFlags2 write) {
  VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  b.srcStageMask=src;b.srcAccessMask=read;b.dstStageMask=dst;b.dstAccessMask=write;
  VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  d.memoryBarrierCount=1;d.pMemoryBarriers=&b;vkCmdPipelineBarrier2(cmd,&d);
}
void validate(std::span<const Range> admitted,std::span<const Range> source) {
  size_t cursor=0;
  uint64_t end=0;
  for (auto range:admitted) {
    const uint64_t next=uint64_t(range.first)+range.count;
    if (!range.count || range.first<end || next>UINT32_MAX)
      throw std::invalid_argument("Invalid admitted factor ranges");
    while (cursor<source.size() && uint64_t(source[cursor].first)+source[cursor].count<=range.first)
      ++cursor;
    if (cursor==source.size() || range.first<source[cursor].first ||
        next>uint64_t(source[cursor].first)+source[cursor].count ||
        range.parent!=source[cursor].parent)
      throw std::invalid_argument("Admitted factor range differs from source binding");
    end=next;
  }
}
void intersect(std::span<const uint32_t> used,std::span<const InstanceFactors::Range> changed,
               std::vector<uint32_t>& output) {
  for (auto range:changed) {
    auto first=std::lower_bound(used.begin(),used.end(),range.first);
    const auto last=std::lower_bound(first,used.end(),range.first+range.count);
    output.insert(output.end(),first,last);
  }
}
}
struct InstanceFactorUploads::Impl {
  struct References {
    std::vector<Range> admitted;
    std::vector<uint32_t> parents,locals;
  };
  struct Tables {
    Allocation parents,locals,indices,poses,prototypes;
    std::shared_ptr<InstanceFactors> factors;
    Source::Version source;
    size_t count{},first{};
    std::vector<uint32_t> mapping;
    std::shared_ptr<const References> references,uploadedReferences;
    InstanceFactors::Version uploaded{};
    bool ready{},typed{};
  };
  struct Copy { VkBuffer destination{}; VkBufferCopy region{}; };
  struct Slot {
    Allocation staging,status;
    std::shared_ptr<Tables> tables;
    std::shared_ptr<const References> references;
    std::vector<Copy> copies;
    std::vector<Range> admitted,committedAdmission;
    std::vector<InstanceTransforms::Range> work;
    std::vector<InstancePoseTransforms::Range> poseWork;
    Source::Version version{},committed{};
    VkDescriptorBufferInfo worlds{},committedWorlds{};
    uint64_t generation{},committedGeneration{};
    VkDeviceSize bytes{};
    size_t visits{};
    bool worldReady{},valid{},recorded{},tablePublication{};
  };
  Allocate allocate;
  const FactorArithmetic arithmetic;
  const bool rawInputs;
  std::unique_ptr<InstanceTransforms> matrixPass;
  const VkPhysicalDevice physical;
  const VkDevice device;
  const VkPipelineCache cache;
  std::unique_ptr<InstancePoseTransforms> posePass;
  std::unique_ptr<InstanceTransforms> poseWorldPass;
  VkDeviceSize maxRange{},alignment{};
  std::shared_ptr<Tables> current;
  std::array<Slot,3> slots;
  std::optional<unsigned> pending;
  Impl(VkPhysicalDevice physical,VkDevice device,Allocate allocator,FactorArithmetic mode,VkPipelineCache cache)
      :allocate(std::move(allocator)),arithmetic(mode),
       rawInputs(mode==FactorArithmetic::StrictRte && std::endian::native==std::endian::little),
       physical(physical),device(device),cache(cache) {
    if (!allocate) throw std::invalid_argument("Missing factor allocator");
    if (!InstanceTransforms::supported(physical,mode))
      throw std::invalid_argument("Unsupported GPU factor arithmetic");
    VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);
    maxRange=p.limits.maxStorageBufferRange;alignment=p.limits.minStorageBufferOffsetAlignment;
  }
  Allocation allocation(VkDeviceSize bytes,VkBufferUsageFlags usage,bool mapped) {
    auto result=allocate(bytes,usage,mapped);
    if (!result.owner) throw std::bad_alloc();
    if (!result.buffer.buffer || result.buffer.offset || result.buffer.range<bytes ||
        (mapped && !result.mapped))
      throw std::invalid_argument("Invalid factor allocation");
    // Descriptor ranges describe used bytes, not allocator capacity.
    result.buffer.range=bytes;
    return result;
  }
  void ensure(Allocation& buffer,VkDeviceSize bytes,VkBufferUsageFlags usage,bool mapped) {
    if (!buffer.owner || buffer.buffer.range<bytes) buffer=allocation(bytes,usage,mapped);
  }
  bool matches(const Tables& t,const Source& source,Source::Version v) const {
    const auto factors=source.factors();
    return t.source.owner==v.owner && t.source.mapping==v.mapping &&
        t.source.factors.owner==v.factors.owner && t.count==source.size() &&
        t.first==source.firstFactoredSlot() && factors &&
        t.typed==(factors->localStorage()==InstanceFactors::LocalStorage::Poses) &&
        (!t.typed || t.prototypes.buffer.range==factors->prototypes().size()*128) &&
        t.parents.buffer.range==factors->parentCount()*sizeof(InstanceTransforms::Matrix) &&
        t.locals.buffer.range==factors->localCount()*sizeof(InstanceTransforms::Matrix);
  }
  std::shared_ptr<Tables> tables(const Source& source,Source::Version v,Slot& slot) {
    // This uploader accepts matrices or already-normalized poses. Packed row
    // storage requires its separate decode/normalize/expand pipeline, including
    // when an older matrix table happens to have matching allocation sizes.
    if (source.factors() && (source.factors()->localStorage()==InstanceFactors::LocalStorage::AuthoredRows ||
                            source.factors()->localStorage()==InstanceFactors::LocalStorage::RawAuthoredRows))
      throw std::invalid_argument("Packed authored rows require packed GPU transform preparation");
    if (current && matches(*current,source,v)) return current;
    auto next=std::make_shared<Tables>();
    next->source=v;next->factors=source.factors();next->count=source.size();
    next->first=source.firstFactoredSlot();
    next->typed=next->factors->localStorage()==InstanceFactors::LocalStorage::Poses;
    if (next->typed && (!rawInputs || !InstancePoseTransforms::supported(physical)))
      throw std::invalid_argument("Typed factor uploads require portable strict pose arithmetic");
    const VkDeviceSize pb=next->factors->parentCount()*sizeof(InstanceTransforms::Matrix);
    const VkDeviceSize lb=next->factors->localCount()*sizeof(InstanceTransforms::Matrix);
    const VkDeviceSize ib=next->count*sizeof(uint32_t);
    if (!pb || !lb || pb>maxRange || lb>maxRange || ib>maxRange)
      throw std::length_error("Factor tables exceed storage range");
    constexpr auto usage=VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    next->parents=allocation(pb,usage,false);next->locals=allocation(lb,usage,false);
    next->indices=allocation(ib,usage,false);
    if (next->typed) {
      const VkDeviceSize prototypes=next->factors->prototypes().size()*128;
      const VkDeviceSize poses=next->factors->poses().size()*sizeof(InstancePose);
      if (!prototypes || prototypes>maxRange || !poses || poses>maxRange)
        throw std::length_error("Pose tables exceed storage range");
      next->prototypes=allocation(prototypes,usage,false);
      next->poses=allocation(poses,usage,false);
      if (!posePass) posePass=std::make_unique<InstancePoseTransforms>(physical,device,cache);
      if (!poseWorldPass)
        poseWorldPass=std::make_unique<InstanceTransforms>(physical,device,arithmetic,
                                                        InstanceTransforms::Input::Encoded,cache);
    } else if (!matrixPass)
      matrixPass=std::make_unique<InstanceTransforms>(physical,device,arithmetic,
          rawInputs?InstanceTransforms::Input::Binary64:InstanceTransforms::Input::Encoded,cache);
    next->mapping.assign(next->count,UINT32_MAX);
    const auto indices=source.localIndices();
    std::copy(indices.begin(),indices.end(),next->mapping.begin()+next->first);
    slot.visits+=indices.size();
    current=next;
    return next;
  }
  std::shared_ptr<const References> references(Tables& t,std::span<const Range> admitted,Slot& slot) {
    if (t.references && equal<Range>(t.references->admitted,admitted)) return t.references;
    auto next=std::make_shared<References>();
    next->admitted.assign(admitted.begin(),admitted.end());
    next->parents.reserve(admitted.size());
    size_t count=0;
    for (auto range:admitted) count+=range.count;
    next->locals.reserve(count);
    for (auto range:admitted) {
      next->parents.push_back(range.parent);
      for (size_t i=range.first;i<size_t(range.first)+range.count;++i) {
        next->locals.push_back(t.mapping[i]);++slot.visits;
      }
    }
    for (auto* ids:{&next->parents,&next->locals}) {
      std::sort(ids->begin(),ids->end());ids->erase(std::unique(ids->begin(),ids->end()),ids->end());
    }
    t.references=next;
    return next;
  }
  void prepare(unsigned index,const Source& source,std::span<const Range> admitted,
               VkDescriptorBufferInfo worlds,uint64_t generation) {
    WallProfile profile("factor-upload",source.version().factors.revision);
    if (pending) throw std::logic_error("Factor submission already prepared");
    auto& s=slots.at(index);
    // This slot is retired. Dropping its old table generation is now safe.
    s.tables.reset();s.references.reset();s.copies.clear();s.work.clear();s.poseWork.clear();
    s.admitted.clear();s.bytes=0;s.visits=0;s.valid=s.recorded=s.tablePublication=false;
    pending=index;
    s.version=source.version();s.worlds=worlds;s.generation=generation;
    if (source.size()>UINT32_MAX || !worlds.buffer || !generation ||
        worlds.range<VkDeviceSize(source.size())*64 || worlds.range>maxRange ||
        worlds.offset%alignment || worlds.offset>UINT64_MAX-worlds.range)
      throw std::invalid_argument("Invalid factor world destination");
    validate(admitted,source.parentRanges());
    profile.mark("validation");
    s.admitted.assign(admitted.begin(),admitted.end());
    const bool same=s.worldReady && s.committedGeneration==generation &&
        s.committedWorlds.buffer==worlds.buffer && s.committedWorlds.offset==worlds.offset &&
        s.committedWorlds.range==worlds.range && equal<Range>(s.committedAdmission,admitted);
    std::vector<Source::Range> changed;
    if (!same || !source.changesSince(s.committed,changed)) {
      for (auto r:admitted) s.work.push_back({r.first,r.count,r.parent});
    } else {
      size_t cursor=0;
      for (auto r:admitted) {
        const size_t end=size_t(r.first)+r.count;
        while (cursor<changed.size() && changed[cursor].first+changed[cursor].count<=r.first) ++cursor;
        for (size_t i=cursor;i<changed.size() && changed[i].first<end;++i) {
          const size_t first=std::max<size_t>(r.first,changed[i].first);
          const size_t last=std::min(end,changed[i].first+changed[i].count);
          if (last>first) s.work.push_back({uint32_t(first),uint32_t(last-first),r.parent});
        }
      }
    }
    // Retained worlds need no factor-table access. GPU authority still survives
    // in admitted(), including when other slots used a different admission set.
    if (s.work.empty()) {s.valid=true;return;}
    profile.mark("world-work");
    s.tables=tables(source,s.version,s);
    auto& t=*s.tables;
    s.references=references(t,admitted,s);
    profile.mark("table-references");
    std::vector<uint32_t> changedParents,changedLocals;
    std::span<const uint32_t> parents=s.references->parents,locals=s.references->locals;
    InstanceFactors::Changes edits;
    const bool complete=t.ready && t.uploadedReferences &&
        equal<Range>(t.uploadedReferences->admitted,admitted) &&
        t.factors->changesSince(t.uploaded,edits);
    if (complete) {
      intersect(parents,edits.parents,changedParents);
      intersect(locals,edits.locals,changedLocals);
      parents=changedParents;locals=changedLocals;
    }
    profile.mark("factor-changes");
    std::vector<uint32_t> changedParentLinear,changedLocalLinear;
    std::span<const uint32_t> parentLinear=parents,localLinear=locals;
    if (complete) {
      intersect(parents,edits.nonTranslationParents,changedParentLinear);
      parentLinear=changedParentLinear;
      // Typed locals upload complete pose records and are prepared on the GPU;
      // only matrix locals have a separately uploaded linear stream.
      if (!t.typed) {
        intersect(locals,edits.nonTranslationLocals,changedLocalLinear);
        localLinear=changedLocalLinear;
      }
    }
    std::vector<uint32_t> prototypes,preparePoses;
    if (t.typed) {
      // Prototype records remain shared; changing one expands scheduling only,
      // never CPU matrices or one synthetic LocalEdit per dependent pose.
      if (complete) {
        for (auto range:edits.prototypes)
          for (size_t i=range.first;i<range.first+range.count;++i) prototypes.push_back(uint32_t(i));
      } else {
        prototypes.resize(t.factors->prototypes().size());
        for (size_t i=0;i<prototypes.size();++i) prototypes[i]=uint32_t(i);
      }
      std::span<const uint32_t> prepared=locals;
      if (complete && !prototypes.empty()) {
        preparePoses.assign(locals.begin(),locals.end());
        for (auto prototype:prototypes) {
          const auto dependent=t.factors->prototypeLocalIndices(prototype);
          if (dependent.size()>s.references->locals.size()/16)
            std::set_intersection(dependent.begin(),dependent.end(),s.references->locals.begin(),
                                  s.references->locals.end(),std::back_inserter(preparePoses));
          else for (auto local:dependent)
            if (std::binary_search(s.references->locals.begin(),s.references->locals.end(),local))
              preparePoses.push_back(local);
        }
        std::sort(preparePoses.begin(),preparePoses.end());
        preparePoses.erase(std::unique(preparePoses.begin(),preparePoses.end()),preparePoses.end());
        prepared=preparePoses;
      }
      for (auto local:prepared) {
        if (!s.poseWork.empty() && uint64_t(s.poseWork.back().first)+s.poseWork.back().count==local)
          ++s.poseWork.back().count;
        else s.poseWork.push_back({local,1});
      }
    }
    // Both streams share each device allocation. Only a successfully submitted
    // complete table/history allows its unchanged linear stream to stay resident.
    size_t bytes=0;
    auto append=[&](size_t count,size_t stride) {
      if (count>(std::numeric_limits<size_t>::max()-bytes)/stride)
        throw std::length_error("Factor staging payload exceeds host size");
      const size_t offset=bytes;bytes+=count*stride;return offset;
    };
    const size_t parentLinearOffset=append(parentLinear.size(),96);
    const size_t parentOffset=append(parents.size(),32);
    const size_t localLinearOffset=append(t.typed?0:localLinear.size(),96);
    const size_t localOffset=append(t.typed?0:locals.size(),32);
    const size_t poseOffset=append(t.typed?locals.size():0,sizeof(InstancePose));
    const size_t prototypeOffset=append(prototypes.size(),128);
    const size_t mappingOffset=append(t.ready?0:t.mapping.size(),sizeof(uint32_t));
    auto copies=[&](std::span<const uint32_t> ids,size_t offset,size_t stride,
                    VkDeviceSize base,const Allocation& destination) {
      for (size_t first=0;first<ids.size();) {
        size_t end=first+1;
        while (end<ids.size() && ids[end]==ids[end-1]+1) ++end;
        s.copies.push_back({destination.buffer.buffer,{offset+first*stride,
            destination.buffer.offset+base+VkDeviceSize(ids[first])*stride,(end-first)*stride}});
        first=end;
      }
    };
    copies(parentLinear,parentLinearOffset,96,0,t.parents);
    copies(parents,parentOffset,32,VkDeviceSize(t.factors->parentCount())*96,t.parents);
    const size_t poseCopyBegin=s.copies.size();
    size_t poseCopyEnd=poseCopyBegin;
    if (t.typed) {
      copies(locals,poseOffset,sizeof(InstancePose),0,t.poses);
      poseCopyEnd=s.copies.size();
      copies(prototypes,prototypeOffset,128,0,t.prototypes);
    } else {
      copies(localLinear,localLinearOffset,96,0,t.locals);
      copies(locals,localOffset,32,VkDeviceSize(t.factors->localCount())*96,t.locals);
    }
    if (!t.ready)
      s.copies.push_back({t.indices.buffer.buffer,{mappingOffset,t.indices.buffer.offset,bytes-mappingOffset}});
    s.bytes=bytes;
    profile.mark("copy-plan");
    if (s.bytes) {
      ensure(s.staging,s.bytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,true);
      profile.mark("staging");
      const std::span staging(static_cast<std::byte*>(s.staging.mapped),bytes);
      auto encode=[&](auto values,auto ids,unsigned first,unsigned count,size_t offset,size_t end) {
        if (rawInputs && !t.typed) {
          // Admission already certified the source version. Preserve its bits;
          // the compute pass performs the identical strict high/low encoding.
          const size_t stride=count*4*sizeof(double);
          for (size_t i=0;i<ids.size();++i) {
            if (ids[i]>=values.size()) throw std::invalid_argument("Invalid raw factor source index");
            std::memcpy(staging.data()+offset+i*stride,values[ids[i]].data()+first*4,stride);
          }
        } else if (!ids.empty()) InstanceTransforms::encodeRows(values,ids,first,count,
                                                               staging.subspan(offset,end-offset),arithmetic);
      };
      encode(t.factors->parents(),parentLinear,0,3,parentLinearOffset,parentOffset);
      encode(t.factors->parents(),parents,3,1,parentOffset,localLinearOffset);
      if (t.typed) {
        const auto poses=std::as_bytes(t.factors->poses());
        // The copy plan already coalesced adjacent local IDs. Host and device
        // pose tables share their AoS layout, so its destination offset also
        // locates the source run without another per-record packing walk.
        for (size_t i=poseCopyBegin;i<poseCopyEnd;++i) {
          const auto& region=s.copies[i].region;
          if (region.dstOffset<t.poses.buffer.offset)
            throw std::invalid_argument("Invalid pose copy source offset");
          const auto sourceOffset=region.dstOffset-t.poses.buffer.offset;
          if (sourceOffset>poses.size() || region.size>poses.size()-sourceOffset)
            throw std::invalid_argument("Invalid pose copy source range");
          std::memcpy(staging.data()+region.srcOffset,poses.data()+sourceOffset,region.size);
        }
        const auto values=t.factors->prototypes();
        for (size_t i=0;i<prototypes.size();++i)
          std::memcpy(staging.data()+prototypeOffset+i*128,values[prototypes[i]].data(),128);
      } else {
        encode(t.factors->locals(),localLinear,0,3,localLinearOffset,localOffset);
        encode(t.factors->locals(),locals,3,1,localOffset,poseOffset);
      }
      if (!t.ready) std::memcpy(staging.data()+mappingOffset,t.mapping.data(),bytes-mappingOffset);
      profile.mark("encoding");
    }
    if (!s.status.owner) {
      s.status=allocation(4,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,true);
      std::memset(s.status.mapped,0,4);
    }
    if (t.typed && !s.poseWork.empty())
      posePass->prepare(index,{t.prototypes.buffer,t.poses.buffer,t.locals.buffer,s.status.buffer},
                        uint32_t(t.factors->localCount()),uint32_t(t.factors->prototypes().size()));
    auto& worldPass=t.typed?*poseWorldPass:*matrixPass;
    worldPass.prepare(index,{t.parents.buffer,t.locals.buffer,t.indices.buffer,worlds,s.status.buffer},
                 uint32_t(t.factors->parentCount()),uint32_t(t.factors->localCount()),uint32_t(source.size()));
    profile.mark("descriptors");
    s.tablePublication=true;s.valid=true;
  }
};
InstanceFactorUploads::InstanceFactorUploads(VkPhysicalDevice p,VkDevice d,Allocate a,FactorArithmetic mode,
                                            VkPipelineCache cache)
    :impl_(std::make_unique<Impl>(p,d,std::move(a),mode,cache)) {}
InstanceFactorUploads::~InstanceFactorUploads() = default;
void InstanceFactorUploads::prepare(unsigned slot,const Source& source,std::span<const Range> admitted,
                                    VkDescriptorBufferInfo worlds,uint64_t generation) {
  // A concurrent/out-of-order prepare must not abort somebody else's candidate.
  if (impl_->pending) throw std::logic_error("Factor submission already prepared");
  try {impl_->prepare(slot,source,admitted,worlds,generation);}
  catch (...) {abort(slot);throw;}
}
bool InstanceFactorUploads::record(VkCommandBuffer cmd,unsigned index) {
  auto& s=impl_->slots.at(index);
  if (impl_->pending!=index || !s.valid || s.recorded)
    throw std::logic_error("Unprepared factor submission");
  if (!s.work.empty()) {
    // Tables are shared across slots. Queue order alone does not protect an
    // earlier composition's reads against this submission's factor transfers.
    if (!s.copies.empty()) {
      barrier(cmd,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT,
              VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_WRITE_BIT);
      for (const auto& copy:s.copies)
        vkCmdCopyBuffer(cmd,s.staging.buffer.buffer,copy.destination,1,&copy.region);
    }
    if (s.tables->typed) {
      const bool prepared=!s.poseWork.empty() && impl_->posePass->record(cmd,index,s.poseWork);
      impl_->poseWorldPass->record(cmd,index,s.work,!prepared);
    } else impl_->matrixPass->record(cmd,index,s.work);
    barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            VK_PIPELINE_STAGE_2_HOST_BIT,VK_ACCESS_2_HOST_READ_BIT);
  }
  s.recorded=true;
  return !s.work.empty();
}
void InstanceFactorUploads::submitted(unsigned index) noexcept {
  if (index>=impl_->slots.size() || impl_->pending!=index) return;
  auto& s=impl_->slots[index];
  if (!s.valid || !s.recorded) {abort(index);return;}
  if (s.tablePublication) {
    s.tables->uploaded=s.version.factors;s.tables->uploadedReferences=s.references;s.tables->ready=true;
  }
  s.committed=s.version;s.committedWorlds=s.worlds;s.committedGeneration=s.generation;
  s.committedAdmission.swap(s.admitted);
  // Keep admitted() available until the next prepare, without allocating in
  // successful publication. The two lists were otherwise identical inputs.
  s.admitted.clear();
  s.worldReady=true;s.valid=false;impl_->pending.reset();
}
void InstanceFactorUploads::abort(unsigned index) noexcept {
  if (index>=impl_->slots.size()) return;
  auto& s=impl_->slots[index];
  if (impl_->pending==index) {
    if (s.tables) s.tables->ready=false;
    s.valid=s.recorded=false;s.admitted.clear();s.work.clear();s.poseWork.clear();s.copies.clear();s.bytes=0;
    impl_->pending.reset();
  }
  s.worldReady=false;s.committedAdmission.clear();
}
void InstanceFactorUploads::invalidateWorlds(unsigned slot) noexcept {abort(slot);}
std::span<const Range> InstanceFactorUploads::admitted(unsigned index) const {
  const auto& s=impl_->slots.at(index);
  return s.valid?std::span<const Range>(s.admitted):
      s.worldReady?std::span<const Range>(s.committedAdmission):std::span<const Range>{};
}
std::span<const InstanceTransforms::Range> InstanceFactorUploads::work(unsigned slot) const {return impl_->slots.at(slot).work;}
size_t InstanceFactorUploads::preparedPoses(unsigned slot) const {
  size_t count=0;for (auto range:impl_->slots.at(slot).poseWork) count+=range.count;return count;
}
VkDeviceSize InstanceFactorUploads::uploadedBytes(unsigned slot) const {return impl_->slots.at(slot).bytes;}
size_t InstanceFactorUploads::metadataVisits(unsigned slot) const {return impl_->slots.at(slot).visits;}
uint32_t InstanceFactorUploads::failure(unsigned slot) const {
  const auto& b=impl_->slots.at(slot).status;
  uint32_t value=0;if (b.mapped) std::memcpy(&value,b.mapped,4);return value;
}
} // namespace ovr::detail
