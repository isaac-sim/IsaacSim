// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "packed_instance_uploads.h"
#include "../../../core/wall_profile.h"
#include <ovr/detail/instance_pose_source.h>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
using Source=InstanceTransformSource;
using Factors=InstanceFactors;
using Pass=PackedPoseTransforms;
using Range=PackedInstanceUploads::Range;
using Allocation=PackedInstanceUploads::Allocation;
template<class T> bool equal(std::span<const T> a,std::span<const T> b) {
  return a.size()==b.size() && std::equal(a.begin(),a.end(),b.begin());
}
bool validAdmission(std::span<const Range> admitted,std::span<const Range> source) {
  size_t cursor=0;uint64_t end=0;
  for(auto r:admitted) {
    const uint64_t next=uint64_t(r.first)+r.count;
    if(!r.count || r.first<end || next>UINT32_MAX) return false;
    while(cursor<source.size() && uint64_t(source[cursor].first)+source[cursor].count<=r.first) ++cursor;
    if(cursor==source.size() || r.first<source[cursor].first ||
        next>uint64_t(source[cursor].first)+source[cursor].count || r.parent!=source[cursor].parent) return false;
    end=next;
  }
  return !admitted.empty();
}
void append(std::vector<Pass::Range>& out,uint32_t first,uint32_t count) {
  if(!count) return;
  if(!out.empty() && first>=out.back().first && uint64_t(first)<=uint64_t(out.back().first)+out.back().count) {
    auto& previous=out.back();previous.count=uint32_t(std::max(uint64_t(previous.first)+previous.count,uint64_t(first)+count)-previous.first);
  } else out.push_back({first,count});
}
void merge(std::vector<Pass::Range>& values) {
  std::sort(values.begin(),values.end(),[](auto a,auto b){return a.first<b.first;});
  size_t n=0;
  for(auto r:values) {
    if(n && r.first<=uint64_t(values[n-1].first)+values[n-1].count) {
      auto& p=values[n-1];p.count=uint32_t(std::max(uint64_t(p.first)+p.count,uint64_t(r.first)+r.count)-p.first);
    } else values[n++]=r;
  }
  values.resize(n);
}
void barrier(VkCommandBuffer cmd) {
  VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  b.srcStageMask=VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;b.srcAccessMask=VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT;
  b.dstStageMask=VK_PIPELINE_STAGE_2_TRANSFER_BIT;b.dstAccessMask=VK_ACCESS_2_TRANSFER_WRITE_BIT;
  VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};d.memoryBarrierCount=1;d.pMemoryBarriers=&b;
  vkCmdPipelineBarrier2(cmd,&d);
}
}
struct PackedInstanceUploads::Impl {
  struct Tables {
    Allocation words,sources,rows,placements,matrices;
    std::shared_ptr<Factors> factors;
    Source::Version source{};
    Factors::Version uploaded{};
    std::shared_ptr<const void> layoutIdentity;
    size_t count{},first{};
    Pass::Counts counts{};
    std::vector<Pass::Source> layout;
    std::vector<Pass::Placement> placementData;
    std::vector<std::vector<Pass::SourceRange>> usedRows;
    std::vector<std::vector<Pass::Range>> sourceSlots,prototypeSlots,parentSlots;
    std::vector<Factors::PackedSourceVersion> revisions;
    bool ready{};
  };
  struct Copy {VkBuffer source{},destination{};VkBufferCopy region{};const void* data{};};
  struct Slot {
    Allocation staging,status,classes;
    std::shared_ptr<Tables> tables;
    std::vector<Copy> copies;
    // Source factors may replace their payloads immediately after submit.
    // These exact allocations survive until its submission fence completes;
    // retaining the output or table does not extend their GPU use.
    std::vector<std::shared_ptr<const void>> sourceLeases;
    std::vector<Pass::Matrix> encoded;
    std::vector<Pass::Source> descriptors;
    std::vector<Factors::PackedSourceVersion> revisions;
    std::vector<Pass::Range> work;
    std::vector<Pass::SourceRange> rowWork;
    std::vector<Range> admitted,committedAdmission;
    Source::Version version{},committed{};
    VkDescriptorBufferInfo worlds{},committedWorlds{};
    uint64_t generation{},committedGeneration{};
    VkDeviceSize bytes{},stagedBytes{};
    size_t visits{};
    bool valid{},recorded{},worldReady{},tablePublication{},raw{};
  };
  VkPhysicalDevice physical;
  VkDevice device;
  VkPipelineCache cache;
  Allocate allocate;
  Resolve resolve;
  VkDeviceSize maxRange{},alignment{};
  std::unique_ptr<Pass> pass;
  std::shared_ptr<Tables> current;
  std::array<Slot,3> slots;
  std::optional<unsigned> pending;
  Impl(VkPhysicalDevice p,VkDevice d,Allocate a,VkPipelineCache c,Resolve r)
      :physical(p),device(d),cache(c),allocate(std::move(a)),resolve(std::move(r)) {
    if(!allocate || !PackedInstanceUploads::supported(p)) throw std::invalid_argument("Unsupported packed uploader");
    VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(p,&properties);
    maxRange=properties.limits.maxStorageBufferRange;alignment=properties.limits.minStorageBufferOffsetAlignment;
  }
  bool eligible(const Source& source,std::span<const Range> admitted) const {
    if(!instancePoseSourceSupported() || std::endian::native!=std::endian::little) return false;
    const auto f=source.factors();
    if(!f || (f->localStorage()!=Factors::LocalStorage::AuthoredRows &&
              f->localStorage()!=Factors::LocalStorage::RawAuthoredRows) || !source.size() || source.size()>UINT32_MAX ||
        !validAdmission(admitted,source.parentRanges())) return false;
    const bool raw=f->localStorage()==Factors::LocalStorage::RawAuthoredRows;
    const size_t sourceCount=f->packedSourceCount();const auto facts=f->packedSourceFacts();
    if(!sourceCount || sourceCount>UINT32_MAX || (!raw && facts.size()!=sourceCount) ||
        f->parents().empty() || f->prototypes().empty() || f->prototypes().size()>UINT32_MAX ||
        f->parents().size()>UINT32_MAX-f->prototypes().size()) return false;
    uint64_t rows=0;
    double position=0,scale=0;
    for(size_t i=0;i<sourceCount;++i) {
      const auto src=f->packedSourceBytes(i);
      if(!src.positions || (!raw && !facts[i].gpuOrientation) ||
          (src.orientations && src.orientationStorage==PoseOrientationView::Storage::Double)) return false;
      rows+=src.positions->size()/12;
      if(rows>UINT32_MAX/10) return false; // ten reserved words per row
      if(!raw) {
        position=std::max(position,facts[i].maximumPosition);scale=std::max(scale,facts[i].maximumScale);
      }
    }
    if(!rows || rows*40>maxRange || rows*48>maxRange || source.size()*64>maxRange ||
        sourceCount*32>maxRange || (f->parents().size()+f->prototypes().size())*64>maxRange) return false;
    double parentLinear=0,parentTranslation=0,prototypeLinear=0,prototypeTranslation=0;
    const auto affine=[&](auto values,double& linear,double& translation) {
      for(const auto& m:values) {
        if(m[3]!=0 || m[7]!=0 || m[11]!=0 || m[15]!=1) return false;
        for(unsigned i=0;i<16;++i) {
          if(!std::isfinite(m[i]) || std::abs(m[i])>std::numeric_limits<float>::max()) return false;
          if(i<12) linear=std::max(linear,std::abs(m[i]));
          else if(i<15) translation=std::max(translation,std::abs(m[i]));
        }
      }
      return true;
    };
    if(!affine(f->parents(),parentLinear,parentTranslation) ||
        !affine(f->prototypes(),prototypeLinear,prototypeTranslation)) return false;
    // Raw publication supplies no numerical certificate. GPU preparation owns
    // per-row finiteness and intermediate range checks; invalid rows are masked.
    if(raw) return true;
    // A normalized quaternion has |q_i| <= 1 plus roundoff; the unnormalized
    // below-threshold case is smaller. Sixteen bounds every rotation row sum.
    // This deliberately loose envelope includes all FP32 intermediate sums,
    // prototype offsets and parent translations, with a 64x overflow margin.
    // It is a finite-range gate, not the optional strict geometric error bound.
    const double scaled=std::max(prototypeLinear,prototypeTranslation)*scale;
    const double localLinear=16*prototypeLinear*scale;
    const double localTranslation=16*prototypeTranslation*scale+position;
    const double world=3*parentLinear*std::max(localLinear,localTranslation)+parentTranslation;
    const double limit=double(std::numeric_limits<float>::max())/64;
    return std::isfinite(world) && std::max({scaled,localLinear,localTranslation,world})<limit;
  }
  Allocation allocation(VkDeviceSize size,VkBufferUsageFlags usage,bool mapped) {
    auto a=allocate(size,usage,mapped);
    if(!a.owner) throw std::bad_alloc();
    if(!a.buffer.buffer || a.buffer.offset || a.buffer.range<size || (mapped && !a.mapped))
      throw std::invalid_argument("Invalid packed uploader allocation");
    a.buffer.range=size;return a;
  }
  void ensure(Allocation& a,VkDeviceSize size,VkBufferUsageFlags usage,bool mapped) {
    if(!a.owner || a.buffer.range<size) a=allocation(size,usage,mapped);
  }
  bool matches(const Tables& t,const Source& source,Source::Version v) const {
    const auto f=source.factors();
    return t.source.owner==v.owner && t.source.mapping==v.mapping && t.source.factors.owner==v.factors.owner &&
        t.count==source.size() && t.first==source.firstFactoredSlot() && t.factors==f &&
        t.layoutIdentity==f->packedLayoutIdentity();
  }
  std::shared_ptr<Tables> tables(const Source& source,Source::Version v,Slot& slot) {
    if(current && matches(*current,source,v)) return current;
    auto t=std::make_shared<Tables>();t->factors=source.factors();t->source=v;
    t->count=source.size();t->first=source.firstFactoredSlot();
    const size_t sourceCount=t->factors->packedSourceCount();const auto bindings=t->factors->packedLocalBindings();
    t->layoutIdentity=t->factors->packedLayoutIdentity();
    t->counts.sources=uint32_t(sourceCount);t->counts.placements=uint32_t(source.size());
    t->counts.parents=uint32_t(t->factors->parents().size());t->counts.prototypes=uint32_t(t->factors->prototypes().size());
    t->layout.reserve(sourceCount);t->usedRows.resize(sourceCount);t->sourceSlots.resize(sourceCount);
    t->prototypeSlots.resize(t->counts.prototypes);t->parentSlots.resize(t->counts.parents);
    for(size_t i=0;i<sourceCount;++i) {
      const auto src=t->factors->packedSourceBytes(i);
      const auto n=uint32_t(src.positions->size()/12),word=t->counts.words;
      t->layout.push_back({word,word+n*3,word+n*6,Pass::None,t->counts.rows,n,0,0});
      t->counts.words+=n*10;t->counts.rows+=n;
    }
    t->revisions.resize(sourceCount);
    t->placementData.resize(source.size());
    std::vector<std::vector<uint32_t>> used(sourceCount);
    const auto mapped=source.placementIndices(),locals=source.localIndices(),parents=t->factors->parentIndices();
    for(size_t i=0;i<locals.size();++i) {
      const auto b=bindings[locals[i]];const uint32_t global=uint32_t(t->first+i),parent=parents[mapped[i]];
      t->placementData[global]={t->layout[b.source].firstRow+b.row,b.prototype,parent,0};
      used[b.source].push_back(b.row);
      append(t->sourceSlots[b.source],global,1);append(t->prototypeSlots[b.prototype],global,1);
      append(t->parentSlots[parent],global,1);++slot.visits;
    }
    // Only actual referenced rows are normalized. Unused quaternion rows may
    // legally contain NaNs and must not poison a shared source's valid users.
    for(uint32_t i=0;i<used.size();++i) {
      auto& ids=used[i];std::sort(ids.begin(),ids.end());ids.erase(std::unique(ids.begin(),ids.end()),ids.end());
      for(size_t j=0;j<ids.size();) {
        size_t end=j+1;while(end<ids.size() && ids[end]==ids[end-1]+1) ++end;
        t->usedRows[i].push_back({t->layout[i].firstRow+ids[j],uint32_t(end-j),i});j=end;
      }
    }
    constexpr auto usage=VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    t->words=allocation(VkDeviceSize(t->counts.words)*4,usage,false);
    t->sources=allocation(VkDeviceSize(t->counts.sources)*32,usage,false);
    t->rows=allocation(VkDeviceSize(t->counts.rows)*48,usage,false);
    t->placements=allocation(VkDeviceSize(t->counts.placements)*16,usage,false);
    t->matrices=allocation((VkDeviceSize(t->counts.parents)+t->counts.prototypes)*64,usage,false);
    if(!pass) pass=std::make_unique<Pass>(physical,device,cache);
    current=t;return t;
  }
  void worldWork(Slot& s,const Tables& t) {
    const bool same=s.worldReady && s.tables==current && s.committedGeneration==s.generation &&
        s.committedWorlds.buffer==s.worlds.buffer && s.committedWorlds.offset==s.worlds.offset &&
        s.committedWorlds.range==s.worlds.range && equal<Range>(s.admitted,s.committedAdmission) &&
        s.committed.owner==s.version.owner && s.committed.mapping==s.version.mapping;
    Factors::Changes changes;
    if(!same || !t.factors->changesSince(s.committed.factors,changes)) {
      for(auto r:s.admitted) append(s.work,r.first,r.count);return;
    }
    if(changes.sources.size()==t.sourceSlots.size()) {
      for(auto r:s.admitted) append(s.work,r.first,r.count);return;
    }
    std::vector<Pass::Range> changed;
    for(auto c:changes.sources) changed.insert(changed.end(),t.sourceSlots[c.source].begin(),t.sourceSlots[c.source].end());
    const auto add=[&](auto ranges,const auto& dependencies) {
      for(auto r:ranges) for(size_t i=r.first;i<r.first+r.count;++i)
        changed.insert(changed.end(),dependencies[i].begin(),dependencies[i].end());
    };
    add(changes.parents,t.parentSlots);add(changes.prototypes,t.prototypeSlots);merge(changed);
    size_t cursor=0;
    for(auto r:s.admitted) {
      const uint32_t end=r.first+r.count;
      while(cursor<changed.size() && uint64_t(changed[cursor].first)+changed[cursor].count<=r.first) ++cursor;
      for(size_t i=cursor;i<changed.size() && changed[i].first<end;++i) {
        const auto begin=std::max(r.first,changed[i].first);
        const auto last=std::min(end,changed[i].first+changed[i].count);
        if(last>begin) append(s.work,begin,last-begin);
      }
    }
  }
  void prepare(unsigned index,const Source& source,std::span<const Range> admitted,VkDescriptorBufferInfo worlds,uint64_t generation) {
    auto& s=slots.at(index);pending=index;
    s.valid=s.recorded=s.tablePublication=false;s.copies.clear();s.work.clear();s.rowWork.clear();s.encoded.clear();s.descriptors.clear();
    s.sourceLeases.clear(); // prepare() requires the previous slot fence retired.
    s.bytes=s.stagedBytes=0;s.visits=0;s.admitted.assign(admitted.begin(),admitted.end());
    if(!eligible(source,admitted)) throw std::invalid_argument("Ineligible packed instance transforms");
    s.raw=source.factors()->localStorage()==Factors::LocalStorage::RawAuthoredRows;
    WallProfile profile("packed-upload",source.factors()->version().revision);
    const VkDeviceSize worldBytes=VkDeviceSize(source.size())*64;
    if(!worlds.buffer || !generation || worlds.range<worldBytes || worlds.offset%alignment || worlds.offset>UINT64_MAX-worldBytes)
      throw std::invalid_argument("Invalid packed world destination");
    worlds.range=worldBytes;s.version=source.version();s.worlds=worlds;s.generation=generation;
    auto previous=s.tables;s.tables=tables(source,s.version,s);
    if(previous!=s.tables) s.worldReady=false;
    auto& t=*s.tables;worldWork(s,t);profile.mark("world-work");
    ensure(s.classes,source.size()*4,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,false);
    if(s.work.empty()) {s.valid=true;return;}
    Factors::Changes edits;const bool complete=t.ready && t.factors->changesSince(t.uploaded,edits);
    s.revisions.assign(t.factors->packedSourceVersions().begin(),t.factors->packedSourceVersions().end());
    s.descriptors.reserve(t.counts.sources);s.encoded.reserve(size_t(t.counts.prototypes)+t.counts.parents);
    const auto copy=[&](const Allocation& destination,VkDeviceSize offset,const void* data,VkDeviceSize bytes) {
      if(!bytes) return;
      if(offset>destination.buffer.range || bytes>destination.buffer.range-offset || s.bytes>UINT64_MAX-bytes)
        throw std::length_error("Packed copy outside table");
      s.copies.push_back({{},destination.buffer.buffer,{s.stagedBytes,destination.buffer.offset+offset,bytes},data});
      s.bytes+=bytes;s.stagedBytes+=bytes;
    };
    const auto copyProperty=[&](VkDeviceSize offset,const ImmutableBytes& bytes) {
      if(bytes.empty()) return;
      const auto direct=resolve?resolve(bytes):std::optional<TransferSource>{};
      if(!direct) {copy(t.words,offset,bytes.data(),bytes.size());return;}
      // Packed property lengths and table offsets are whole words. Keep the
      // direct-source allocator contract equally aligned; vector fallback can
      // still read arbitrary host addresses. Storage-descriptor alignment is
      // unrelated because this resource is only a transfer source.
      if(!direct->lease || !direct->buffer || direct->size!=bytes.size() ||
          direct->offset>UINT64_MAX-direct->size ||
          offset>t.words.buffer.range || direct->size>t.words.buffer.range-offset ||
          s.bytes>UINT64_MAX-direct->size)
        throw std::invalid_argument("Invalid immutable packed transfer source");
      if(direct->offset%4 || direct->size%4) {
        copy(t.words,offset,bytes.data(),bytes.size());return;
      }
      for(const auto buffer:{t.words.buffer.buffer,t.sources.buffer.buffer,t.rows.buffer.buffer,
          t.placements.buffer.buffer,t.matrices.buffer.buffer,s.classes.buffer.buffer,
          s.status.buffer.buffer,s.staging.buffer.buffer,worlds.buffer})
        if(direct->buffer==buffer) throw std::invalid_argument("Aliased immutable packed transfer source");
      s.sourceLeases.push_back(direct->lease);
      s.copies.push_back({direct->buffer,t.words.buffer.buffer,
          {direct->offset,t.words.buffer.offset+offset,direct->size},nullptr});
      s.bytes+=direct->size;
    };
    for(uint32_t i=0;i<t.counts.sources;++i) {
      const auto src=t.factors->packedSourceBytes(i);const auto& revision=s.revisions[i];const auto& old=t.revisions[i];
      const bool p=!complete || revision.positions!=old.positions;
      const bool scale=!complete || revision.scales!=old.scales;
      const bool q=!complete || revision.orientations!=old.orientations;
      if(!p && !scale && !q) continue;
      const auto layout=t.layout[i];
      if(p) copyProperty(VkDeviceSize(layout.positionWord)*4,src.positions);
      if(scale && src.scales) copyProperty(VkDeviceSize(layout.scaleWord)*4,src.scales);
      if(q && src.orientations) copyProperty(VkDeviceSize(layout.orientationWord)*4,src.orientations);
      auto descriptor=layout;
      if(!src.scales) descriptor.scaleWord=Pass::absent;
      if(!src.orientations) descriptor.orientationWord=Pass::absent;
      else descriptor.orientation=src.orientationStorage==PoseOrientationView::Storage::Half?Pass::Half:Pass::Float;
      s.descriptors.push_back(descriptor);
      copy(t.sources,VkDeviceSize(i)*32,&s.descriptors.back(),32);
      s.rowWork.insert(s.rowWork.end(),t.usedRows[i].begin(),t.usedRows[i].end());
    }
    const auto encode=[&](auto matrices,auto ranges,uint32_t base) {
      for(auto r:ranges) for(size_t i=r.first;i<r.first+r.count;++i) {
        Pass::Matrix m;for(unsigned j=0;j<16;++j) m[j]=float(matrices[i][j]);
        s.encoded.push_back(m);copy(t.matrices,VkDeviceSize(base+i)*64,&s.encoded.back(),64);
      }
    };
    const Factors::Range allParents{0,t.counts.parents},allPrototypes{0,t.counts.prototypes};
    encode(t.factors->prototypes(),complete?std::span<const Factors::Range>(edits.prototypes):std::span(&allPrototypes,1),0);
    encode(t.factors->parents(),complete?std::span<const Factors::Range>(edits.parents):std::span(&allParents,1),t.counts.prototypes);
    if(!t.ready) copy(t.placements,0,t.placementData.data(),t.placements.buffer.range);
    profile.mark("copy-plan");
    if(s.stagedBytes) {
      ensure(s.staging,s.stagedBytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,true);
      for(auto& c:s.copies) if(c.data) {
        std::memcpy(static_cast<std::byte*>(s.staging.mapped)+c.region.srcOffset,c.data,c.region.size);
        c.source=s.staging.buffer.buffer;
      }
    }
    profile.mark("staging");
    // A retained output can outlive ring-slot retirement. Never overwrite its
    // completion receipt; ordinary unretained submissions reuse this allocation.
    if(!s.status.owner || s.status.owner.use_count() != 1) {
      s.status=allocation(sizeof(Pass::Diagnostics),VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,true);
      std::memset(s.status.mapped,0,sizeof(Pass::Diagnostics));
    }
    auto classes=s.classes.buffer;classes.range=source.size()*4;
    pass->prepare(index,{t.words.buffer,t.sources.buffer,t.rows.buffer,t.placements.buffer,t.matrices.buffer,worlds,classes,s.status.buffer},t.counts);
    s.tablePublication=true;s.valid=true;profile.mark("descriptors");
  }
};
bool PackedInstanceUploads::supported(VkPhysicalDevice p) {return std::endian::native==std::endian::little && Pass::supported(p);}
PackedInstanceUploads::PackedInstanceUploads(VkPhysicalDevice p,VkDevice d,Allocate a,VkPipelineCache c,Resolve r)
    :impl_(std::make_unique<Impl>(p,d,std::move(a),c,std::move(r))) {}
PackedInstanceUploads::~PackedInstanceUploads()=default;
bool PackedInstanceUploads::canPrepare(const Source& source,std::span<const Range> ranges) const noexcept {
  try {return impl_->eligible(source,ranges);} catch(...) {return false;}
}
void PackedInstanceUploads::prepare(unsigned slot,const Source& source,std::span<const Range> ranges,VkDescriptorBufferInfo worlds,uint64_t generation) {
  if(impl_->pending) throw std::logic_error("Packed submission already prepared");
  try {impl_->prepare(slot,source,ranges,worlds,generation);} catch(...) {abort(slot);throw;}
}
bool PackedInstanceUploads::record(VkCommandBuffer cmd,unsigned index) {
  auto& s=impl_->slots.at(index);
  if(impl_->pending!=index || !s.valid || s.recorded) throw std::logic_error("Unprepared packed submission");
  if(!s.work.empty()) {
    if(!s.copies.empty()) {
      barrier(cmd);
      for(const auto& c:s.copies) vkCmdCopyBuffer(cmd,c.source,c.destination,1,&c.region);
    }
    impl_->pass->record(cmd,index,s.rowWork,s.work);
  }
  s.recorded=true;return !s.work.empty();
}
void PackedInstanceUploads::submitted(unsigned index) noexcept {
  if(index>=impl_->slots.size() || impl_->pending!=index) return;
  auto& s=impl_->slots[index];
  if(!s.valid || !s.recorded) {abort(index);return;}
  if(s.tablePublication) {
    s.tables->uploaded=s.version.factors;s.tables->revisions.swap(s.revisions);s.tables->ready=true;
  }
  s.committed=s.version;s.committedWorlds=s.worlds;s.committedGeneration=s.generation;
  s.committedAdmission.swap(s.admitted);s.admitted.clear();s.worldReady=true;s.valid=false;impl_->pending.reset();
}
void PackedInstanceUploads::retireUploadSources(unsigned index) {
  auto& s=impl_->slots.at(index);
  if(impl_->pending==index || s.valid)
    throw std::logic_error("Cannot retire unsubmitted packed upload sources");
  s.sourceLeases.clear();
}
void PackedInstanceUploads::abort(unsigned index) noexcept {
  if(index>=impl_->slots.size()) return;
  auto& s=impl_->slots[index];
  if(impl_->pending==index) {
    if(s.tables) s.tables->ready=false;
    s.valid=s.recorded=false;s.admitted.clear();s.work.clear();s.rowWork.clear();s.copies.clear();s.sourceLeases.clear();
    s.bytes=s.stagedBytes=0;impl_->pending.reset();
  }
  s.worldReady=false;s.committedAdmission.clear();
}
void PackedInstanceUploads::invalidateWorlds(unsigned index) noexcept {abort(index);}
VkDescriptorBufferInfo PackedInstanceUploads::flags(unsigned index) const {
  const auto& s=impl_->slots.at(index);auto result=s.classes.buffer;
  if(s.tables) result.range=s.tables->count*4;return result;
}
std::span<const Range> PackedInstanceUploads::admitted(unsigned index) const {
  const auto& s=impl_->slots.at(index);
  return s.valid?std::span<const Range>(s.admitted):s.worldReady?std::span<const Range>(s.committedAdmission):std::span<const Range>{};
}
std::span<const Pass::Range> PackedInstanceUploads::work(unsigned index) const {return impl_->slots.at(index).work;}
size_t PackedInstanceUploads::preparedRows(unsigned index) const {
  size_t n=0;for(auto r:impl_->slots.at(index).rowWork) n+=r.count;return n;
}
VkDeviceSize PackedInstanceUploads::uploadedBytes(unsigned index) const {return impl_->slots.at(index).bytes;}
VkDeviceSize PackedInstanceUploads::stagedBytes(unsigned index) const {return impl_->slots.at(index).stagedBytes;}
size_t PackedInstanceUploads::metadataVisits(unsigned index) const {return impl_->slots.at(index).visits;}
uint32_t PackedInstanceUploads::failure(unsigned index) const {
  uint32_t value=0;if(auto ptr=impl_->slots.at(index).status.mapped) std::memcpy(&value,ptr,4);return value;
}
auto PackedInstanceUploads::Completion::diagnostics() const noexcept -> Diagnostics {
  Diagnostics value{};if(owner_) std::memcpy(&value,mapped_,sizeof(value));return value;
}
void PackedInstanceUploads::Completion::validate(uint64_t serial) const {
  const auto value=diagnostics();
  const uint32_t tolerated=raw_ ? Pass::InvalidPayload|Pass::ArithmeticOverflow : 0;
  if(value.reasonFlags&~tolerated)
    throw std::runtime_error("Packed GPU instance preparation failed for frame "+
        std::to_string(serial)+" (flags="+std::to_string(value.reasonFlags)+")");
}
auto PackedInstanceUploads::completion(unsigned index) const -> Completion {
  const auto& s=impl_->slots.at(index);Completion result;
  if(s.recorded && !s.work.empty()) {
    result.owner_=s.status.owner;result.mapped_=s.status.mapped;result.raw_=s.raw;
  }
  return result;
}
} // namespace ovr::detail
