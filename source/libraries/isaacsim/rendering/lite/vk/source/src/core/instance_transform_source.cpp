// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/instance_transform_source.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ovr {
namespace {
using Source = InstanceTransformSource;
using Range = Source::Range;
void merge(std::vector<Range>& ranges) {
  std::sort(ranges.begin(),ranges.end(),[](auto a,auto b){return a.first<b.first;});
  size_t count=0;
  for (auto range:ranges) {
    if (count && range.first<=ranges[count-1].first+ranges[count-1].count) {
      auto& previous=ranges[count-1];
      previous.count=std::max(previous.first+previous.count,range.first+range.count)-previous.first;
    } else ranges[count++]=range;
  }
  ranges.resize(count);
}
// Sparse record IDs avoid allocating a separate vector for every possible
// source record, including factors unused by the selected placement mapping.
struct Dependencies {
  std::vector<uint32_t> records;
  std::vector<size_t> offsets;
  std::vector<Range> ranges;
  void build(std::vector<std::pair<uint32_t,uint32_t>> slots) {
    // Collection commonly emits factors in record order. Preserve the generic
    // remapping path without sorting that already ordered population again.
    if (!std::is_sorted(slots.begin(),slots.end()))
      std::sort(slots.begin(),slots.end());
    for (auto [record,slot]:slots) {
      const bool same=!records.empty() && records.back()==record;
      if (!same) {
        records.push_back(record);
        offsets.push_back(ranges.size());
      }
      if (same && ranges.back().first+ranges.back().count==slot)
        ++ranges.back().count;
      else ranges.push_back({slot,1});
    }
    offsets.push_back(ranges.size());
  }
  void append(std::span<const InstanceFactors::Range> changed,
              std::vector<Range>& output) const {
    for (auto range:changed) {
      auto record=std::lower_bound(records.begin(),records.end(),range.first);
      for (;record!=records.end() && *record<range.first+range.count;++record) {
        const auto index=size_t(record-records.begin());
        // Dense local edits commonly map to adjacent GPU slots. Coalesce while
        // traversing dependencies instead of allocating and sorting one range
        // per placement. Nonmonotonic/shared mappings still normalize in merge.
        for (size_t i=offsets[index];i<offsets[index+1];++i) {
          const auto next=ranges[i];
          if (!output.empty() && next.first>=output.back().first &&
              next.first<=output.back().first+output.back().count) {
            auto& previous=output.back();
            previous.count=std::max(previous.first+previous.count,next.first+next.count)-previous.first;
          } else output.push_back(next);
        }
      }
    }
  }
  void appendIndices(std::span<const uint32_t> indices,std::vector<Range>& output) const {
    // Prototype dependencies already contain sorted unique local IDs. Feed
    // contiguous runs into the retained local-to-placement map without an
    // expanded temporary local-edit list or any world reconstruction.
    for(size_t first=0;first<indices.size();) {
      size_t end=first+1;
      while(end<indices.size() && indices[end]==indices[end-1]+1) ++end;
      const InstanceFactors::Range range{indices[first],end-first};
      append(std::span(&range,1),output);first=end;
    }
  }
  bool coveredBy(std::span<const InstanceFactors::Range> changed) const {
    if (records.empty()) return false;
    // Factor history returns sorted, merged ranges. Covering the entire
    // referenced ID interval proves every mapped slot changed, regardless of
    // holes, sharing or placement order, without walking those dependencies.
    auto range=std::upper_bound(changed.begin(),changed.end(),size_t(records.front()),
        [](size_t record,const auto& candidate){return record<candidate.first;});
    if (range==changed.begin()) return false;
    --range;
    return range->count>size_t(records.back())-range->first;
  }
};
struct Mapping {
  std::vector<uint32_t> placements, locals;
  std::vector<Source::ParentRange> parents;
  Dependencies parentSlots,localSlots;
};
Mapping buildMapping(const InstanceFactors& factors,size_t first,
                std::span<const uint32_t> placements) {
  Mapping result;
  result.placements.assign(placements.begin(),placements.end());
  result.locals.reserve(placements.size());
  std::vector<std::pair<uint32_t,uint32_t>> parentSlots,localSlots;
  parentSlots.reserve(placements.size());localSlots.reserve(placements.size());
  const auto parents=factors.parentIndices(),locals=factors.localIndices();
  for (size_t i=0;i<placements.size();++i) {
    const auto placement=placements[i];
    if (placement>=factors.size())
      throw std::out_of_range("Instance factor placement outside source");
    const auto slot=uint32_t(first+i),parent=parents[placement],local=locals[placement];
    result.locals.push_back(local);
    if (!result.parents.empty() && result.parents.back().parent==parent)
      ++result.parents.back().count;
    else result.parents.push_back({slot,1,parent});
    parentSlots.emplace_back(parent,slot);localSlots.emplace_back(local,slot);
  }
  result.parentSlots.build(std::move(parentSlots));
  result.localSlots.build(std::move(localSlots));
  return result;
}
bool sameMapping(const Mapping& a,const Mapping& b) {
  return a.placements==b.placements && a.locals==b.locals && a.parents==b.parents;
}
void checkEpoch(uint64_t epoch) {
  if (epoch==UINT64_MAX) throw std::overflow_error("Instance transform mapping exhausted");
}
} // namespace

struct InstanceTransformSource::Impl {
  Records ordinary;
  std::shared_ptr<InstanceFactors> factors;
  InstanceFactors::Version synchronized{};
  uint64_t epoch{1};
  Mapping mapping;
  std::vector<InstanceTransform> cache;
  std::vector<InstanceFactors::WorldVersion> cacheVersions;
  InstanceFactors::Changes pending;
  size_t resolved{};
  explicit Impl(size_t history):ordinary(history) {}
  bool synchronize() {
    if (!factors || factors->version()==synchronized) return false;
    const auto next=factors->version();
    if (!factors->changesSince(synchronized,pending)) {
      // Replacement and missing history both require a binding check. A late
      // consumer alone must not invent a new mapping or resolve N worlds.
      auto replacement=buildMapping(*factors,ordinary.size(),mapping.placements);
      if (!sameMapping(mapping,replacement)) {
        checkEpoch(epoch);
        mapping=std::move(replacement);
        std::fill(cacheVersions.begin(),cacheVersions.end(),InstanceFactors::WorldVersion{});
        ++epoch;
      }
    }
    synchronized=next;
    return true;
  }
};

InstanceTransformSource::InstanceTransformSource(size_t history)
    :impl_(std::make_unique<Impl>(history)) {}
InstanceTransformSource::~InstanceTransformSource() = default;
void InstanceTransformSource::replace(std::vector<InstanceTransform> records) {
  if (records.size()>=UINT32_MAX)
    throw std::length_error("Instance transform identity space exhausted");
  checkEpoch(impl_->epoch);
  impl_->ordinary.replace(std::move(records));
  impl_->factors.reset();impl_->synchronized={};
  impl_->mapping={};
  std::vector<InstanceTransform>().swap(impl_->cache);
  std::vector<InstanceFactors::WorldVersion>().swap(impl_->cacheVersions);
  ++impl_->epoch;
}
void InstanceTransformSource::bind(std::shared_ptr<InstanceFactors> factors,
                                   size_t first,std::span<const uint32_t> placements) {
  if (!factors || first>size() || placements.size()!=size()-first)
    throw std::invalid_argument("Invalid factored instance suffix");
  checkEpoch(impl_->epoch);
  auto nextMapping=buildMapping(*factors,first,placements);
  std::vector<InstanceTransform> prefix;
  prefix.reserve(first);
  // Existing ordinary records do not depend on the retired factor mapping.
  // Only promotion of an old factored row needs its current resolved world.
  for (size_t i=0;i<first;++i)
    prefix.push_back(i<impl_->ordinary.size()?impl_->ordinary.at(i):at(i));
  std::vector<InstanceTransform> cache(placements.size());
  std::vector<InstanceFactors::WorldVersion> stamps(placements.size());
  // RetainedRecords::replace validates its revision before publishing; all
  // other allocations are complete. The remaining swaps cannot throw.
  impl_->ordinary.replace(std::move(prefix));
  impl_->mapping=std::move(nextMapping);
  impl_->cache=std::move(cache);impl_->cacheVersions=std::move(stamps);
  impl_->synchronized=factors->version();impl_->factors=std::move(factors);
  ++impl_->epoch;
}
bool InstanceTransformSource::synchronize() { return impl_->synchronize(); }
size_t InstanceTransformSource::size() const { return impl_->ordinary.size()+impl_->cache.size(); }
const InstanceTransform& InstanceTransformSource::at(size_t index) const {
  impl_->synchronize();
  if (index<impl_->ordinary.size()) return impl_->ordinary.at(index);
  const auto row=index-impl_->ordinary.size();
  auto& stamp=impl_->cacheVersions.at(row);
  const auto placement=impl_->mapping.placements[row];
  const auto version=impl_->factors->worldVersion(placement);
  if (stamp!=version) {
    const auto world=impl_->factors->world(placement);
    InstanceTransform next;
    for (size_t c=0;c<world.size();++c) {
      if (!std::isfinite(world[c]) || std::abs(world[c])>std::numeric_limits<float>::max())
        throw std::invalid_argument("Instance world exceeds float transform range");
      next.matrix[c]=float(world[c]);
    }
    impl_->cache[row]=next;stamp=version;++impl_->resolved;
  }
  return impl_->cache[row];
}
auto InstanceTransformSource::version() const -> Version {
  impl_->synchronize();
  const auto ordinary=impl_->ordinary.version();
  return {ordinary.owner,impl_->epoch,ordinary,impl_->synchronized};
}
bool InstanceTransformSource::update(size_t index,const InstanceTransform& value) {
  return impl_->ordinary.update(index,value);
}
bool InstanceTransformSource::updateElements(size_t index,size_t first,std::span<const float> values) {
  return impl_->ordinary.updateElements(index,&InstanceTransform::matrix,first,values);
}
auto InstanceTransformSource::ordinary() const -> const Records& { return impl_->ordinary; }
size_t InstanceTransformSource::firstFactoredSlot() const { return impl_->ordinary.size(); }
std::shared_ptr<InstanceFactors> InstanceTransformSource::factors() const { return impl_->factors; }
std::span<const uint32_t> InstanceTransformSource::placementIndices() const {
  impl_->synchronize();return impl_->mapping.placements;
}
std::span<const uint32_t> InstanceTransformSource::localIndices() const {
  impl_->synchronize();return impl_->mapping.locals;
}
auto InstanceTransformSource::parentRanges() const -> std::span<const ParentRange> {
  impl_->synchronize();return impl_->mapping.parents;
}
bool InstanceTransformSource::changesSince(Version from,std::vector<Range>& output,Bytes interest) const {
  return changesSinceAny(from,output,std::span(&interest,1));
}
bool InstanceTransformSource::changesSinceAny(Version from,std::vector<Range>& output,
                                             std::span<const Bytes> interests) const {
  output.clear();
  for (auto bytes:interests)
    if (bytes.offset>sizeof(InstanceTransform) || bytes.size>sizeof(InstanceTransform)-bytes.offset)
      throw std::invalid_argument("Transform interest outside matrix");
  const auto current=version();
  if (from.owner!=current.owner || from.mapping!=current.mapping) return false;
  if (!impl_->ordinary.changesSinceAny(from.ordinary,output,interests)) return false;
  if (impl_->factors) {
    InstanceFactors::Changes changed;
    if (!impl_->factors->changesSince(from.factors,changed)) {
      output.clear();return false;
    }
    if (std::any_of(interests.begin(),interests.end(),[](auto bytes){return bytes.size!=0;})) {
      if (impl_->mapping.localSlots.coveredBy(changed.locals)) {
        output.push_back({impl_->ordinary.size(),impl_->cache.size()});
      } else {
        impl_->mapping.parentSlots.append(changed.parents,output);
        impl_->mapping.localSlots.append(changed.locals,output);
        for(auto range:changed.prototypes)
          for(size_t i=range.first;i<range.first+range.count;++i)
            impl_->mapping.localSlots.appendIndices(impl_->factors->prototypeLocalIndices(uint32_t(i)),output);
      }
    }
  } else if (from.factors!=InstanceFactors::Version{}) {
    output.clear();return false;
  }
  merge(output);
  return true;
}
size_t InstanceTransformSource::resolvedWorlds() const { return impl_->resolved; }
} // namespace ovr
