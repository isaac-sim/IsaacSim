// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/instance_factors.h>
#include <ovr/detail/instance_pose_source.h>
#include "instance_packed_source.h"
#include "wall_profile.h"
#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>
#include <variant>

namespace ovr {
namespace {
using State = InstanceFactors;
uint64_t newOwner() {
  static std::atomic<uint64_t> next{1};
  auto value = next.load(std::memory_order_relaxed);
  do {
    if (value == UINT64_MAX) throw std::overflow_error("Point factor owner exhausted");
  } while (!next.compare_exchange_weak(value,value+1,std::memory_order_relaxed));
  return value;
}
void validate(const State::Transform& matrix) {
  if (!std::all_of(matrix.begin(),matrix.end(),[](double v){return std::isfinite(v);}))
    throw std::invalid_argument("Non-finite point-instance factor");
}
bool sameNonTranslation(const State::Transform& a, const State::Transform& b) {
  return std::memcmp(a.data(),b.data(),12*sizeof(double)) == 0 &&
         std::memcmp(a.data()+15,b.data()+15,sizeof(double)) == 0;
}
bool sameTranslation(const State::Transform& a, const State::Transform& b) {
  return std::memcmp(a.data()+12,b.data()+12,3*sizeof(double)) == 0;
}
bool projectiveRows(const State::Transform& matrix) {
  for(unsigned i:{3u,7u,11u})
    if(std::bit_cast<uint64_t>(matrix[i])&UINT64_C(0x7fffffffffffffff)) return true;
  return false;
}
bool validate(const State::Pose& pose,size_t prototypes) {
  if(pose.prototype>=prototypes || (pose.flags&~State::Pose::HasOrientation))
    throw std::invalid_argument("Invalid point-instance pose binding/flags");
  for(unsigned i=0;i<3;++i)
    if((std::bit_cast<uint32_t>(pose.scale[i])&0x7fffffffu)>=0x7f800000u ||
       (std::bit_cast<uint32_t>(pose.position[i])&0x7fffffffu)>=0x7f800000u)
      throw std::invalid_argument("Non-finite point-instance pose");
  uint64_t quaternionMagnitude=0;
  if(pose.flags&State::Pose::HasOrientation)
    for(double value:pose.normalizedQuaternion) {
      const auto magnitude=std::bit_cast<uint64_t>(value)&UINT64_C(0x7fffffffffffffff);
      if(magnitude>=UINT64_C(0x7ff0000000000000))
        throw std::invalid_argument("Non-finite point-instance orientation");
      quaternionMagnitude=std::max(quaternionMagnitude,magnitude);
    }
  return quaternionMagnitude<=UINT64_C(0x4000000000000000); // abs(q) <= 2
}
using PrototypeProperties=detail::PackedPrototypeProperties;
using PackedPoseLocals=detail::PackedPoseLocals;
PrototypeProperties prototypeProperties(const State::Transform& prototype) {
  PrototypeProperties properties;
  properties.exponent=detail::instancePosePrototypeExponent(prototype);
  detail::instancePoseFloatEnvelopeExponent(properties.exponent,properties.floatEnvelope);
  properties.projective=projectiveRows(prototype);
  return properties;
}
bool boundedQuaternion(const State::Pose& pose) {
  if(!(pose.flags&State::Pose::HasOrientation)) return true;
  for(double value:pose.normalizedQuaternion)
    if((std::bit_cast<uint64_t>(value)&UINT64_C(0x7fffffffffffffff))>
        UINT64_C(0x4000000000000000)) return false;
  return true;
}
void validateLocal(const State::Transform& prototype,const PrototypeProperties& properties,
                   const State::Pose& pose,bool quaternionBounded) {
  // Fields have already been validated. This cached sufficient bound covers
  // every finite float position/scale without reading those fields again.
  if(quaternionBounded && properties.floatEnvelope<2047) return;
  unsigned localExponent;
  if(detail::instancePoseLocalExponent(properties.exponent,pose,localExponent)) return;
  State::Transform discarded;
  if(!detail::composeSealedInstancePose(prototype,pose,discarded))
    throw std::invalid_argument("Non-finite point-instance local transform");
}
void append(std::vector<State::Range>& ranges, size_t index) {
  if (!ranges.empty() && ranges.back().first+ranges.back().count == index)
    ++ranges.back().count;
  else ranges.push_back({index,1});
}
void merge(std::vector<State::Range>& ranges) {
  std::sort(ranges.begin(),ranges.end(),[](auto a,auto b){return a.first<b.first;});
  size_t count = 0;
  for (auto range : ranges)
    if (count && range.first <= ranges[count-1].first+ranges[count-1].count) {
      auto& previous=ranges[count-1];
      previous.count=std::max(previous.first+previous.count,range.first+range.count)-previous.first;
    } else ranges[count++]=range;
  ranges.resize(count);
}
using MatrixLocals=std::vector<State::Transform>;
struct PoseLocals {
  std::vector<State::Transform> prototypes;
  std::vector<State::Pose> values;
  std::vector<uint64_t> revisions;
  std::vector<PrototypeProperties> properties;
  std::vector<std::vector<uint32_t>> indices;
};
struct Records {
  std::vector<State::Transform> parents;
  std::variant<MatrixLocals,PoseLocals,PackedPoseLocals> locals;
  std::vector<uint32_t> bindings, localBindings;
  std::vector<uint64_t> parentRevisions, localRevisions;
};
template<class Edits> void order(Edits& edits) {
  const auto byIndex=[](const auto& a,const auto& b){return a.index<b.index;};
  if(!std::is_sorted(edits.begin(),edits.end(),byIndex)) std::sort(edits.begin(),edits.end(),byIndex);
}
template<class Edits> void prepareMatrices(Edits& edits,const MatrixLocals& records,
    std::vector<State::Range>& changed,std::vector<State::Range>& nonTranslation) {
  size_t used=0;uint32_t previous=0;
  for(size_t i=0;i<edits.size();++i) {
    const auto& edit=edits[i];
    if(edit.index>=records.size() || (i && previous==edit.index))
      throw std::invalid_argument("Invalid or duplicate point factor edit");
    previous=edit.index;validate(edit.value);
    const auto& old=records[edit.index];const bool linear=!sameNonTranslation(edit.value,old);
    if(!linear && sameTranslation(edit.value,old)) continue;
    if(linear) append(nonTranslation,edit.index);
    append(changed,edit.index);if(used!=i) edits[used]=edit;++used;
  }
  edits.resize(used);
}
struct History {
  uint64_t revision{};
  State::Changes changes;
};
} // namespace

struct InstanceFactors::Impl {
  Version version{newOwner(),1};
  uint64_t floor{1};
  Records records;
  std::vector<History> history;
  size_t oldest{}, count{};
  explicit Impl(size_t limit) : history(limit) {}
};
struct InstanceFactors::Transaction::Data {
  Version from;
  std::unique_ptr<Records> replacement;
  std::vector<ParentEdit> parents;
  std::vector<LocalEdit> locals;
  std::vector<PrototypeEdit> prototypes;
  // One changed value per local ID, packed in history.changes.locals range
  // order. The journal already owns the index map; do not duplicate it here.
  std::vector<Pose> poses;
  std::vector<PackedSourceEdit> sources;
  std::vector<detail::PackedSourceInfo> sourceInfo;
  std::vector<PackedSourceFacts> sourceFacts;
  std::vector<PrototypeProperties> prototypeProperties;
  struct Dependencies {uint32_t prototype{};std::vector<uint32_t> locals;};
  std::vector<Dependencies> dependencies;
  History history;
  bool changed{};
};
InstanceFactors::Transaction::Transaction() = default;
InstanceFactors::Transaction::~Transaction() = default;
InstanceFactors::Transaction::Transaction(Transaction&&) noexcept = default;
auto InstanceFactors::Transaction::operator=(Transaction&&) noexcept -> Transaction& = default;
bool InstanceFactors::Transaction::changed() const { return data_ && data_->changed; }

InstanceFactors::InstanceFactors(size_t limit) {
  if (!limit) throw std::invalid_argument("Empty point factor history");
  impl_=std::make_unique<Impl>(limit);
}
InstanceFactors::~InstanceFactors() = default;

auto InstanceFactors::prepareSeed(std::span<const Transform> parents,
                                         std::span<const Transform> locals,
                                         std::span<const Binding> placements) const -> Transaction {
  if (parents.size() >= UINT32_MAX || locals.size() >= UINT32_MAX || placements.size() >= UINT32_MAX)
    throw std::length_error("Point factor identity space exhausted");
  if (impl_->version.revision == UINT64_MAX)
    throw std::overflow_error("Point factor revision exhausted");
  for (const auto& parent : parents) validate(parent);
  for (const auto& local : locals) validate(local);
  for (const auto& placement : placements) {
    if (placement.parent >= parents.size())
      throw std::invalid_argument("Point factor parent outside membership");
    if (placement.local >= locals.size())
      throw std::invalid_argument("Point factor local outside membership");
  }
  Transaction result;
  result.data_=std::make_unique<Transaction::Data>();
  auto& data=*result.data_;
  data.from=version();
  data.changed=true; // Replacement invalidates prior provenance even if equal.
  data.replacement=std::make_unique<Records>();
  auto& next=*data.replacement;
  next.parents.assign(parents.begin(),parents.end());
  next.locals=MatrixLocals(locals.begin(),locals.end());
  next.bindings.reserve(placements.size());
  next.localBindings.reserve(placements.size());
  for (const auto& placement : placements) {
    next.bindings.push_back(placement.parent);
    next.localBindings.push_back(placement.local);
  }
  next.parentRevisions.assign(parents.size(),data.from.revision+1);
  next.localRevisions.assign(locals.size(),data.from.revision+1);
  return result;
}

auto InstanceFactors::preparePoseSeed(std::span<const Transform> parents,
    std::span<const Transform> prototypes,std::span<const Pose> poses,
    std::span<const Binding> placements) const -> Transaction {
  if(!detail::instancePoseSourceSupported())
    throw std::invalid_argument("Typed point poses require RTE/gradual source arithmetic");
  if(prototypes.size()>=UINT32_MAX || poses.size()>=UINT32_MAX || placements.size()>=UINT32_MAX)
    throw std::length_error("Point factor identity space exhausted");
  auto result=prepareSeed(parents,{},{});
  auto& next=*result.data_->replacement;
  PoseLocals typed;
  typed.prototypes.assign(prototypes.begin(),prototypes.end());
  typed.values.assign(poses.begin(),poses.end());
  typed.properties.reserve(prototypes.size());
  for(const auto& prototype:prototypes) {
    validate(prototype);typed.properties.push_back(prototypeProperties(prototype));
  }
  std::vector<size_t> counts(prototypes.size());
  for(const auto& pose:poses) {
    const bool quaternionBounded=validate(pose,prototypes.size());
    validateLocal(prototypes[pose.prototype],typed.properties[pose.prototype],pose,quaternionBounded);
    ++counts[pose.prototype];
  }
  typed.indices.resize(prototypes.size());
  for(size_t i=0;i<counts.size();++i) typed.indices[i].reserve(counts[i]);
  for(size_t i=0;i<poses.size();++i) typed.indices[poses[i].prototype].push_back(uint32_t(i));
  next.bindings.reserve(placements.size());next.localBindings.reserve(placements.size());
  for(const auto& placement:placements) {
    if(placement.parent>=parents.size() || placement.local>=poses.size())
      throw std::invalid_argument("Point pose placement outside membership");
    next.bindings.push_back(placement.parent);next.localBindings.push_back(placement.local);
  }
  typed.revisions.assign(prototypes.size(),result.data_->from.revision+1);
  next.localRevisions.assign(poses.size(),result.data_->from.revision+1);
  next.locals=std::move(typed);return result;
}

auto InstanceFactors::preparePackedPoseSeed(std::span<const Transform> parents,
    std::span<const Transform> prototypes,std::span<const PackedPoseSource> sources,
    std::span<const PackedLocalBinding> locals,std::span<const Binding> placements) const -> Transaction {
  return preparePackedPoseSeedImpl(parents,prototypes,sources,locals,placements,false);
}
auto InstanceFactors::prepareRawPoseSeed(std::span<const Transform> parents,
    std::span<const Transform> prototypes,std::span<const RawPoseSource> sources,
    std::span<const PackedLocalBinding> locals,std::span<const Binding> placements) const -> Transaction {
  std::vector<PackedPoseSource> descriptors;descriptors.reserve(sources.size());
  for(const auto& s:sources) descriptors.push_back({s.positions,s.scales,s.orientations,s.orientationStorage});
  return preparePackedPoseSeedImpl(parents,prototypes,descriptors,locals,placements,true);
}
auto InstanceFactors::preparePackedPoseSeedImpl(std::span<const Transform> parents,
    std::span<const Transform> prototypes,std::span<const PackedPoseSource> sources,
    std::span<const PackedLocalBinding> locals,std::span<const Binding> placements,bool raw) const -> Transaction {
  if(!raw && !detail::instancePoseSourceSupported())
    throw std::invalid_argument("Packed point sources require RTE/gradual source arithmetic");
  auto result=prepareSeed(parents,{},{});
  auto& next=*result.data_->replacement;
  auto packed=detail::makePackedPoseLocals(prototypes,sources,locals,result.data_->from.revision+1,raw);
  if(placements.size()>=UINT32_MAX) throw std::length_error("Point factor identity space exhausted");
  next.bindings.reserve(placements.size());next.localBindings.reserve(placements.size());
  for(const auto& placement:placements) {
    if(placement.parent>=parents.size() || placement.local>=locals.size())
      throw std::invalid_argument("Packed point placement outside membership");
    next.bindings.push_back(placement.parent);next.localBindings.push_back(placement.local);
  }
  next.localRevisions.assign(locals.size(),result.data_->from.revision+1);
  next.locals=std::move(packed);return result;
}

auto InstanceFactors::preparePackedPoseUpdate(std::span<const ParentEdit> parents,
    std::span<const PrototypeEdit> prototypes,std::span<const PackedSourceEdit> sources) const -> Transaction {
  return preparePackedPoseUpdateImpl(parents,prototypes,sources,false);
}
auto InstanceFactors::prepareRawPoseUpdate(std::span<const ParentEdit> parents,
    std::span<const PrototypeEdit> prototypes,std::span<const RawSourceEdit> sources) const -> Transaction {
  std::vector<PackedSourceEdit> descriptors;descriptors.reserve(sources.size());
  for(const auto& e:sources) {
    const auto& s=e.value;
    descriptors.push_back({e.index,{s.positions,s.scales,s.orientations,s.orientationStorage}});
  }
  return preparePackedPoseUpdateImpl(parents,prototypes,descriptors,true);
}
auto InstanceFactors::preparePackedPoseUpdateImpl(std::span<const ParentEdit> parents,
    std::span<const PrototypeEdit> prototypes,std::span<const PackedSourceEdit> sources,bool raw) const -> Transaction {
  const auto* old=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  if(!old || old->raw!=raw) throw std::invalid_argument("Packed source edit publication policy mismatch");
  if(!raw && (!prototypes.empty() || !sources.empty()) && !detail::instancePoseSourceSupported())
    throw std::invalid_argument("Packed point sources require RTE/gradual source arithmetic");
  Transaction result;result.data_=std::make_unique<Transaction::Data>();
  auto& data=*result.data_;data.from=version();
  data.parents.assign(parents.begin(),parents.end());order(data.parents);
  data.prototypes.assign(prototypes.begin(),prototypes.end());order(data.prototypes);
  data.sources.assign(sources.begin(),sources.end());order(data.sources);
  auto& changes=data.history.changes;
  prepareMatrices(data.parents,impl_->records.parents,changes.parents,changes.nonTranslationParents);
  prepareMatrices(data.prototypes,old->prototypes,changes.prototypes,changes.nonTranslationPrototypes);
  for(const auto& edit:data.prototypes) data.prototypeProperties.push_back(prototypeProperties(edit.value));
  auto prototypeIndex=[&](uint32_t index) {
    const auto found=std::lower_bound(data.prototypes.begin(),data.prototypes.end(),index,
        [](const auto& edit,uint32_t value){return edit.index<value;});
    return found!=data.prototypes.end() && found->index==index ? size_t(found-data.prototypes.begin())
                                                             : data.prototypes.size();
  };
  auto propertyAt=[&](uint32_t index) -> const PrototypeProperties& {
    const auto at=prototypeIndex(index);
    return at<data.prototypes.size()?data.prototypeProperties[at]:old->properties[index];
  };
  auto prototypeAt=[&](uint32_t index) -> const Transform& {
    const auto at=prototypeIndex(index);
    return at<data.prototypes.size()?data.prototypes[at].value:old->prototypes[index];
  };
  size_t used=0;uint32_t previous=0;
  for(size_t i=0;i<data.sources.size();++i) {
    auto& edit=data.sources[i];
    if(edit.index>=old->sources.size() || (i && edit.index==previous))
      throw std::invalid_argument("Invalid or duplicate packed source edit");
    previous=edit.index;
    auto info=detail::describePackedSource(edit.value);
    if(info.count!=old->info[edit.index].count)
      throw std::invalid_argument("Packed source row count changed without replacement");
    const auto fields=detail::changedPackedFields(old->sources[edit.index],edit.value,raw);
    if(!fields) continue;
    // Preserve unchanged property identity as well as its revision. A caller
    // may supply an independently allocated exact restamp beside a real edit.
    const auto& retained=old->sources[edit.index];
    if(!(fields&PackedPositions)) {
      edit.value.positions=retained.positions;edit.value.positionsAnalysis=retained.positionsAnalysis;
    }
    if(!(fields&PackedScales)) {
      edit.value.scales=retained.scales;edit.value.scalesAnalysis=retained.scalesAnalysis;
    }
    if(!(fields&PackedOrientations)) {
      edit.value.orientations=retained.orientations;edit.value.orientationsAnalysis=retained.orientationsAnalysis;
    }
    info=detail::describePackedSource(edit.value);
    const auto& dependency=old->dependencies[edit.index];
    auto facts=old->facts[edit.index];
    if(!raw) detail::validatePackedFields(edit.value,info,dependency.rows,fields,facts);
    changes.sources.push_back({edit.index,fields});
    changes.locals.insert(changes.locals.end(),dependency.ranges.begin(),dependency.ranges.end());
    bool linear=bool(fields&(PackedScales|PackedOrientations));
    if(!linear && (fields&PackedPositions))
      for(auto prototype:dependency.prototypes) linear|=propertyAt(prototype).projective;
    if(linear) changes.nonTranslationLocals.insert(changes.nonTranslationLocals.end(),
                                                  dependency.ranges.begin(),dependency.ranges.end());
    // Common shared prototypes prove finite locals for every finite float pose.
    // Only exceptional prototypes revisit their actual selected authored rows.
    if(!raw) for(auto prototype:dependency.prototypes) if(propertyAt(prototype).floatEnvelope>=2047)
      for(auto local:dependency.locals) {
        const auto& binding=old->bindings[local];
        if(binding.prototype==prototype)
          detail::validatePackedLocal(prototypeAt(prototype),propertyAt(prototype),info,binding);
      }
    data.sourceInfo.push_back(info);
    data.sourceFacts.push_back(facts);
    if(used!=i) data.sources[used]=std::move(edit);
    ++used;
  }
  data.sources.resize(used);
  auto infoAt=[&](uint32_t index) -> const detail::PackedSourceInfo& {
    const auto found=std::lower_bound(data.sources.begin(),data.sources.end(),index,
        [](const auto& edit,uint32_t value){return edit.index<value;});
    return found!=data.sources.end() && found->index==index
        ?data.sourceInfo[size_t(found-data.sources.begin())]:old->info[index];
  };
  if(!raw) for(size_t i=0;i<data.prototypes.size();++i) if(data.prototypeProperties[i].floatEnvelope>=2047) {
    const auto& edit=data.prototypes[i];
    for(auto local:old->prototypeIndices[edit.index]) {
      const auto& binding=old->bindings[local];
      detail::validatePackedLocal(edit.value,data.prototypeProperties[i],infoAt(binding.source),binding);
    }
  }
  merge(changes.locals);merge(changes.nonTranslationLocals);
  data.changed=!data.parents.empty() || !data.prototypes.empty() || !data.sources.empty();
  if(data.changed && data.from.revision==UINT64_MAX) throw std::overflow_error("Point factor revision exhausted");
  data.history.revision=data.from.revision+(data.changed?1:0);
  return result;
}

auto InstanceFactors::prepareUpdate(std::span<const ParentEdit> parents,
                                           std::span<const LocalEdit> locals) const -> Transaction {
  if(localStorage()!=LocalStorage::Matrices && !locals.empty()) {
    // Compatibility escape hatch: independently supplied local matrices retire
    // typed provenance atomically. Ordinary parent-only edits keep pose storage.
    std::vector<ParentEdit> parentEdits(parents.begin(),parents.end());order(parentEdits);
    std::vector<LocalEdit> localEdits(locals.begin(),locals.end());order(localEdits);
    std::vector<Range> ignored,ignoredLinear;
    prepareMatrices(parentEdits,impl_->records.parents,ignored,ignoredLinear);
    uint32_t previous=0;
    for(size_t i=0;i<localEdits.size();++i) {
      if(localEdits[i].index>=localCount() || (i && localEdits[i].index==previous))
        throw std::invalid_argument("Invalid or duplicate point factor edit");
      previous=localEdits[i].index;validate(localEdits[i].value);
    }
    auto nextParents=impl_->records.parents;
    for(const auto& edit:parentEdits) nextParents[edit.index]=edit.value;
    MatrixLocals nextLocals;nextLocals.reserve(localCount());
    for(size_t i=0;i<localCount();++i) nextLocals.push_back(localMatrix(i));
    for(const auto& edit:localEdits) nextLocals[edit.index]=edit.value;
    std::vector<Binding> bindings;bindings.reserve(size());
    for(size_t i=0;i<size();++i) bindings.push_back({impl_->records.bindings[i],impl_->records.localBindings[i]});
    return prepareSeed(nextParents,nextLocals,bindings);
  }
  detail::WallProfile profile("factor-transaction-prepare",version().revision);
  Transaction result;
  result.data_=std::make_unique<Transaction::Data>();
  auto& data=*result.data_;
  data.from=version();
  data.parents.assign(parents.begin(),parents.end());
  data.locals.assign(locals.begin(),locals.end());
  profile.mark("copy");
  // Source refresh normally emits factor edits in storage order. Sorting those
  // large matrix records again moves far more data than checking their indices.
  // Arbitrary callers retain normalization and the duplicate checks below.
  order(data.parents);order(data.locals);
  profile.mark("ordering");
  // Validate, compare, compact and build history in one pass over each large
  // edit array. Everything here is transaction-owned: a late invalid edit can
  // discard the whole candidate without exposing any prefix to readers.
  prepareMatrices(data.parents,impl_->records.parents,data.history.changes.parents,
          data.history.changes.nonTranslationParents);
  if(const auto* values=std::get_if<MatrixLocals>(&impl_->records.locals))
    prepareMatrices(data.locals,*values,data.history.changes.locals,data.history.changes.nonTranslationLocals);
  profile.mark("validate-compare-history");
  data.changed=!data.parents.empty() || !data.locals.empty();
  if (data.changed && data.from.revision==UINT64_MAX)
    throw std::overflow_error("Point factor revision exhausted");
  data.history.revision=data.from.revision+(data.changed?1:0);
  return result;
}

auto InstanceFactors::preparePoseUpdate(std::span<const ParentEdit> parents,
    std::span<const PrototypeEdit> prototypes,std::span<const PoseEdit> poses) const -> Transaction {
  return preparePoseUpdateImpl(parents,prototypes,poses,{}, {},false);
}
auto InstanceFactors::preparePoseUpdate(std::span<const ParentEdit> parents,
    std::span<const PrototypeEdit> prototypes,std::span<const Range> batches,
    PoseBatchGenerator generator) const -> Transaction {
  return preparePoseUpdateImpl(parents,prototypes,{},batches,generator,true);
}
auto InstanceFactors::prepareAuthoredPoseUpdate(std::span<const ParentEdit> parents,
    std::span<const PrototypeEdit> prototypes,std::span<const AuthoredPoseBatch> authored) const -> Transaction {
  return preparePoseUpdateImpl(parents,prototypes,{},{},{},false,authored);
}
auto InstanceFactors::preparePoseUpdateImpl(std::span<const ParentEdit> parents,
    std::span<const PrototypeEdit> prototypes,std::span<const PoseEdit> poses,
    std::span<const Range> batches,PoseBatchGenerator generator,bool generated,
    std::span<const AuthoredPoseBatch> authored) const -> Transaction {
  if(const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals)) {
    if(poses.empty() && batches.empty() && authored.empty())
      return packed->raw?prepareRawPoseUpdate(parents,prototypes,{})
                        :preparePackedPoseUpdate(parents,prototypes,{});
    if(!detail::instancePoseSourceSupported())
      throw std::invalid_argument("Typed point poses require RTE/gradual source arithmetic");
    // An independent canonical-pose edit changes representation authority.
    // Materialize only for this explicit compatibility operation, never as a
    // retained mirror beside packed rows. Work on a private owner so failures
    // and callbacks cannot partially publish the conversion.
    const auto from=version();
    if(from.revision==UINT64_MAX) throw std::overflow_error("Point factor revision exhausted");
    std::vector<Pose> resolved;resolved.reserve(packed->bindings.size());
    for(const auto& binding:packed->bindings)
      resolved.push_back(detail::resolvePackedPose(packed->info[binding.source],binding));
    std::vector<Binding> placements;placements.reserve(size());
    for(size_t i=0;i<size();++i)
      placements.push_back({impl_->records.bindings[i],impl_->records.localBindings[i]});
    InstanceFactors candidate;
    candidate.seedPoses(impl_->records.parents,packed->prototypes,resolved,placements);
    struct Callback {
      const InstanceFactors* owner;Version version;PoseBatchGenerator original;
    } callback{this,from,generator};
    if(generator.fill) generator={&callback,[](void* context,size_t batch,std::span<Pose> output) {
      auto& callback=*static_cast<Callback*>(context);
      callback.original.fill(callback.original.context,batch,output);
      if(callback.owner->version()!=callback.version)
        throw std::logic_error("Point pose generator changed factor owner");
    }};
    auto update=candidate.preparePoseUpdateImpl(parents,prototypes,poses,batches,generator,generated,authored);
    if(version()!=from) throw std::logic_error("Point pose generator changed factor owner");
    if(!candidate.commit(std::move(update))) throw std::logic_error("Packed point conversion changed owner");
    Transaction result;result.data_=std::make_unique<Transaction::Data>();
    auto& data=*result.data_;data.from=from;data.changed=true;
    data.replacement=std::make_unique<Records>(std::move(candidate.impl_->records));
    auto& next=*data.replacement;const auto revision=from.revision+1;
    std::fill(next.parentRevisions.begin(),next.parentRevisions.end(),revision);
    std::fill(next.localRevisions.begin(),next.localRevisions.end(),revision);
    auto& typed=std::get<PoseLocals>(next.locals);
    std::fill(typed.revisions.begin(),typed.revisions.end(),revision);
    return result;
  }
  const auto* old=std::get_if<PoseLocals>(&impl_->records.locals);
  if(!old) throw std::invalid_argument("Pose edits require typed local storage");
  if((!prototypes.empty() || !poses.empty() || !batches.empty() || !authored.empty()) &&
      !detail::instancePoseSourceSupported())
    throw std::invalid_argument("Typed point poses require RTE/gradual source arithmetic");
  detail::WallProfile profile("factor-pose-transaction-prepare",version().revision);
  Transaction result;result.data_=std::make_unique<Transaction::Data>();
  auto& data=*result.data_;data.from=version();
  data.parents.assign(parents.begin(),parents.end());
  data.prototypes.assign(prototypes.begin(),prototypes.end());
  // Callbacks may mutate their own input containers. Keep the validated range
  // schedule independent of those lifetimes, as for parent/prototype edits.
  const std::vector<Range> generatedBatches(batches.begin(),batches.end());
  profile.mark("copy");
  size_t generatedCount=0,previousEnd=0;
  for(size_t i=0;i<generatedBatches.size();++i) {
    const auto range=generatedBatches[i];
    if(!range.count || range.first>old->values.size() ||
       range.count>old->values.size()-range.first || (i && range.first<previousEnd))
      throw std::invalid_argument("Invalid or overlapping point pose batch");
    if(range.count>data.poses.max_size()-generatedCount)
      throw std::length_error("Generated point pose payload exceeds host size");
    generatedCount+=range.count;previousEnd=range.first+range.count;
  }
  if(!generatedBatches.empty() && !generator.fill)
    throw std::invalid_argument("Missing point pose batch generator");
  size_t authoredCount=0;previousEnd=0;
  for(size_t i=0;i<authored.size();++i) {
    const auto& batch=authored[i];const auto range=batch.locals;
    if(!range.count || range.first>old->values.size() ||
       range.count>old->values.size()-range.first || (i && range.first<previousEnd) ||
       batch.prototype>=old->prototypes.size())
      throw std::invalid_argument("Invalid authored point pose batch");
    const auto& source=batch.source;
    if(source.positions.size()%3 ||
       (!source.scales.empty() && source.scales.size()!=source.positions.size()) ||
       (!source.orientations.empty() && source.orientations.size()!=source.positions.size()/3))
      throw std::invalid_argument("Invalid authored point pose field shapes");
    const auto stride=batch.sourceIndexStride,offset=batch.sourceIndexOffset;
    const size_t bytes=batch.sourceIndices.size();
    // Subtraction/division proves the final uint32 lies within the view without
    // ever forming a potentially overflowing offset+(count-1)*stride+4.
    if(stride<sizeof(uint32_t) || offset>stride-sizeof(uint32_t) || offset>bytes ||
       bytes-offset<sizeof(uint32_t) ||
       range.count-1>(bytes-offset-sizeof(uint32_t))/stride)
      throw std::invalid_argument("Invalid authored point pose index layout");
    if(range.count>data.poses.max_size()-authoredCount)
      throw std::length_error("Authored point pose payload exceeds host size");
    authoredCount+=range.count;previousEnd=range.first+range.count;
  }
  if(generated) profile.mark("setup");
  order(data.parents);order(data.prototypes);
  profile.mark("ordering");
  prepareMatrices(data.parents,impl_->records.parents,data.history.changes.parents,data.history.changes.nonTranslationParents);
  prepareMatrices(data.prototypes,old->prototypes,data.history.changes.prototypes,data.history.changes.nonTranslationPrototypes);
  data.prototypeProperties.reserve(data.prototypes.size());
  for(const auto& edit:data.prototypes) data.prototypeProperties.push_back(prototypeProperties(edit.value));
  uint32_t cachedPrototype=UINT32_MAX;
  const Transform* selectedPrototype=nullptr;
  const PrototypeProperties* selectedProperties=nullptr;
  auto selectPrototype=[&](uint32_t index) {
    if(index==cachedPrototype) return;
    const auto found=std::lower_bound(data.prototypes.begin(),data.prototypes.end(),index,
        [](const auto& edit,uint32_t value){return edit.index<value;});
    const bool edited=found!=data.prototypes.end() && found->index==index;
    selectedPrototype=edited?&found->value:&old->prototypes[index];
    selectedProperties=edited?&data.prototypeProperties[size_t(found-data.prototypes.begin())]:&old->properties[index];
    cachedPrototype=index;
  };
  struct DependencyEdit {uint32_t prototype,local;bool add;};
  std::vector<DependencyEdit> dependencies;
  // Every route reaches the same comparisons, local-product validation and
  // dependency history. Generic inputs validate their fields first; authored
  // construction establishes those properties as it produces the owned value.
  const auto stageValidatedPose=[&](uint32_t index,const Pose& pose,bool quaternionBounded) {
    const auto& prior=old->values[index];
    if(std::memcmp(&pose,&prior,sizeof(Pose))==0) return false;
    selectPrototype(pose.prototype);
    validateLocal(*selectedPrototype,*selectedProperties,pose,quaternionBounded);
    const bool linear=std::memcmp(reinterpret_cast<const std::byte*>(&pose)+12,
                                 reinterpret_cast<const std::byte*>(&prior)+12,sizeof(Pose)-12)!=0 ||
                      selectedProperties->projective;
    append(data.history.changes.locals,index);
    if(linear) append(data.history.changes.nonTranslationLocals,index);
    if(prior.prototype!=pose.prototype) {
      dependencies.push_back({prior.prototype,index,false});
      dependencies.push_back({pose.prototype,index,true});
    }
    return true;
  };
  const auto stagePose=[&](uint32_t index,const Pose& pose) {
    return stageValidatedPose(index,pose,validate(pose,old->prototypes.size()));
  };
  // Validate the increasing input in one pass, including no-ops. If a caller
  // supplied unordered edits, discard the staged prefix and retry with sorted
  // lightweight offsets. No pose-record prescan/copy is needed on the ordinary
  // ordered path; every published value is still owned by the transaction.
  const auto stagePoses=[&](std::span<const size_t> poseOrder) {
    uint32_t previous=0;
    for(size_t i=0;i<poses.size();++i) {
      const auto& edit=poses[poseOrder.empty()?i:poseOrder[i]];
      if(i && edit.index<previous) return false;
      if(edit.index>=old->values.size() || (i && previous==edit.index))
        throw std::invalid_argument("Invalid or duplicate point pose edit");
      previous=edit.index;
      if(!stagePose(edit.index,edit.value)) continue;
      if(data.poses.empty()) data.poses.reserve(poses.size());
      data.poses.push_back(edit.value);
    }
    return true;
  };
  if(!authored.empty()) {
    // Unlike arbitrary writable callbacks, construction owns every field and
    // can append only changed values. There is no dense default-initialization
    // pass, temporary normalized-pose array or second field-validation walk.
    data.poses.reserve(authoredCount);
    profile.mark("authored-setup");
    for(const auto& batch:authored) {
      const auto& source=batch.source;
      const size_t sourceCount=source.positions.size()/3;
      for(size_t i=0;i<batch.locals.count;++i) {
        uint32_t row;
        std::memcpy(&row,batch.sourceIndices.data()+batch.sourceIndexOffset+i*batch.sourceIndexStride,
                    sizeof(row));
        if(row>=sourceCount) throw std::invalid_argument("Authored point pose row outside source");
        Pose pose;pose.prototype=batch.prototype;
        for(size_t axis=0;axis<3;++axis) {
          pose.position[axis]=source.positions[size_t(row)*3+axis];
          if(!source.scales.empty()) pose.scale[axis]=source.scales[size_t(row)*3+axis];
          if((std::bit_cast<uint32_t>(pose.position[axis])&0x7fffffffu)>=0x7f800000u ||
             (std::bit_cast<uint32_t>(pose.scale[axis])&0x7fffffffu)>=0x7f800000u)
            throw std::invalid_argument("Non-finite authored point pose field");
        }
        pose.flags=source.orientations.empty()?0:Pose::HasOrientation;
        if(pose.flags) {
          const auto& q=source.orientations[row];
          pose.normalizedQuaternion={q.x,q.y,q.z,q.w};
        }
        // The shared strict normalizer preserves the original arithmetic and
        // checks the resulting finite abs(q)<=2 domain itself. Large finite
        // inputs may normalize to signed zero after length overflow; their
        // authored magnitude is not a reason to reject source semantics.
        if(!detail::normalizeBoundedInstancePose(pose))
          throw std::invalid_argument("Invalid authored point pose orientation");
        if(stageValidatedPose(uint32_t(batch.locals.first+i),pose,true)) data.poses.push_back(pose);
      }
    }
    // This is intentionally the fused construction/comparison/history cost,
    // not a timing of normalization alone or of the removed duplicate checks.
    profile.mark("authored-construction-and-stage");
  } else if(generated) {
    // resize constructs legal Pose objects before writable spans are exposed.
    // All batches share this allocation; compacting a completed batch only
    // writes earlier slots, never another batch's unfilled destination.
    data.poses.resize(generatedCount);
    profile.mark("setup");
    size_t first=0,used=0;
    for(size_t batch=0;batch<generatedBatches.size();++batch) {
      const auto range=generatedBatches[batch];
      generator.fill(generator.context,batch,std::span<Pose>(data.poses).subspan(first,range.count));
      profile.mark("generation");
      // A callback can replace storage, so check before dereferencing old or
      // any cached prototype pointer. Reentrant changes remain authoritative;
      // only this outer candidate is discarded.
      if(version()!=data.from)
        throw std::logic_error("Point pose generator changed factor owner");
      if(!detail::instancePoseSourceSupported())
        throw std::invalid_argument("Typed point poses require RTE/gradual source arithmetic");
      for(size_t i=0;i<range.count;++i) {
        const auto& pose=data.poses[first+i];
        if(!stagePose(uint32_t(range.first+i),pose)) continue;
        if(used!=first+i) data.poses[used]=pose;
        ++used;
      }
      profile.mark("validate");
      first+=range.count;
    }
    data.poses.resize(used);
  } else if(!stagePoses({})) {
    data.poses.clear();dependencies.clear();
    data.history.changes.locals.clear();data.history.changes.nonTranslationLocals.clear();
    cachedPrototype=UINT32_MAX;
    std::vector<size_t> poseOrder(poses.size());
    for(size_t i=0;i<poseOrder.size();++i) poseOrder[i]=i;
    std::sort(poseOrder.begin(),poseOrder.end(),[&](size_t a,size_t b){return poses[a].index<poses[b].index;});
    if(!stagePoses(poseOrder)) throw std::logic_error("Unordered point pose offsets");
  }
  // A prototype edit affects its dependent locals without manufacturing local
  // records/revisions. Pose edits were checked against the proposed prototype
  // above; the remaining dependents use their existing source pose.
  const auto& changedLocals=data.history.changes.locals;
  for(size_t i=0;i<data.prototypes.size() && data.poses.size()!=old->values.size();++i) {
    const auto& edit=data.prototypes[i];auto changed=changedLocals.begin();
    for(uint32_t local:old->indices[edit.index]) {
      // One edited prototype walks the ranges once. Multiple prototypes query
      // the same compact journal instead of restarting a changed-record scan.
      bool poseChanged=false;
      if(data.prototypes.size()==1) {
        while(changed!=changedLocals.end() && changed->first+changed->count<=local) ++changed;
        poseChanged=changed!=changedLocals.end() && changed->first<=local;
      } else {
        const auto next=std::upper_bound(changedLocals.begin(),changedLocals.end(),local,
            [](uint32_t index,const Range& range){return index<range.first;});
        if(next!=changedLocals.begin()) {
          const auto& range=*(next-1);
          poseChanged=local-range.first<range.count;
        }
      }
      if(poseChanged) continue;
      validateLocal(edit.value,data.prototypeProperties[i],old->values[local],boundedQuaternion(old->values[local]));
    }
  }
  profile.mark("validate");
  std::sort(dependencies.begin(),dependencies.end(),[](const auto& a,const auto& b) {
    return a.prototype!=b.prototype?a.prototype<b.prototype:a.local<b.local;
  });
  for(size_t first=0;first<dependencies.size();) {
    size_t end=first+1;
    while(end<dependencies.size() && dependencies[end].prototype==dependencies[first].prototype) ++end;
    const uint32_t index=dependencies[first].prototype;
    const auto& prior=old->indices[index];
    Transaction::Data::Dependencies next;next.prototype=index;
    next.locals.reserve(prior.size()+size_t(std::count_if(dependencies.begin()+first,dependencies.begin()+end,
                                                       [](const auto& edit){return edit.add;})));
    auto cursor=prior.begin();
    for(size_t i=first;i<end;++i) {
      const auto edit=dependencies[i];
      while(cursor!=prior.end() && *cursor<edit.local) next.locals.push_back(*cursor++);
      if(edit.add) {
        if(cursor!=prior.end() && *cursor==edit.local) throw std::logic_error("Duplicate prototype dependency");
        next.locals.push_back(edit.local);
      } else {
        if(cursor==prior.end() || *cursor!=edit.local) throw std::logic_error("Missing prototype dependency");
        ++cursor;
      }
    }
    next.locals.insert(next.locals.end(),cursor,prior.end());
    data.dependencies.push_back(std::move(next));first=end;
  }
  profile.mark("dependency");
  data.changed=!data.parents.empty() || !data.prototypes.empty() || !data.poses.empty();
  if(data.changed && data.from.revision==UINT64_MAX) throw std::overflow_error("Point factor revision exhausted");
  data.history.revision=data.from.revision+(data.changed?1:0);
  return result;
}

bool InstanceFactors::commit(Transaction&& transaction) noexcept {
  detail::WallProfile profile("factor-transaction-commit",version().revision);
  auto data=std::move(transaction.data_);
  if (!data || data->from != version()) return false;
  if (!data->changed) return true;
  const uint64_t revision=impl_->version.revision+1;
  if (data->replacement) {
    std::swap(impl_->records,*data->replacement);
    for (auto& entry : impl_->history) {
      entry.revision=0;
      entry.changes.parents.clear();
      entry.changes.locals.clear();
      entry.changes.nonTranslationParents.clear();
      entry.changes.nonTranslationLocals.clear();
      entry.changes.prototypes.clear();entry.changes.nonTranslationPrototypes.clear();
      entry.changes.sources.clear();
    }
    impl_->floor=revision;
    impl_->count=impl_->oldest=0;
  } else {
    for (const auto& edit : data->parents) {
      impl_->records.parents[edit.index]=edit.value;
      impl_->records.parentRevisions[edit.index]=revision;
    }
    for (const auto& edit : data->locals) {
      std::get<MatrixLocals>(impl_->records.locals)[edit.index]=edit.value;
      impl_->records.localRevisions[edit.index]=revision;
    }
    if(auto* typed=std::get_if<PoseLocals>(&impl_->records.locals)) {
      for(size_t i=0;i<data->prototypes.size();++i) {
        const auto& edit=data->prototypes[i];typed->prototypes[edit.index]=edit.value;
        typed->revisions[edit.index]=revision;typed->properties[edit.index]=data->prototypeProperties[i];
      }
      const auto& changedLocals=data->history.changes.locals;
      const bool completePoses=changedLocals.size()==1 && changedLocals.front().first==0 &&
          changedLocals.front().count==typed->values.size() && data->poses.size()==typed->values.size();
      // Unique validated edits covering every local already form the complete
      // ordered table. Retire the old allocation with this transaction instead
      // of copying the entire candidate into it. Sparse commits keep their
      // original range copies, and every changed revision is filled below.
      if(completePoses) typed->values.swap(data->poses);
      size_t poseOffset=0;
      for(const auto range:data->history.changes.locals) {
        if(!completePoses)
          std::copy_n(data->poses.data()+poseOffset,range.count,typed->values.data()+range.first);
        std::fill_n(impl_->records.localRevisions.data()+range.first,range.count,revision);
        poseOffset+=range.count;
      }
      for(auto& dependency:data->dependencies) typed->indices[dependency.prototype].swap(dependency.locals);
    }
    if(auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals)) {
      for(size_t i=0;i<data->prototypes.size();++i) {
        const auto& edit=data->prototypes[i];packed->prototypes[edit.index]=edit.value;
        packed->properties[edit.index]=data->prototypeProperties[i];
        packed->prototypeRevisions[edit.index]=revision;
      }
      for(size_t i=0;i<data->sources.size();++i) {
        auto& edit=data->sources[i];const auto fields=data->history.changes.sources[i].fields;
        packed->sources[edit.index]=std::move(edit.value);packed->info[edit.index]=data->sourceInfo[i];
        packed->facts[edit.index]=data->sourceFacts[i];
        auto& versions=packed->sourceRevisions[edit.index];
        if(fields&PackedPositions) versions.positions=revision;
        if(fields&PackedScales) versions.scales=revision;
        if(fields&PackedOrientations) versions.orientations=revision;
      }
    }
    const size_t slot=(impl_->oldest+impl_->count)%impl_->history.size();
    if (impl_->count==impl_->history.size()) {
      impl_->floor=impl_->history[slot].revision;
      impl_->oldest=(impl_->oldest+1)%impl_->history.size();
    } else ++impl_->count;
    impl_->history[slot]=std::move(data->history);
  }
  impl_->version.revision=revision;
  // The scope's remaining time includes destruction of transaction storage.
  profile.mark("publication");
  return true;
}
void InstanceFactors::seed(std::span<const Transform> parents,
                                    std::span<const Transform> locals,
                                    std::span<const Binding> placements) {
  auto transaction=prepareSeed(parents,locals,placements);
  if (!commit(std::move(transaction))) throw std::logic_error("Concurrent point factor replacement");
}
bool InstanceFactors::update(std::span<const ParentEdit> parents,
                                     std::span<const LocalEdit> locals) {
  auto transaction=prepareUpdate(parents,locals);
  const bool changed=transaction.changed();
  if (!commit(std::move(transaction))) throw std::logic_error("Concurrent point factor update");
  return changed;
}
void InstanceFactors::seedPoses(std::span<const Transform> parents,std::span<const Transform> prototypes,
    std::span<const Pose> poses,std::span<const Binding> placements) {
  auto transaction=preparePoseSeed(parents,prototypes,poses,placements);
  if(!commit(std::move(transaction))) throw std::logic_error("Concurrent point pose replacement");
}
bool InstanceFactors::updatePoses(std::span<const ParentEdit> parents,std::span<const PrototypeEdit> prototypes,
    std::span<const PoseEdit> poses) {
  auto transaction=preparePoseUpdate(parents,prototypes,poses);const bool changed=transaction.changed();
  if(!commit(std::move(transaction))) throw std::logic_error("Concurrent point pose update");
  return changed;
}
size_t InstanceFactors::size() const { return impl_->records.bindings.size(); }
size_t InstanceFactors::parentCount() const { return impl_->records.parents.size(); }
size_t InstanceFactors::localCount() const { return impl_->records.localRevisions.size(); }
auto InstanceFactors::version() const -> Version { return impl_->version; }
auto InstanceFactors::localStorage() const -> LocalStorage {
  if(std::holds_alternative<PoseLocals>(impl_->records.locals)) return LocalStorage::Poses;
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?(packed->raw?LocalStorage::RawAuthoredRows:LocalStorage::AuthoredRows):LocalStorage::Matrices;
}
auto InstanceFactors::parents() const -> std::span<const Transform> { return impl_->records.parents; }
auto InstanceFactors::locals() const -> std::span<const Transform> {
  const auto* values=std::get_if<MatrixLocals>(&impl_->records.locals);
  return values?std::span<const Transform>(*values):std::span<const Transform>{};
}
auto InstanceFactors::prototypes() const -> std::span<const Transform> {
  const auto* typed=std::get_if<PoseLocals>(&impl_->records.locals);
  if(typed) return typed->prototypes;
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?std::span<const Transform>(packed->prototypes):std::span<const Transform>{};
}
auto InstanceFactors::poses() const -> std::span<const Pose> {
  const auto* typed=std::get_if<PoseLocals>(&impl_->records.locals);
  return typed?std::span<const Pose>(typed->values):std::span<const Pose>{};
}
auto InstanceFactors::packedSources() const -> std::span<const PackedPoseSource> {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed && !packed->raw?std::span<const PackedPoseSource>(packed->sources):std::span<const PackedPoseSource>{};
}
size_t InstanceFactors::packedSourceCount() const {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?packed->sources.size():0;
}
auto InstanceFactors::packedSourceBytes(size_t index) const -> RawPoseSource {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  if(!packed) throw std::out_of_range("No authored point sources");
  const auto& s=packed->sources.at(index);
  return {s.positions,s.scales,s.orientations,s.orientationStorage};
}
auto InstanceFactors::packedLocalBindings() const -> std::span<const PackedLocalBinding> {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?std::span<const PackedLocalBinding>(packed->bindings):std::span<const PackedLocalBinding>{};
}
auto InstanceFactors::packedSourceVersions() const -> std::span<const PackedSourceVersion> {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?std::span<const PackedSourceVersion>(packed->sourceRevisions):std::span<const PackedSourceVersion>{};
}
auto InstanceFactors::packedSourceFacts() const -> std::span<const PackedSourceFacts> {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed && !packed->raw?std::span<const PackedSourceFacts>(packed->facts):std::span<const PackedSourceFacts>{};
}
void InstanceFactors::validateAuthoredSources() const {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  if(!packed || !packed->raw || packed->validatedRevision==version().revision) return;
  for(size_t i=0;i<packed->sources.size();++i) {
    PackedSourceFacts facts;
    detail::validatePackedFields(packed->sources[i],packed->info[i],packed->dependencies[i].rows,
                                PackedPositions|PackedScales|PackedOrientations,facts);
  }
  for(const auto& b:packed->bindings)
    detail::validatePackedLocal(packed->prototypes[b.prototype],packed->properties[b.prototype],
                                packed->info[b.source],b);
  packed->validatedRevision=version().revision;
}
auto InstanceFactors::packedLayoutIdentity() const -> std::shared_ptr<const void> {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?packed->layoutIdentity:std::shared_ptr<const void>{};
}
auto InstanceFactors::prototypeLocalIndices(uint32_t index) const -> std::span<const uint32_t> {
  const auto* typed=std::get_if<PoseLocals>(&impl_->records.locals);
  if(typed) return typed->indices.at(index);
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?std::span<const uint32_t>(packed->prototypeIndices.at(index)):std::span<const uint32_t>{};
}
auto InstanceFactors::sourceLocalIndices(uint32_t index) const -> std::span<const uint32_t> {
  const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals);
  return packed?std::span<const uint32_t>(packed->dependencies.at(index).locals):std::span<const uint32_t>{};
}
auto InstanceFactors::localMatrix(size_t index) const -> Transform {
  if(const auto* values=std::get_if<MatrixLocals>(&impl_->records.locals)) return values->at(index);
  if(const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals)) {
    const auto& binding=packed->bindings.at(index);
    return detail::resolvePackedLocal(packed->prototypes[binding.prototype],packed->info[binding.source],binding);
  }
  const auto& typed=std::get<PoseLocals>(impl_->records.locals);const auto& pose=typed.values.at(index);
  Transform result;
  if(!detail::composeSealedInstancePose(typed.prototypes[pose.prototype],pose,result))
    throw std::invalid_argument("Non-finite or unsupported point-instance local reconstruction");
  return result;
}
auto InstanceFactors::parentIndices() const -> std::span<const uint32_t> { return impl_->records.bindings; }
auto InstanceFactors::localIndices() const -> std::span<const uint32_t> { return impl_->records.localBindings; }

bool InstanceFactors::changesSince(Version from, Changes& output) const {
  output.parents.clear();output.locals.clear();
  output.nonTranslationParents.clear();output.nonTranslationLocals.clear();
  output.prototypes.clear();output.nonTranslationPrototypes.clear();
  output.sources.clear();
  if (from.owner!=impl_->version.owner || from.revision<impl_->floor ||
      from.revision>impl_->version.revision) return false;
  if (from.revision==impl_->version.revision) return true;
  for (size_t i=0;i<impl_->count;++i) {
    const auto& entry=impl_->history[(impl_->oldest+i)%impl_->history.size()];
    if (entry.revision<=from.revision) continue;
    output.parents.insert(output.parents.end(),entry.changes.parents.begin(),entry.changes.parents.end());
    output.locals.insert(output.locals.end(),entry.changes.locals.begin(),entry.changes.locals.end());
    output.nonTranslationParents.insert(output.nonTranslationParents.end(),
      entry.changes.nonTranslationParents.begin(),entry.changes.nonTranslationParents.end());
    output.nonTranslationLocals.insert(output.nonTranslationLocals.end(),
      entry.changes.nonTranslationLocals.begin(),entry.changes.nonTranslationLocals.end());
    output.prototypes.insert(output.prototypes.end(),entry.changes.prototypes.begin(),entry.changes.prototypes.end());
    output.nonTranslationPrototypes.insert(output.nonTranslationPrototypes.end(),
      entry.changes.nonTranslationPrototypes.begin(),entry.changes.nonTranslationPrototypes.end());
    output.sources.insert(output.sources.end(),entry.changes.sources.begin(),entry.changes.sources.end());
  }
  merge(output.parents);merge(output.locals);
  merge(output.nonTranslationParents);merge(output.nonTranslationLocals);
  merge(output.prototypes);merge(output.nonTranslationPrototypes);
  std::sort(output.sources.begin(),output.sources.end(),[](const auto& a,const auto& b){return a.source<b.source;});
  size_t used=0;
  for(const auto change:output.sources) {
    if(used && output.sources[used-1].source==change.source) output.sources[used-1].fields|=change.fields;
    else output.sources[used++]=change;
  }
  output.sources.resize(used);
  return true;
}
auto InstanceFactors::world(size_t placement) const -> Transform {
  const auto parentIndex=impl_->records.bindings.at(placement);
  const auto local=localMatrix(impl_->records.localBindings[placement]);
  const auto& parent=impl_->records.parents[parentIndex];
  Transform result{};
  // Preserve the ordered double-precision product used by source publication.
  for (int row=0;row<4;++row)
    for (int column=0;column<4;++column)
      for (int k=0;k<4;++k)
        result[row*4+column]+=local[row*4+k]*parent[k*4+column];
  if (!std::all_of(result.begin(),result.end(),[](double value){return std::isfinite(value);}))
    throw std::invalid_argument("Non-finite point-instance world transform");
  return result;
}
auto InstanceFactors::worldVersion(size_t placement) const -> WorldVersion {
  const auto parent=impl_->records.bindings.at(placement);
  const auto local=impl_->records.localBindings[placement];
  const auto* typed=std::get_if<PoseLocals>(&impl_->records.locals);
  if(const auto* packed=std::get_if<PackedPoseLocals>(&impl_->records.locals)) {
    const auto& binding=packed->bindings[local];const auto& source=packed->sourceRevisions[binding.source];
    return {impl_->version.owner,impl_->records.parentRevisions[parent],impl_->records.localRevisions[local],
            uint32_t(placement),packed->prototypeRevisions[binding.prototype],
            std::max({source.positions,source.scales,source.orientations})};
  }
  return {impl_->version.owner,impl_->records.parentRevisions[parent],
          impl_->records.localRevisions[local],uint32_t(placement),
          typed?typed->revisions[typed->values[local].prototype]:0};
}
bool InstanceFactors::resolveWorld(size_t placement, WorldVersion& cached,
                                           std::span<double,16> destination) const {
  const auto current=worldVersion(placement);
  if (cached==current) return false;
  const auto resolved=world(placement);
  std::copy(resolved.begin(),resolved.end(),destination.begin());
  cached=current;
  return true;
}
} // namespace ovr
