// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "instance_packed_source.h"
#include <ovr/detail/instance_pose_source.h>
#include <algorithm>
#include <bit>
#include <cstring>
#include <stdexcept>

namespace ovr::detail {
namespace {
using State=InstanceFactors;
std::span<const std::byte> bytes(const State::PoseBytes& value) {
  return value?std::as_bytes(std::span(*value)):std::span<const std::byte>{};
}
bool same(const State::PoseBytes& a,const State::PoseBytes& b) {
  if(a==b) return true;
  if(!a || !b || a->size()!=b->size()) return false;
  return a->empty() || std::memcmp(a->data(),b->data(),a->size())==0;
}
void append(std::vector<State::Range>& ranges,size_t local) {
  if(!ranges.empty() && ranges.back().first+ranges.back().count==local) ++ranges.back().count;
  else ranges.push_back({local,1});
}
void unique(std::vector<uint32_t>& values) {
  std::sort(values.begin(),values.end());values.erase(std::unique(values.begin(),values.end()),values.end());
}
void validateDecodedOrientation(PoseOrientationView orientations,uint32_t row,bool& gpuOrientation) {
  const auto q=orientations[row];
  uint64_t maximum=0;
  for(double value:{q.x,q.y,q.z,q.w}) {
    const auto magnitude=std::bit_cast<uint64_t>(value)&UINT64_C(0x7fffffffffffffff);
    if(magnitude>=UINT64_C(0x7ff0000000000000))
      throw std::invalid_argument("Non-finite packed point orientation");
    maximum=std::max(maximum,magnitude);
  }
  // A four-component norm lies between max(|q|) and 2*max(|q|).
  // Leave generous room around 1e-15 for portable GPU normalization.
  const double magnitude=std::bit_cast<double>(maximum);
  if(magnitude>=4e-16 && magnitude<=2e-15) gpuOrientation=false;
}
}
PackedSourceInfo describePackedSource(State::PackedPoseSource& source) {
  if(!source.positions) throw std::invalid_argument("Missing packed point positions");
  if(source.scales && source.scales->empty()) source.scales.reset();
  if(source.orientations && source.orientations->empty()) source.orientations.reset();
  if(!source.scales) source.scalesAnalysis={};
  if(!source.orientations) source.orientationsAnalysis={};
  PackedSourceInfo result;
  result.positions=PoseFloatView::fromBytes(bytes(source.positions));
  result.scales=PoseFloatView::fromBytes(bytes(source.scales));
  if(result.positions.size()%3 || (!result.scales.empty() && result.scales.size()!=result.positions.size()))
    throw std::invalid_argument("Invalid packed point vector shape");
  result.count=result.positions.size()/3;
  if(result.count>=UINT32_MAX) throw std::length_error("Packed source row space exhausted");
  if(source.orientations) {
    switch(source.orientationStorage) {
      case PoseOrientationView::Storage::Half:
        result.orientations=PoseOrientationView::fromHalfBytes(bytes(source.orientations));break;
      case PoseOrientationView::Storage::Float:
        result.orientations=PoseOrientationView::fromFloatBytes(bytes(source.orientations));break;
      case PoseOrientationView::Storage::Double:
        result.orientations=PoseOrientationView::fromDoubleBytes(bytes(source.orientations));break;
      default:throw std::invalid_argument("Invalid packed point orientation encoding");
    }
    if(result.orientations.size()!=result.count)
      throw std::invalid_argument("Invalid packed point orientation count");
  } else source.orientationStorage=PoseOrientationView::Storage::Float;
  return result;
}
uint8_t changedPackedFields(const State::PackedPoseSource& a,const State::PackedPoseSource& b,bool identityOnly) {
  const auto equal=[&](const auto& x,const auto& y){return identityOnly?x==y:same(x,y);};
  return uint8_t((equal(a.positions,b.positions)?0:State::PackedPositions) |
                (equal(a.scales,b.scales)?0:State::PackedScales) |
                (a.orientationStorage==b.orientationStorage && equal(a.orientations,b.orientations)
                    ?0:State::PackedOrientations));
}
void validatePackedFields(const State::PackedPoseSource& owner,const PackedSourceInfo& source,
                          std::span<const uint32_t> rows,uint8_t fields,
                          State::PackedSourceFacts& facts) {
  auto finite=[](PoseFloatView values,const State::PoseBytes& owner,const PosePropertyAnalysis& analysis) {
    uint32_t maximum=0;
    if(!analysis.floatMaximum(owner,maximum)) for(size_t i=0;i<values.size();++i) {
      const auto magnitude=std::bit_cast<uint32_t>(values[i])&0x7fffffffu;
      if(magnitude>=0x7f800000u)
        throw std::invalid_argument("Non-finite packed point vector");
      maximum=std::max(maximum,magnitude);
    }
    return double(std::bit_cast<float>(maximum));
  };
  if(fields&State::PackedPositions)
    facts.maximumPosition=finite(source.positions,owner.positions,owner.positionsAnalysis);
  if(fields&State::PackedScales)
    facts.maximumScale=source.scales.empty()?1:finite(source.scales,owner.scales,owner.scalesAnalysis);
  // Source validation has always allowed unused quaternion rows. Bindings own
  // this selected set; a producer cannot bypass checks with a validation flag.
  if(fields&State::PackedOrientations) {
    facts.gpuOrientation=source.orientations.empty() ||
        source.orientations.storage()!=PoseOrientationView::Storage::Double;
    // A core-created all-row proof is independent of selected-row membership.
    // Otherwise retain selected validation, including unused malformed rows.
    if(!source.orientations.empty() &&
       !owner.orientationsAnalysis.certifiesOrientations(owner.orientations,source.orientations.storage()))
    for(auto row:rows) {
      if(row>=source.count) throw std::invalid_argument("Packed point row outside source");
      if(source.orientations.storage()==PoseOrientationView::Storage::Half) {
        uint16_t q[4];
        std::memcpy(q,source.orientations.bytes().data()+size_t(row)*sizeof(q),sizeof(q));
        bool finite=true;
        for(auto component:q) finite&=(component&0x7c00u)!=0x7c00u;
        // Every finite nonzero half is at least 2^-24, far above the norm
        // ambiguity interval. No widening or magnitude calculation is needed.
        // Decode malformed rows through the original path so signaling-NaN
        // conversion behavior is preserved before the transaction rejects them.
        if(finite) continue;
      }
      validateDecodedOrientation(source.orientations,row,facts.gpuOrientation);
    }
  }
}
PackedPrototypeProperties packedPrototypeProperties(const State::Transform& prototype) {
  for(double value:prototype)
    if((std::bit_cast<uint64_t>(value)&UINT64_C(0x7fffffffffffffff))>=UINT64_C(0x7ff0000000000000))
      throw std::invalid_argument("Non-finite packed point prototype");
  PackedPrototypeProperties result;
  result.exponent=instancePosePrototypeExponent(prototype);
  instancePoseFloatEnvelopeExponent(result.exponent,result.floatEnvelope);
  for(unsigned i:{3u,7u,11u}) result.projective|=bool(std::bit_cast<uint64_t>(prototype[i])&UINT64_C(0x7fffffffffffffff));
  return result;
}
State::Pose resolvePackedPose(const PackedSourceInfo& source,const State::PackedLocalBinding& binding) {
  if(binding.row>=source.count) throw std::out_of_range("Packed point row outside source");
  State::Pose pose;pose.prototype=binding.prototype;
  for(size_t i=0;i<3;++i) {
    pose.position[i]=source.positions[size_t(binding.row)*3+i];
    if(!source.scales.empty()) pose.scale[i]=source.scales[size_t(binding.row)*3+i];
  }
  pose.flags=source.orientations.empty()?0:State::Pose::HasOrientation;
  if(pose.flags) {
    const auto q=source.orientations[binding.row];pose.normalizedQuaternion={q.x,q.y,q.z,q.w};
  }
  if(!normalizeSealedInstancePose(pose))
    throw std::invalid_argument("Invalid packed point orientation reconstruction");
  return pose;
}
State::Transform resolvePackedLocal(const State::Transform& prototype,const PackedSourceInfo& source,
                                   const State::PackedLocalBinding& binding) {
  const auto pose=resolvePackedPose(source,binding);
  State::Transform result;
  if(!composeSealedInstancePose(prototype,pose,result))
    throw std::invalid_argument("Non-finite packed point local reconstruction");
  return result;
}
void validatePackedLocal(const State::Transform& prototype,const PackedPrototypeProperties& properties,
                         const PackedSourceInfo& source,const State::PackedLocalBinding& binding) {
  // Every finite authored quaternion normalizes to finite components in [-2,2]
  // under sealed RTE/gradual semantics. Common prototypes therefore need no
  // per-row normalization or matrix construction at publication.
  if(properties.floatEnvelope<2047) return;
  const auto pose=resolvePackedPose(source,binding);
  unsigned exponent;
  if(instancePoseLocalExponent(properties.exponent,pose,exponent)) return;
  State::Transform discarded;
  if(!composeSealedInstancePose(prototype,pose,discarded))
    throw std::invalid_argument("Non-finite packed point local transform");
}
PackedPoseLocals makePackedPoseLocals(std::span<const State::Transform> prototypes,
    std::span<const State::PackedPoseSource> sources,std::span<const State::PackedLocalBinding> bindings,
    uint64_t revision,bool raw) {
  if(prototypes.size()>=UINT32_MAX || sources.size()>=UINT32_MAX || bindings.size()>=UINT32_MAX)
    throw std::length_error("Packed point identity space exhausted");
  PackedPoseLocals result;
  result.raw=raw;
  result.layoutIdentity=std::make_shared<const uint8_t>(0);
  result.prototypes.assign(prototypes.begin(),prototypes.end());
  result.sources.assign(sources.begin(),sources.end());
  result.bindings.assign(bindings.begin(),bindings.end());
  result.properties.reserve(prototypes.size());
  for(const auto& prototype:prototypes) result.properties.push_back(packedPrototypeProperties(prototype));
  result.info.reserve(sources.size());
  for(auto& source:result.sources) result.info.push_back(describePackedSource(source));
  result.dependencies.resize(sources.size());result.prototypeIndices.resize(prototypes.size());
  result.facts.resize(sources.size());
  for(size_t i=0;i<bindings.size();++i) {
    const auto& binding=bindings[i];
    if(binding.source>=sources.size() || binding.prototype>=prototypes.size() ||
       binding.row>=result.info[binding.source].count)
      throw std::invalid_argument("Invalid packed point binding");
    auto& dependencies=result.dependencies[binding.source];
    dependencies.locals.push_back(uint32_t(i));append(dependencies.ranges,i);
    dependencies.rows.push_back(binding.row);dependencies.prototypes.push_back(binding.prototype);
    result.prototypeIndices[binding.prototype].push_back(uint32_t(i));
  }
  for(size_t i=0;i<sources.size();++i) {
    auto& dependency=result.dependencies[i];unique(dependency.rows);unique(dependency.prototypes);
    if(!raw) validatePackedFields(result.sources[i],result.info[i],dependency.rows,
                         State::PackedPositions|State::PackedScales|State::PackedOrientations,result.facts[i]);
  }
  if(!raw) for(const auto& binding:bindings)
    validatePackedLocal(prototypes[binding.prototype],result.properties[binding.prototype],
                        result.info[binding.source],binding);
  result.prototypeRevisions.assign(prototypes.size(),revision);
  result.sourceRevisions.assign(sources.size(),{revision,revision,revision});
  return result;
}
} // namespace ovr::detail
