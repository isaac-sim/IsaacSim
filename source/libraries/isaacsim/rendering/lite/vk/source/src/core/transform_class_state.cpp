// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/detail/transform_class_state.h>
#include <ovr/detail/draw_plan_state.h>
#include <ovr/detail/instance_pose_bounds.h>
#include "factor_arithmetic.h"
#include "wall_profile.h"
#include "parallel_ranges.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace ovr::detail {
namespace {
using Source=InstanceTransformSource;
using Range=Source::ParentRange;
using Policy=TransformClassState::PrecisionPolicy;
constexpr uint8_t transformMask=DrawInstanceReversed|DrawInstanceCollapsed|DrawInstanceTranslationDependent;
constexpr double infinity=std::numeric_limits<double>::infinity();
double up(double value) {return factor_arithmetic::nextUp(value);}
double addUp(double a,double b) {return a==0 && b==0?0:up(a+b);}
double mulUp(double a,double b) {return a==0 || b==0?0:up(a*b);}
struct Geometry {
  bool valid{true},seen{};
  double coordinates{},extent{infinity};
};
Geometry combine(Geometry a,const Geometry& b) {
  a.valid &= b.valid;a.seen |= b.seen;
  a.coordinates=std::max(a.coordinates,b.coordinates);a.extent=std::min(a.extent,b.extent);
  return a;
}
bool sameDraw(const Draw& a,const Draw& b) {
  return a.firstInstance==b.firstInstance && a.instanceCount==b.instanceCount &&
      a.indexCount==b.indexCount &&
      std::memcmp(a.boundsMin.data(),b.boundsMin.data(),sizeof(float)*a.boundsMin.size())==0 &&
      std::memcmp(a.boundsMax.data(),b.boundsMax.data(),sizeof(float)*a.boundsMax.size())==0;
}
uint64_t policyBits(double value) {
  const auto bits=std::bit_cast<uint64_t>(value);
  return (bits & UINT64_C(0x7fffffffffffffff))==0?0:bits;
}
bool validTolerance(double value) {
  const auto bits=policyBits(value);
  return !(bits >> 63) && (bits & UINT64_C(0x7ff0000000000000))!=UINT64_C(0x7ff0000000000000);
}
bool samePolicy(const Policy& a,const Policy& b) {
  // maxParticipants only limits scheduling; changing it cannot invalidate a proof.
  // Proof-cache comparisons must not raise denormal/invalid exceptions before
  // entering the protected arithmetic scopes, even for rejected input bounds.
  return a.arithmetic==b.arithmetic && a.diagnosticsOnly==b.diagnosticsOnly && a.maxLeaves==b.maxLeaves &&
      a.strictPositionPrecision==b.strictPositionPrecision &&
      policyBits(a.absolutePositionError)==policyBits(b.absolutePositionError) &&
      policyBits(a.relativePositionError)==policyBits(b.relativePositionError);
}
bool contains(std::span<const InstanceFactors::Range> ranges,size_t index) {
  const auto found=std::upper_bound(ranges.begin(),ranges.end(),index,
      [](size_t value,const auto& range){return value<range.first;});
  return found!=ranges.begin() && index-(found-1)->first<(found-1)->count;
}
TransformClassState::Certificate certificate(Range range,const FactorBounds& parent,
    const FactorBounds& locals,const Geometry& geometry,const Policy& policy) {
  TransformClassState::Certificate c;
  c.first=range.first;c.count=range.count;c.parent=range.parent;
  c.localCoordinateSum=geometry.coordinates;c.localExtent=geometry.extent;
  c.positionPrecisionChecked=policy.strictPositionPrecision;
  if (!c.positionPrecisionChecked)
    c.positionError=c.allowedError=std::numeric_limits<double>::quiet_NaN();
  const factor_arithmetic::Environment environment;
  if (!environment.ready || !factor_arithmetic::gradualDouble()) {
    if (c.positionPrecisionChecked) c.positionError=infinity;
    return c;
  }
  c.arithmetic=admitFactorProduct(parent,locals);
  if (!c.positionPrecisionChecked) {
    // Relax only the geometric fidelity policy. Unsupported construction,
    // non-finite/range failures and uncertain winding still cannot own GPU
    // worlds, and missing or malformed geometry retains its existing fallback.
    c.gpu=!policy.diagnosticsOnly && geometry.valid && geometry.seen &&
        c.arithmetic.finiteFloat && c.arithmetic.orientationSafe;
    return c;
  }
  // Strict composition must preserve the source before ordinary FP32 matrix
  // quantization. Final coefficient rounding is the existing representation
  // limit, not permission to accumulate factor-magnitude-sized geometric error.
  // Keep complete error bounds in arithmetic for winding and diagnostics.
  const bool strict = policy.arithmetic==FactorArithmetic::StrictRte;
  const double linear = strict ? c.arithmetic.linearAccumulationError : c.arithmetic.linearError;
  const double translation = strict ? c.arithmetic.translationAccumulationError : c.arithmetic.translationError;
  c.positionError=mulUp(2,addUp(mulUp(geometry.coordinates,linear),translation));
  if (!c.arithmetic.finiteFloat || !geometry.valid) c.positionError=infinity;
  const double inverse=mulUp(3,mulUp(parent.inverseNorm,locals.inverseNorm));
  const double size=geometry.seen && inverse>0 && std::isfinite(inverse)
      ? std::max(0.,factor_arithmetic::nextDown(geometry.extent/inverse)):0;
  // Round the permitted error down: policy admission must not gain precision
  // from rounding of its own bound comparison.
  const double relative=std::max(0.,factor_arithmetic::nextDown(policy.relativePositionError*size));
  c.allowedError=std::max(0.,factor_arithmetic::nextDown(policy.absolutePositionError+relative));
  c.gpu=!policy.diagnosticsOnly && geometry.valid && geometry.seen &&
      c.arithmetic.orientationSafe && std::isfinite(c.positionError) &&
      c.positionError<=c.allowedError;
  return c;
}
}
struct TransformClassState::Impl {
  struct Leaf {
    uint32_t first{},count{},group{};
    FactorBounds linear,bounds;
    InstancePoseTranslationState poseTranslation;
    Geometry geometry;
    Certificate certificate;
    bool dirty{},linearDirty{};
  };
  struct Group {
    uint32_t parent{};
    size_t firstRange{},rangeCount{},firstLeaf{},leafCount{},rows{};
    FactorBounds parentLinear,parentBounds,envelope;
    Geometry geometry;
    Certificate certificate;
    bool rootSafe{},leafCertificates{};
    int sign{};
  };
  RetainedRecords<uint8_t> classes;
  std::vector<int8_t> localSigns;
  std::vector<Range> sourceRanges,gpu;
  std::vector<Source::Range> covered;
  std::vector<std::pair<uint32_t,uint32_t>> parentRanges,localLeaves;
  std::vector<Group> groups;
  std::vector<Leaf> leaves;
  std::vector<uint32_t> orderedLeaves;
  std::vector<Draw> draws;
  std::vector<Certificate> certificates;
  std::vector<InstancePosePrototypeBounds> prototypeBounds;
  InstanceView::Version previous;
  Policy policy;
  Stats stats;
  ParallelRanges analysis;
  size_t capacityFallback{};
  bool ready{},arithmeticSafe{};

  auto group(uint32_t parent) {
    auto found=std::lower_bound(groups.begin(),groups.end(),parent,
        [](const auto& g,uint32_t id){return g.parent<id;});
    return found!=groups.end() && found->parent==parent?found:groups.end();
  }
  void flag(size_t index,uint8_t value) {if (classes.update(index,value)) ++stats.flagsChanged;}
  void exact(InstanceView instances,size_t first,size_t count) {
    const Instance material;
    for (size_t i=first;i<first+count;++i) {
      flag(i,drawInstanceClass(material,instances.transform(i),false,false)&transformMask);
      ++stats.cpuClassifications;
    }
  }
  void classifyLeaf(Leaf& leaf,int parentSign) {
    for (size_t i=leaf.first;i<size_t(leaf.first)+leaf.count;++i)
      flag(i,parentSign*localSigns[i]<0?DrawInstanceReversed:0);
    stats.factorClassifications+=leaf.count;
  }
  void analyzeParent(Group& group,const Source& source,bool linear) {
    const auto parents=source.factors()->parents();
    FactorTranslationBounds translation;
    if (linear) {
      const std::array<uint32_t,1> selected{group.parent};
      analyzeFactorSplitBatch(parents,selected,std::span(&group.parentLinear,1),
                             std::span(&translation,1),policy.arithmetic);
      ++stats.parentsLinearAnalyzed;
    } else translation=analyzeFactorTranslation(parents[group.parent],policy.arithmetic);
    group.parentBounds=combineLinearTranslationBounds(group.parentLinear,translation);
    ++stats.parentsAnalyzed;++stats.parentsTranslationAnalyzed;
  }
  void analyzePrototypes(const InstanceFactors& factors,
                         std::span<const InstanceFactors::Range> changed={},bool all=false,
                         std::span<const InstanceFactors::Range> linearChanges={}) {
    if (factors.localStorage()!=InstanceFactors::LocalStorage::Poses ||
        policy.arithmetic!=FactorArithmetic::StrictRte) {
      prototypeBounds.clear();
      return;
    }
    const auto prototypes=factors.prototypes();
    if (all) {
      prototypeBounds.resize(prototypes.size());
      for (size_t i=0;i<prototypes.size();++i) {
        prototypeBounds[i]=analyzeInstancePosePrototype(prototypes[i]);
        ++stats.prototypesAnalyzed;
      }
    } else {
      if (prototypeBounds.size()!=prototypes.size())
        throw std::logic_error("Pose prototype table changed without replacement");
      for (const auto range:changed)
        for (size_t i=range.first;i<range.first+range.count;++i) {
          if (contains(linearChanges,i)) prototypeBounds[i]=analyzeInstancePosePrototype(prototypes[i]);
          else prototypeBounds[i].translation=analyzeFactorTranslation(prototypes[i],FactorArithmetic::StrictRte);
          ++stats.prototypesAnalyzed;
        }
    }
  }
  size_t analyzePoseLeaf(Leaf& leaf,std::span<const uint32_t> mapping,
                        std::span<const InstanceFactors::Pose> poses,
                        std::span<const InstancePosePrototypeBounds> prototypes,size_t firstFactored,bool linear) {
    leaf.bounds={};
    leaf.bounds.count=leaf.count;leaf.bounds.mode=policy.arithmetic;
    if (linear) {
      leaf.linear={};leaf.poseTranslation={};
      std::fill_n(localSigns.begin()+leaf.first,leaf.count,int8_t(0));
    }
    if (policy.arithmetic!=FactorArithmetic::StrictRte) return leaf.count;
    std::array<uint32_t,leafSize> selected;
    for (size_t i=0;i<leaf.count;++i) selected[i]=mapping[leaf.first+i-firstFactored];
    InstancePoseBounds result;
    const auto rows=std::span(selected.data(),leaf.count);
    const bool valid=linear
        ?analyzeInstancePoseGroupSplit(poses,rows,prototypes,leaf.linear,leaf.poseTranslation,result,
                                      std::span(localSigns.data()+leaf.first,leaf.count))
        :analyzeInstancePoseTranslationGroup(poses,rows,prototypes,leaf.linear,leaf.poseTranslation,result);
    if (!valid)
      throw std::logic_error("Pose classification binding outside retained source");
    // A failed typed construction proof cannot be replaced by a certificate of
    // a separately constructed CPU matrix: the GPU pose kernel would still
    // consume the unsupported typed inputs. Keep this leaf on ordinary CPU
    // classification/upload until its actual typed source recovers.
    if (result.constructionSafe) leaf.bounds=result.local;
    return leaf.count;
  }
  size_t analyzeLeaf(Leaf& leaf,std::span<const uint32_t> mapping,
                     std::span<const InstanceFactors::Transform> locals,size_t firstFactored,bool linear) {
    if (linear) leaf.linear={};
    std::array<uint32_t,leafSize> selected, references;
    std::array<FactorBounds,leafSize> bounds;
    std::array<FactorTranslationBounds,leafSize> translations;
    size_t used=0;
    for (size_t i=leaf.first;i<size_t(leaf.first)+leaf.count;++i) {
      const auto local=mapping[i-firstFactored];
      const auto found=std::find(selected.begin(),selected.begin()+used,local);
      references[i-leaf.first]=uint32_t(found-selected.begin());
      if (found==selected.begin()+used) selected[used++]=local;
    }
    // Qualification owns the FP scope only for proof arithmetic. Subsequent
    // exact fallback reads still run in the caller's original environment.
    if (linear) {
      analyzeFactorSplitBatch(locals,std::span(selected.data(),used),std::span(bounds.data(),used),
                              std::span(translations.data(),used),policy.arithmetic);
    } else analyzeFactorTranslationBatch(locals,std::span(selected.data(),used),
                                          std::span(translations.data(),used),policy.arithmetic);
    FactorTranslationBounds translation;
    for (size_t i=leaf.first;i<size_t(leaf.first)+leaf.count;++i) {
      const auto reference=references[i-leaf.first];
      if (linear) {
        const auto& value=bounds[reference];
        localSigns[i]=int8_t(value.orientation);
        leaf.linear=combineFactorBounds(leaf.linear,value);
      }
      translation=combineFactorTranslationBounds(translation,translations[reference]);
    }
    leaf.bounds=combineLinearTranslationBounds(leaf.linear,translation);
    return used;
  }
  void analyzeLeaves(const Source& source,std::span<const uint32_t> selected,bool all=false) {
    const size_t count=all?leaves.size():selected.size();
    if (!count) return;
    // Synchronizing accessors are called only on the owner before dispatch.
    const auto mapping=source.localIndices();const auto factors=source.factors();
    const auto locals=factors->locals();const auto firstFactored=source.firstFactoredSlot();
    const bool typed=factors->localStorage()==InstanceFactors::LocalStorage::Poses;
    const auto poses=factors->poses();
    const auto prototypes=std::span<const InstancePosePrototypeBounds>(prototypeBounds);
    struct alignas(64) Counts {size_t leaves{},linear{},translation{};};
    std::array<Counts,4> counts{};
    // Workers only read published factor tables and write disjoint leaves and
    // localSigns slots. Group envelopes, classes and diagnostics merge below
    // on the caller, in the original order. Unsupported caller FP modes must
    // not acquire certificates from workers with a different environment.
    const unsigned maximum=count>=128 && factor_arithmetic::qualified()?policy.maxParticipants:1;
    auto run=[&] {return analysis.run(count,16,maximum,[&](size_t first,size_t end,unsigned worker) {
      auto& completed=counts[worker];
      for (size_t i=first;i<end;++i) {
        auto& leaf=leaves[all?i:selected[i]];leaf.dirty=false;
        const bool linear=all || leaf.linearDirty;
        const size_t used=typed ? analyzePoseLeaf(leaf,mapping,poses,prototypes,firstFactored,linear) :
            analyzeLeaf(leaf,mapping,locals,firstFactored,linear);
        ++completed.leaves;completed.linear+=linear?used:0;completed.translation+=used;
      }
    });};
    unsigned participants{};
    if (typed) {
      // Published poses retain RTE/gradual source construction semantics.
      // Only proof work runs in this scope; all source accessors were captured
      // above and any exact world fallback runs later in the caller's mode.
      const factor_arithmetic::Environment environment;
      participants=run();
    } else participants=run();
    stats.analysisParticipants=std::max(stats.analysisParticipants,participants);
    for (const auto& completed:counts) {
      stats.leafRebuilds+=completed.leaves;stats.localsLinearAnalyzed+=completed.linear;
      stats.localsAnalyzed+=completed.translation;stats.localsTranslationAnalyzed+=completed.translation;
    }
  }
  void recover(Group& g) {
    g.envelope={};
    for (size_t i=g.firstLeaf;i<g.firstLeaf+g.leafCount;++i)
      g.envelope=combineFactorBounds(g.envelope,leaves[i].bounds);
    ++stats.envelopeRecoveries;
  }
  void geometry(std::span<const Draw> input,size_t count) {
    const factor_arithmetic::Environment environment;
    const bool arithmeticSafe=environment.ready && factor_arithmetic::gradualDouble();
    for (auto& leaf:leaves) leaf.geometry={};
    for (const auto& draw:input) {
      if (draw.firstInstance>count || draw.instanceCount>count-draw.firstInstance)
        throw std::invalid_argument("Transform classification draw outside instances");
      if (!draw.indexCount || !draw.instanceCount) continue;
      Geometry bounds;bounds.seen=true;bounds.extent=0;bounds.valid=arithmeticSafe;
      for (size_t c=0;arithmeticSafe && c<3;++c) {
        const double lo=draw.boundsMin[c],hi=draw.boundsMax[c];
        bounds.valid &= std::isfinite(lo) && std::isfinite(hi) && lo<=hi;
        bounds.coordinates=addUp(bounds.coordinates,std::max(std::abs(lo),std::abs(hi)));
        bounds.extent=std::max(bounds.extent,std::max(0.,factor_arithmetic::nextDown(hi-lo)));
      }
      auto at=std::lower_bound(orderedLeaves.begin(),orderedLeaves.end(),draw.firstInstance,
          [&](uint32_t i,uint32_t first){return uint64_t(leaves[i].first)+leaves[i].count<=first;});
      const size_t end=size_t(draw.firstInstance)+draw.instanceCount;
      for (;at!=orderedLeaves.end() && leaves[*at].first<end;++at)
        leaves[*at].geometry=combine(leaves[*at].geometry,bounds);
    }
    for (auto& g:groups) {
      g.geometry={};
      for (size_t i=g.firstLeaf;i<g.firstLeaf+g.leafCount;++i)
        g.geometry=combine(g.geometry,leaves[i].geometry);
    }
    draws.assign(input.begin(),input.end());
  }
  void layout(const Source& source) {
    groups.clear();leaves.clear();covered.clear();parentRanges.clear();localLeaves.clear();
    orderedLeaves.clear();capacityFallback=0;
    analyzePrototypes(*source.factors(),{},true);
    sourceRanges.assign(source.parentRanges().begin(),source.parentRanges().end());
    localSigns.assign(source.size(),0);
    parentRanges.reserve(sourceRanges.size());
    for (size_t i=0;i<sourceRanges.size();++i) parentRanges.emplace_back(sourceRanges[i].parent,uint32_t(i));
    std::sort(parentRanges.begin(),parentRanges.end());
    for (size_t first=0;first<parentRanges.size();) {
      size_t end=first+1,needed=0,rows=0;
      while (end<parentRanges.size() && parentRanges[end].first==parentRanges[first].first) ++end;
      for (size_t i=first;i<end;++i) {
        const auto r=sourceRanges[parentRanges[i].second];
        needed+=(size_t(r.count)+leafSize-1)/leafSize;rows+=r.count;
      }
      if (needed<=policy.maxLeaves-leaves.size()) {
        Group g;g.parent=parentRanges[first].first;g.firstRange=first;g.rangeCount=end-first;
        g.firstLeaf=leaves.size();g.leafCount=needed;g.rows=rows;
        analyzeParent(g,source,true);
        for (size_t i=first;i<end;++i) {
          const auto r=sourceRanges[parentRanges[i].second];covered.push_back({r.first,r.count});
          for (size_t offset=0;offset<r.count;offset+=leafSize) {
            Leaf leaf;leaf.first=r.first+uint32_t(offset);leaf.count=uint32_t(std::min(leafSize,size_t(r.count)-offset));
            leaf.group=uint32_t(groups.size());
            leaves.push_back(std::move(leaf));
          }
        }
        groups.push_back(std::move(g));
      } else capacityFallback+=rows;
      first=end;
    }
    analyzeLeaves(source,{},true);
    for (auto& g:groups)
      for (size_t i=g.firstLeaf;i<g.firstLeaf+g.leafCount;++i)
        g.envelope=combineFactorBounds(g.envelope,leaves[i].bounds);
    std::sort(covered.begin(),covered.end(),[](auto a,auto b){return a.first<b.first;});
    size_t n=0;
    for (auto r:covered)
      if (n && covered[n-1].first+covered[n-1].count==r.first) covered[n-1].count+=r.count;
      else covered[n++]=r;
    covered.resize(n);
    const auto mapping=source.localIndices();
    size_t references=0;for (const auto& g:groups) references+=g.rows;
    localLeaves.reserve(references);orderedLeaves.reserve(leaves.size());
    for (size_t i=0;i<leaves.size();++i) {
      orderedLeaves.push_back(uint32_t(i));
      const auto& leaf=leaves[i];
      for (size_t slot=leaf.first;slot<size_t(leaf.first)+leaf.count;++slot)
        localLeaves.emplace_back(mapping[slot-source.firstFactoredSlot()],uint32_t(i));
    }
    std::sort(orderedLeaves.begin(),orderedLeaves.end(),[&](auto a,auto b){return leaves[a].first<leaves[b].first;});
    std::sort(localLeaves.begin(),localLeaves.end());localLeaves.erase(std::unique(localLeaves.begin(),localLeaves.end()),localLeaves.end());
  }
  void uncovered(InstanceView instances,std::span<const Source::Range> changed,size_t first) {
    for (auto r:changed) {
      size_t at=std::max(first,r.first),end=r.first+r.count;
      auto cover=std::lower_bound(covered.begin(),covered.end(),at,
          [](auto x,size_t i){return x.first+x.count<=i;});
      for (;cover!=covered.end() && cover->first<end;++cover) {
        if (at<cover->first) exact(instances,at,std::min(end,cover->first)-at);
        at=std::max(at,cover->first+cover->count);
      }
      if (at<end) exact(instances,at,end-at);
    }
  }
  void evaluate(Group& g,InstanceView instances,bool refreshClasses,bool force,
                std::span<const uint32_t> dirtyLeaves) {
    auto root=certificate({0,uint32_t(g.rows),g.parent},g.parentBounds,g.envelope,g.geometry,policy);
    const bool localDirty=!dirtyLeaves.empty();
    if (localDirty && (!root.arithmetic.orientationSafe || (!policy.diagnosticsOnly && !root.gpu))) {
      recover(g);root=certificate({0,uint32_t(g.rows),g.parent},g.parentBounds,g.envelope,g.geometry,policy);
    }
    const bool safe=root.arithmetic.orientationSafe;
    const int sign=g.parentBounds.orientation;
    if (refreshClasses && safe) {
      if (force || !g.rootSafe || sign!=g.sign)
        for (size_t i=g.firstLeaf;i<g.firstLeaf+g.leafCount;++i) classifyLeaf(leaves[i],sign);
      else for (auto i:dirtyLeaves) if (leaves[i].linearDirty) classifyLeaf(leaves[i],sign);
    }
    const bool leafCertificates=!safe || (!policy.diagnosticsOnly && !root.gpu);
    if (leafCertificates)
      for (size_t i=g.firstLeaf;i<g.firstLeaf+g.leafCount;++i) {
        auto& leaf=leaves[i];
        const bool wasSafe=g.rootSafe || (g.leafCertificates && leaf.certificate.arithmetic.orientationSafe);
        leaf.certificate=certificate({leaf.first,leaf.count,g.parent},g.parentBounds,leaf.bounds,leaf.geometry,policy);
        if (refreshClasses && !safe) {
          if (leaf.certificate.arithmetic.orientationSafe) {
            if (force || !wasSafe || sign!=g.sign || leaf.linearDirty) classifyLeaf(leaf,sign);
          }
          else exact(instances,leaf.first,leaf.count);
        }
      }
    g.certificate=root;g.rootSafe=safe;g.sign=sign;g.leafCertificates=leafCertificates;
    for (auto i:dirtyLeaves) leaves[i].linearDirty=false;
  }
  void outputs(size_t count) {
    gpu.clear();certificates.clear();
    stats.cachedLeaves=leaves.size();stats.capacityFallbackInstances=capacityFallback;
    auto append=[&](Certificate c) {
      stats.certifiedInstances+=c.arithmetic.orientationSafe?c.count:0;
      if (c.positionPrecisionChecked)
        stats.maximumPositionError=std::max(stats.maximumPositionError,c.positionError);
      if (c.gpu) {gpu.push_back({c.first,c.count,c.parent});stats.gpuInstances+=c.count;}
      certificates.push_back(c);
    };
    for (const auto& g:groups) {
      if (g.leafCertificates) {
        for (size_t i=g.firstLeaf;i<g.firstLeaf+g.leafCount;++i) append(leaves[i].certificate);
      } else for (size_t i=g.firstRange;i<g.firstRange+g.rangeCount;++i) {
        auto c=g.certificate;const auto r=sourceRanges[parentRanges[i].second];
        c.first=r.first;c.count=r.count;append(c);
      }
    }
    std::sort(gpu.begin(),gpu.end(),[](auto a,auto b){return a.first<b.first;});
    size_t n=0;
    for (auto r:gpu)
      if (n && gpu[n-1].parent==r.parent && uint64_t(gpu[n-1].first)+gpu[n-1].count==r.first) gpu[n-1].count+=r.count;
      else gpu[n++]=r;
    gpu.resize(n);
    stats.storageBytes=count*sizeof(uint8_t)+localSigns.capacity()+leaves.capacity()*sizeof(Leaf)+
        groups.capacity()*sizeof(Group)+localLeaves.capacity()*sizeof(localLeaves[0])+
        parentRanges.capacity()*sizeof(parentRanges[0])+orderedLeaves.capacity()*sizeof(uint32_t)+
        covered.capacity()*sizeof(Source::Range)+sourceRanges.capacity()*sizeof(Range)+
        gpu.capacity()*sizeof(Range)+certificates.capacity()*sizeof(Certificate)+draws.capacity()*sizeof(Draw);
    stats.storageBytes+=prototypeBounds.capacity()*sizeof(InstancePosePrototypeBounds);
  }
};
TransformClassState::TransformClassState():impl_(std::make_unique<Impl>()) {}
TransformClassState::~TransformClassState() = default;
void TransformClassState::prepare(InstanceView instances,std::span<const Draw> draws,const PrecisionPolicy& policy) {
  WallProfile profile("transform-class-prepare",instances.version().source.factors.revision);
  auto& p=*impl_;const bool wasReady=p.ready;p.ready=false;p.stats={};p.gpu.clear();p.certificates.clear();
  if (!validTolerance(policy.absolutePositionError) || !validTolerance(policy.relativePositionError) ||
      !policy.maxParticipants)
    throw std::invalid_argument("Invalid transform precision policy");
  const auto current=instances.version();const auto* source=instances.transformSource();
  // A certificate produced before a host FP-mode change cannot authorize a
  // later frame. Unsafe modes use the ordinary classifier in that caller mode;
  // returning to gradual arithmetic rebuilds any previously rejected bounds.
  const bool arithmeticSafe=factor_arithmetic::qualified();
  const size_t before=source?source->resolvedWorlds():0;
  const bool resized=p.classes.size()!=instances.size();
  if (resized) p.classes.replace(std::vector<uint8_t>(instances.size()));
  const bool policyChanged=!samePolicy(policy,p.policy);
  const bool geometryChanged=draws.size()!=p.draws.size() || !std::equal(draws.begin(),draws.end(),p.draws.begin(),sameDraw);
  const size_t oldBudget=p.policy.maxLeaves;
  const auto oldArithmetic=p.policy.arithmetic;p.policy=policy;
  profile.mark("setup");
  // Authored rows have exact lazy CPU worlds but no certificate for this legacy
  // matrix/normalized-pose pipeline. Validate raw sources at this CPU consumer
  // boundary, then classify changed worlds without a dense pose proof mirror.
  const bool packed=source && source->factors() &&
      (source->factors()->localStorage()==InstanceFactors::LocalStorage::AuthoredRows ||
       source->factors()->localStorage()==InstanceFactors::LocalStorage::RawAuthoredRows);
  if(packed) source->factors()->validateAuthoredSources();
  if (!source || !source->factors() || packed) {
    p.groups.clear();p.leaves.clear();p.covered.clear();p.prototypeBounds.clear();p.capacityFallback=0;
    std::vector<InstanceView::Range> changed;
    if (!wasReady || resized || !instances.changesSince(p.previous,changed,instanceTransformBytes)) {
      if (!instances.empty()) changed={{0,instances.size()}};
    }
    for (auto r:changed) p.exact(instances,r.first,r.count);
    p.draws.assign(draws.begin(),draws.end());
  } else {
    InstanceFactors::Changes changed;
    const bool rebuild=!wasReady || resized || !p.previous.sourced || oldBudget!=policy.maxLeaves ||
        oldArithmetic!=policy.arithmetic ||
        arithmeticSafe!=p.arithmeticSafe ||
        p.previous.source.owner!=current.source.owner || p.previous.source.mapping!=current.source.mapping ||
        !source->factors()->changesSince(p.previous.source.factors,changed);
    if (rebuild) {
      p.layout(*source);p.geometry(draws,instances.size());
      profile.mark("layout-and-geometry");
      p.exact(instances,0,source->firstFactoredSlot());
      const std::array<Source::Range,1> all{{{source->firstFactoredSlot(),source->size()-source->firstFactoredSlot()}}};
      p.uncovered(instances,all,source->firstFactoredSlot());
      for (auto& g:p.groups) p.evaluate(g,instances,true,true,{});
      profile.mark("initial-classification");
    } else {
      if (geometryChanged) p.geometry(draws,instances.size());
      std::vector<uint32_t> dirtyGroups,dirtyLeaves;
      p.analyzePrototypes(*source->factors(),changed.prototypes,false,changed.nonTranslationPrototypes);
      for (auto r:changed.parents) {
        auto at=std::lower_bound(p.parentRanges.begin(),p.parentRanges.end(),r.first,
            [](auto entry,size_t id){return entry.first<id;});
        uint32_t prior=UINT32_MAX;
        for (;at!=p.parentRanges.end() && at->first<r.first+r.count;++at) {
          auto g=p.group(at->first);
          if (g!=p.groups.end() && prior!=at->first) {
            p.analyzeParent(*g,*source,contains(changed.nonTranslationParents,g->parent));
            dirtyGroups.push_back(uint32_t(g-p.groups.begin()));
          }
          prior=at->first;
        }
      }
      for (auto r:changed.locals) {
        auto at=std::lower_bound(p.localLeaves.begin(),p.localLeaves.end(),r.first,
            [](auto entry,size_t id){return entry.first<id;});
        for (;at!=p.localLeaves.end() && at->first<r.first+r.count;++at) {
          auto& leaf=p.leaves[at->second];
          leaf.linearDirty |= contains(changed.nonTranslationLocals,at->first);
          if (!leaf.dirty) {leaf.dirty=true;dirtyLeaves.push_back(at->second);}
        }
      }
      // A prototype edit changes every pose that references it, including
      // shared/permuted local slots. The owner retains this reverse index;
      // expand only into bounded classification leaves, never CPU matrices.
      for (auto range:changed.prototypes)
        for (size_t prototype=range.first;prototype<range.first+range.count;++prototype)
          for (uint32_t local:source->factors()->prototypeLocalIndices(prototype)) {
            auto at=std::lower_bound(p.localLeaves.begin(),p.localLeaves.end(),local,
                [](auto entry,size_t id){return entry.first<id;});
            for (;at!=p.localLeaves.end() && at->first==local;++at) {
              auto& leaf=p.leaves[at->second];
              leaf.linearDirty |= contains(changed.nonTranslationPrototypes,prototype);
              if (!leaf.dirty) {leaf.dirty=true;dirtyLeaves.push_back(at->second);}
            }
          }
      std::sort(dirtyLeaves.begin(),dirtyLeaves.end());
      profile.mark("dirty-discovery");
      p.analyzeLeaves(*source,dirtyLeaves);
      for (auto i:dirtyLeaves) {
        auto& leaf=p.leaves[i];
        auto& g=p.groups[leaf.group];g.envelope=combineFactorBounds(g.envelope,leaf.bounds);dirtyGroups.push_back(leaf.group);
      }
      profile.mark("leaf-analysis");
      if (p.capacityFallback && (!changed.parents.empty() || !changed.locals.empty() || !changed.prototypes.empty())) {
        std::vector<Source::Range> ranges;
        if (!source->changesSince(p.previous.source,ranges))
          throw std::logic_error("Inconsistent factor classification history");
        p.uncovered(instances,ranges,source->firstFactoredSlot());
      }
      std::vector<Source::Range> ordinary;
      if (!source->ordinary().changesSince(p.previous.source.ordinary,ordinary))
        ordinary={{0,source->firstFactoredSlot()}};
      for (auto r:ordinary) p.exact(instances,r.first,r.count);
      profile.mark("ordinary-and-fallback");
      std::sort(dirtyGroups.begin(),dirtyGroups.end());dirtyGroups.erase(std::unique(dirtyGroups.begin(),dirtyGroups.end()),dirtyGroups.end());
      for (size_t i=0;i<p.groups.size();++i) {
        const bool changedGroup=std::binary_search(dirtyGroups.begin(),dirtyGroups.end(),uint32_t(i));
        if (!changedGroup && !policyChanged && !geometryChanged) continue;
        auto& g=p.groups[i];
        auto begin=std::lower_bound(dirtyLeaves.begin(),dirtyLeaves.end(),g.firstLeaf);
        auto end=std::lower_bound(begin,dirtyLeaves.end(),g.firstLeaf+g.leafCount);
        p.evaluate(g,instances,changedGroup,false,std::span<const uint32_t>(begin,end));
      }
      profile.mark("certificate-and-classification");
    }
  }
  p.outputs(instances.size());p.stats.worldsResolved=source?source->resolvedWorlds()-before:0;
  profile.mark("outputs");
  p.previous=current;p.arithmeticSafe=arithmeticSafe;p.ready=true;
}
const RetainedRecords<uint8_t>& TransformClassState::classes() const {
  if (!impl_->ready) throw std::logic_error("Unprepared transform classes");
  return impl_->classes;
}
std::span<const Source::ParentRange> TransformClassState::gpuRanges() const {
  return impl_->ready?std::span<const Source::ParentRange>(impl_->gpu):std::span<const Source::ParentRange>{};
}
std::span<const TransformClassState::Certificate> TransformClassState::certificates() const {
  return impl_->ready?std::span<const Certificate>(impl_->certificates):std::span<const Certificate>{};
}
auto TransformClassState::stats() const -> Stats {return impl_->stats;}
} // namespace ovr::detail
