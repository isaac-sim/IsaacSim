// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "aggregate_plan.h"
#include <algorithm>

namespace ovr::detail {
CoverageAggregatePlan::CoverageAggregatePlan(Limits limits) : limits_(limits) {
  if (!limits.nodes || limits.nodes>(1u<<20) || limits.directions<5 || limits.directions>4096)
    throw std::invalid_argument("Invalid aggregate scene namespace limits");
}
void CoverageAggregatePlan::reset(uint64_t generation) {
  ready_=false;generation_=generation;geometryRevision_=0;stamp_=0;activeNodes_=0;
  identity_=std::make_shared<const uint64_t>(generation);
  indices_={};free_.clear();entries_.clear();sourcePrototypes_={};sourceCandidates_={};
  nodes_.replace({});prototypes_.replace({});ranges_.replace({});candidates_.replace({});
  candidateCutBounds_.clear();cutBound_=0;
}
void CoverageAggregatePlan::initialize() {
  if (!nodes_.empty()) return;
  // Fixed, explicitly bounded node IDs keep sparse residency stable while
  // additional source ranges arrive. Unused nodes cannot be requested.
  nodes_.replace(std::vector<geometry::HierarchyNode>(limits_.nodes));
  prototypes_.replace(std::vector<Prototype>(limits_.nodes));
  ranges_.replace(std::vector<CoverageMomentTable::Range>(limits_.nodes));
  free_.emplace(0,limits_.nodes);
}
uint32_t CoverageAggregatePlan::allocate(uint32_t count) {
  initialize();
  for (auto it=free_.begin();it!=free_.end();++it) if (it->second>=count) {
    const auto first=it->first,remaining=it->second-count;
    if (remaining) free_.emplace(first+count,remaining);
    free_.erase(it);activeNodes_+=count;return first;
  }
  return UINT32_MAX;
}
void CoverageAggregatePlan::release(Entry& entry) {
  if (!entry.count) {entry={};return;}
  uint32_t first=entry.first,count=entry.count;
  for (uint32_t n=0;n<entry.count;++n) {
    prototypes_.update(entry.first+n,{});ranges_.update(entry.first+n,{});
  }
  activeNodes_-=count;
  auto after=free_.lower_bound(first);
  if (after!=free_.begin()) {
    const auto before=std::prev(after);
    if (before->first+before->second==first) {
      first=before->first;count+=before->second;free_.erase(before);
    }
  }
  if (after!=free_.end() && first+count==after->first) {count+=after->second;free_.erase(after);}
  free_.emplace(first,count);entry={};
}
bool CoverageAggregatePlan::update(uint32_t id,const Prototype& material,CoverageGeometryResidency& geometry) {
  ++statistics_.prototypes;
  auto& entry=entries_[id];const uint32_t oldRoot=entry.first,oldCount=entry.count;
  if (!material.revision[2]) {release(entry);return entry.first!=oldRoot||entry.count!=oldCount;}
  Draw draw;draw.firstIndex=material.draw[0];draw.indexCount=material.draw[1];draw.instanceCount=1;
  const auto publication=geometry.find(CoverageGeometryResidency::key(draw));
  if (entry.geometry!=publication) release(entry);
  if (!publication) {entry.material=material;return entry.first!=oldRoot||entry.count!=oldCount;}
  const bool newTree=!entry.geometry;
  if (newTree) {
    if (publication->nodes.size()>limits_.nodes) return entry.first!=oldRoot||entry.count!=oldCount;
    const auto root=allocate(uint32_t(publication->nodes.size()));
    if (root==UINT32_MAX) {entry.material=material;return entry.first!=oldRoot||entry.count!=oldCount;}
    entry.first=root;entry.count=uint32_t(publication->nodes.size());entry.geometry=publication;
    if (indices_.owner && (indices_.buffer.buffer!=publication->indices.buffer.buffer ||
                          indices_.buffer.offset!=publication->indices.buffer.offset))
      throw std::logic_error("Aggregate trees refer to different index arenas");
    indices_=publication->indices;
    for (uint32_t n=0;n<entry.count;++n) {
      auto node=publication->nodes[n];node.range[2]+=root;
      nodes_.update(root+n,node);
    }
  }
  const bool content=newTree || entry.material.revision!=material.revision ||
      entry.material.draw[3]!=material.draw[3];
  const bool representative=entry.material.draw[2]!=material.draw[2];
  if (content || representative) {
    uint32_t revision=0;
    if (content) {
      if (stamp_==UINT32_MAX) throw std::overflow_error("Aggregate node revision exhausted");
      revision=++stamp_;
    }
    for (uint32_t n=0;n<entry.count;++n) {
      const auto at=entry.first+n;const auto& node=nodes_[at];
      auto p=prototypes_[at];p.minimum=node.lower;p.maximum=node.upper;
      p.draw={node.range[0],node.range[1],material.draw[2],material.draw[3]};
      if (content) {
        // A fresh stamp also protects a recycled node address previously used
        // by a different material group with coincident source revisions.
        p.revision={revision,material.revision[1],1,0};
        ranges_.update(at,{revision,material.revision[1],0,limits_.directions});
      }
      prototypes_.update(at,p);++statistics_.nodes;
    }
  }
  entry.material=material;
  return entry.first!=oldRoot||entry.count!=oldCount;
}
void CoverageAggregatePlan::candidate(uint32_t id,const CoverageSourcePlan& source) {
  const auto& input=source.candidates()[id];
  uint32_t bound=0;
  CoverageHierarchyWork::Candidate next{input.instance,UINT32_MAX,input.priority,CoverageHierarchyWork::Bypass};
  if (input.enabled && input.prototype<entries_.size() && entries_[input.prototype].count) {
    next.root=entries_[input.prototype].first;next.enabled=CoverageHierarchyWork::Enabled;
    // Every cut is an antichain of this tree, so its node count is a safe
    // upper bound even before any directional records become resident.
    bound=entries_[input.prototype].count;
  }
  cutBound_=cutBound_-candidateCutBounds_[id]+bound;candidateCutBounds_[id]=bound;
  candidates_.update(id,next);++statistics_.candidates;
}
void CoverageAggregatePlan::prepare(const CoverageSourcePlan& source,CoverageGeometryResidency& geometry) {
  statistics_={};
  if (!source.ready()) throw std::invalid_argument("Aggregate scene needs a prepared material plan");
  try {
    if (!ready_ || geometryOwner_!=&geometry || generation_!=geometry.generation()) reset(geometry.generation());
    geometryOwner_=&geometry;
    const auto& materials=source.prototypes();const auto& candidates=source.candidates();
    const bool changedGeometry=geometryRevision_!=geometry.revision();
    if (sourcePrototypes_==materials.version() && sourceCandidates_==candidates.version() && !changedGeometry) return;
    ready_=false;changedRoots_.clear();
    // Ordinary edits retain the slot high-water mark; recovery or a material
    // model replacement can shrink it. Reclaim those old trees as well.
    for (size_t i=materials.size();i<entries_.size();++i) release(entries_[i]);
    entries_.resize(materials.size());
    if (!materials.changesSince(sourcePrototypes_,changedPrototypes_))
      changedPrototypes_={{0,materials.size()}};
    // Release retired namespaces before admitting new ones so a full budget
    // can immediately reuse a deleted group's storage.
    for (auto range:changedPrototypes_) for (size_t i=range.first;i<range.first+range.count;++i)
      if (!materials[i].revision[2] && update(uint32_t(i),materials[i],geometry))changedRoots_.push_back(uint32_t(i));
    for (auto range:changedPrototypes_) for (size_t i=range.first;i<range.first+range.count;++i) {
      if (!materials[i].revision[2]) continue;
      Draw draw;draw.firstIndex=materials[i].draw[0];draw.indexCount=materials[i].draw[1];draw.instanceCount=0;
      source.forEachCandidate(uint32_t(i),[&](uint32_t){++draw.instanceCount;});
      geometry.request(draw);++statistics_.requests;
      if (update(uint32_t(i),materials[i],geometry))changedRoots_.push_back(uint32_t(i));
    }
    // Publication and freed capacity can unblock groups without a material edit.
    // This loops over groups, never placements or world transforms.
    if (changedGeometry || !changedPrototypes_.empty())
      for (uint32_t i=0;i<entries_.size();++i) if (!entries_[i].count && materials[i].revision[2])
        if (update(i,materials[i],geometry))changedRoots_.push_back(i);
    const bool replace=candidates_.size()!=candidates.size();
    if (replace) {
      candidates_.replace(std::vector<CoverageHierarchyWork::Candidate>(candidates.size(),
          {0,UINT32_MAX,0,CoverageHierarchyWork::Bypass}));
      candidateCutBounds_.assign(candidates.size(),0);cutBound_=0;
    }
    if (replace || !candidates.changesSince(sourceCandidates_,changedCandidates_))
      changedCandidates_={{0,candidates.size()}};
    for (auto range:changedCandidates_) for (size_t i=range.first;i<range.first+range.count;++i)candidate(uint32_t(i),source);
    if (!replace) for (auto id:changedRoots_)
      source.forEachCandidate(id,[&](uint32_t i){candidate(i,source);});
    sourceCandidates_=candidates.version();sourcePrototypes_=materials.version();geometryRevision_=geometry.revision();ready_=true;
  } catch (...) {ready_=false;throw;}
}
} // namespace ovr::detail
