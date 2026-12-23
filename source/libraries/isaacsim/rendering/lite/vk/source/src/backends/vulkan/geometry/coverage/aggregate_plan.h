// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "source_plan.h"
#include "geometry_residency.h"
#include "hierarchy_work.h"
#include <map>

namespace ovr::detail {
// Joins retained material groups with asynchronously published source trees.
// Geometry/index storage is shared, but every material group has its own node
// and view namespace. Camera and transform changes do not touch these records.
class CoverageAggregatePlan {
public:
  struct Limits { uint32_t nodes{65536}, directions{386}; };
  struct Statistics { size_t prototypes{}, candidates{}, nodes{}, requests{}; };
  explicit CoverageAggregatePlan(Limits);
  // Publication happens before ordinary frame preparation. A geometry reset
  // creates a fresh namespace. Exceptions leave this plan unusable until the
  // next successful prepare; already uploaded frame snapshots remain owned.
  void prepare(const CoverageSourcePlan &, CoverageGeometryResidency &);
  bool ready() const { return ready_; }
  const auto& candidates() const { return candidates_; }
  const auto& nodes() const { return nodes_; }
  const auto& prototypes() const { return prototypes_; }
  const auto& ranges() const { return ranges_; }
  const GeometryAllocation& indices() const { return indices_; }
  std::shared_ptr<const void> identity() const { return identity_; }
  Statistics statistics() const { return statistics_; }
  size_t activeNodes() const { return activeNodes_; }
  // Conservative maximum cut size, maintained only when candidate roots change.
  // Camera/transform-only frames neither walk instances nor inspect geometry.
  uint64_t cutBound() const { return cutBound_; }
private:
  using Prototype = CoverageCapture::Prototype;
  struct Entry {
    uint32_t first{UINT32_MAX}, count{};
    Prototype material{};
    std::shared_ptr<const CoverageGeometryResidency::Published> geometry;
  };
  void reset(uint64_t generation);
  void initialize();
  uint32_t allocate(uint32_t count);
  void release(Entry &);
  bool update(uint32_t,const Prototype&,CoverageGeometryResidency&);
  void candidate(uint32_t,const CoverageSourcePlan&);
  Limits limits_;
  Statistics statistics_{};
  bool ready_{};
  const CoverageGeometryResidency* geometryOwner_{};
  uint64_t generation_{}, geometryRevision_{};
  uint32_t stamp_{};
  size_t activeNodes_{};
  uint64_t cutBound_{};
  std::vector<uint32_t> candidateCutBounds_;
  std::shared_ptr<const void> identity_;
  GeometryAllocation indices_;
  std::map<uint32_t,uint32_t> free_;
  std::vector<Entry> entries_;
  std::vector<uint32_t> changedRoots_;
  std::vector<RetainedRecords<Prototype>::Range> changedPrototypes_;
  std::vector<RetainedRecords<CoverageViewRequests::Candidate>::Range> changedCandidates_;
  RetainedRecords<Prototype>::Version sourcePrototypes_{};
  RetainedRecords<CoverageViewRequests::Candidate>::Version sourceCandidates_{};
  RetainedRecords<geometry::HierarchyNode> nodes_;
  RetainedRecords<Prototype> prototypes_;
  RetainedRecords<CoverageMomentTable::Range> ranges_;
  RetainedRecords<CoverageHierarchyWork::Candidate> candidates_;
};
} // namespace ovr::detail
