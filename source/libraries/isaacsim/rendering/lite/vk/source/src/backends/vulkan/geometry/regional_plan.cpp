// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_plan.h"
#include <ovr/detail/instance_changes.h>
#include "../materials/coverage.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace ovr::detail {
namespace {
bool sameDraw(const Draw &a, const Draw &b) {
  return a.firstIndex == b.firstIndex && a.indexCount == b.indexCount &&
         a.firstInstance == b.firstInstance &&
         a.instanceCount == b.instanceCount &&
         a.cullBackFaces == b.cullBackFaces &&
         a.frontFaceClockwise == b.frontFaceClockwise &&
         std::memcmp(a.boundsMin.data(), b.boundsMin.data(),
                     sizeof(a.boundsMin)) == 0 &&
         std::memcmp(a.boundsMax.data(), b.boundsMax.data(),
                     sizeof(a.boundsMax)) == 0;
}
} // namespace
RegionalPlan::RegionalPlan(uint32_t maxSources) : maxSources_(maxSources) {
  if (!maxSources || maxSources > (1u << 20))
    throw std::invalid_argument("Invalid regional plan source capacity");
}
bool RegionalPlan::prepare(RegionalResidency &residency,
                           std::span<const Draw> source,
                           InstanceView instances,
                           std::span<const uint32_t> classes,
                           std::span<const uint8_t> coverage, bool enabled,
                           const DrawMetadataOwners& metadata) {
  coverageChecks_ = metadataScans_ = 0;
  // A failed validation or allocation must not leave an old output identity
  // associated with partially prepared arrays. Reuse also commits only after
  // coverage/history validation succeeds.
  struct PreparationGuard {
    bool& valid;
    std::shared_ptr<const void>& identity;
    bool complete{};
    ~PreparationGuard() {
      if (!complete) {
        valid = false;
        identity.reset();
      }
    }
  } guard{valid_, identity_};
  if ((!classes.empty() && classes.size() != instances.size()) ||
      (!coverage.empty() && coverage.size() != instances.size()))
    throw std::invalid_argument(
        "Regional material classification size mismatch");
  auto covered = [&](size_t i) {
    ++coverageChecks_;
    return needsMaterialCoverage(instances.material(i),
                                 !coverage.empty() && coverage[i]);
  };
  const auto equalContents = [&](auto values, const auto& previous, auto equal) {
    ++metadataScans_;
    return std::equal(values.begin(), values.end(), previous.begin(), equal);
  };
  const bool coverageSupported = residency.supportsCoverageEvaluation();
  bool same =
      valid_ && enabled_ == enabled &&
      coverageSupported_ == coverageSupported &&
      geometryGeneration_ == residency.generation() &&
      residencyRevision_ == residency.revision() &&
      source_.size() == source.size() && classes_.size() == classes.size() &&
      materialCoverage_.size() == coverage.size() &&
      coverage_.size() == instances.size() &&
      (sourceIdentity_.matches(metadata.draws, source) ||
       equalContents(source, source_, sameDraw)) &&
      (classesIdentity_.matches(metadata.materials, classes) ||
       equalContents(classes, classes_, std::equal_to<>{})) &&
      (coverageIdentity_.matches(metadata.materials, coverage) ||
       equalContents(coverage, materialCoverage_, std::equal_to<>{}));
  if (same) {
    // Only owned instance history can suppress coverage checks. Borrowed
    // snapshots, owner replacement and expired history compare every record.
    // Camera/world motion does not change regional topology when coverage is
    // unchanged; the GPU receives current matrices through ordinary uploads.
    const bool sparse = instances.changesSince(instanceVersion_, changedInstances_,
                                                          instanceMaterialBytes);
    if (!sparse) changedInstances_.assign(1, {0, instances.size()});
    for (const auto range : changedInstances_) {
      for (size_t i = range.first; i < range.first + range.count; ++i) {
        if (coverage_[i] != covered(i)) {
          same = false;
          break;
        }
      }
      if (!same) break;
    }
  }
  if (same) {
    instanceVersion_ = instances.version();
    sourceIdentity_.remember(metadata.draws, source);
    classesIdentity_.remember(metadata.materials, classes);
    coverageIdentity_.remember(metadata.materials, coverage);
    guard.complete = true;
    return false;
  }
  for (const auto &draw : source)
    if (uint64_t(draw.firstInstance) + draw.instanceCount > instances.size())
      throw std::invalid_argument(
          "Regional draw references a missing instance");
  valid_ = false;
  identity_.reset();
  if (revision_ == UINT64_MAX)
    throw std::overflow_error("Regional plan revision exhausted");
  pendingCandidates_.clear();
  originals_.clear();
  prototypes_.clear();
  candidates_.clear();
  batches_.clear();
  conditions_.clear();
  traversalRounds_ = 1;
  coverage_.resize(instances.size());
  for (size_t i = 0; i < instances.size(); ++i)
    coverage_[i] = covered(i);
  std::unordered_map<uint64_t, uint32_t> prototypeIndices;
  for (const auto &draw : source) {
    const size_t condition = conditions_.size();
    if (draw.indexCount)
      conditions_.resize(condition + draw.instanceCount, UINT32_MAX);
    bool eligible = false;
    if (enabled)
      for (uint32_t i = 0; i < draw.instanceCount; ++i)
        if (coverageSupported || !coverage_[draw.firstInstance + i]) {
          eligible = true;
          break;
        }
    const auto admission = eligible ? residency.request(draw)
                                   : RegionalResidency::Admission::Unsupported;
    const auto *published =
        eligible ? residency.find(RegionalResidency::key(draw)) : nullptr;
    const size_t available = maxSources_ - pendingCandidates_.size();
    const auto reportDecision = [&](const char *decision, size_t selected) {
      if (!residency.diagnosticsEnabled())
        return;
      using Admission = RegionalResidency::Admission;
      std::fprintf(stderr,
          "OVRREGIONALSOURCE generation=%llu plan-attempt=%llu residency=%llu "
          "key=%llu first-index=%u index-count=%u first-instance=%u "
          "instances=%u any-eligible=%u published=%u source-room=%zu "
          "source-candidates=%zu decision=%s admission=%s\n",
          static_cast<unsigned long long>(residency.generation()),
          static_cast<unsigned long long>(revision_ + 1),
          static_cast<unsigned long long>(residency.revision()),
          static_cast<unsigned long long>(RegionalResidency::key(draw)),
          draw.firstIndex, draw.indexCount, draw.firstInstance, draw.instanceCount,
          unsigned(eligible), unsigned(published != nullptr), available, selected,
          decision, !eligible ? "not-requested" :
          admission == Admission::Accepted ? "accepted" :
          admission == Admission::Existing ? "existing" :
          admission == Admission::Full ? "full" : "unsupported");
    };
    if (!published || draw.instanceCount > available) {
      reportDecision(!enabled ? "mode-disabled" :
          !draw.indexCount || !draw.instanceCount ? "empty" :
          !eligible ? "coverage" : !published ? "unpublished" : "source-limit", 0);
      originals_.push_back(draw);
      continue;
    }
    const auto [prototypeEntry, inserted] = prototypeIndices.try_emplace(
        RegionalResidency::key(draw), uint32_t(prototypes_.size()));
    const uint32_t prototypeIndex = prototypeEntry->second;
    if (inserted) {
      traversalRounds_ = std::max(traversalRounds_, published->traversalRounds);
      RegionalAdmission::Prototype prototype;
      const auto &sections = published->layout.sections;
      using Layout = geometry::RegionalUploadLayout;
      auto &work = prototype.work;
      work.firstNode = uint32_t(sections[Layout::Nodes].offset /
                                sizeof(geometry::LodRegionNode));
      work.rootCount = published->roots;
      work.nodeCount = uint32_t(sections[Layout::Nodes].bytes /
                                sizeof(geometry::LodRegionNode));
      work.firstGroup = uint32_t(sections[Layout::Groups].offset /
                                 sizeof(geometry::LodRegionGroup));
      work.groupCount = uint32_t(sections[Layout::Groups].bytes /
                                 sizeof(geometry::LodRegionGroup));
      work.firstCluster = uint32_t(sections[Layout::Clusters].offset /
                                   sizeof(geometry::LodRegionCluster));
      work.clusterCount = uint32_t(sections[Layout::Clusters].bytes /
                                   sizeof(geometry::LodRegionCluster));
      auto &gpuDraw = prototype.draw;
      gpuDraw.firstTriangleWord =
          uint32_t(sections[Layout::Triangles].offset / 4);
      gpuDraw.triangleWordCount = uint32_t(sections[Layout::Triangles].bytes / 4);
      gpuDraw.firstSourceIndex =
          uint32_t(sections[Layout::SourceIndices].offset / 4);
      gpuDraw.sourceIndexCount =
          uint32_t(sections[Layout::SourceIndices].bytes / 4);
      gpuDraw.originalFirstIndex = draw.firstIndex;
      gpuDraw.originalIndexCount = draw.indexCount;
      std::copy(published->lower.begin(), published->lower.end(), prototype.lower.begin());
      std::copy(published->upper.begin(), published->upper.end(), prototype.upper.begin());
      prototypes_.push_back(prototype);
    }
    bool originalRun = false;
    const size_t firstCandidate = pendingCandidates_.size();
    for (uint32_t i = 0; i < draw.instanceCount; ++i) {
      const uint32_t instance = draw.firstInstance + i;
      if (coverage_[instance] && !coverageSupported) {
        if (originalRun)
          ++originals_.back().instanceCount;
        else {
          auto original = draw;
          original.firstInstance = instance;
          original.instanceCount = 1;
          originals_.push_back(original);
        }
        originalRun = true;
        continue;
      }
      originalRun = false;
      pendingCandidates_.push_back(
          {prototypeIndex, instance, classes.empty() ? 0 : classes[instance],
           draw.cullBackFaces, draw.frontFaceClockwise,
           bool(coverage_[instance]), condition + i});
    }
    reportDecision("regional", pendingCandidates_.size() - firstCandidate);
  }
  std::stable_sort(pendingCandidates_.begin(), pendingCandidates_.end(),
                   [](const auto &a, const auto &b) {
                     return std::tie(a.materialClass, a.cull, a.clockwise, a.needsCoverage) <
                            std::tie(b.materialClass, b.cull, b.clockwise, b.needsCoverage);
                   });
  uint64_t fullIndices = 0;
  for (const auto &candidate : pendingCandidates_) {
    if (batches_.empty() ||
        batches_.back().materialClass != candidate.materialClass ||
        batches_.back().cull != candidate.cull ||
        batches_.back().clockwise != candidate.clockwise ||
        batches_.back().needsCoverage != candidate.needsCoverage)
      batches_.push_back({candidate.materialClass, uint32_t(candidates_.size()),
                          0, candidate.cull, candidate.clockwise,
                          candidate.needsCoverage});
    ++batches_.back().requestCount;
    conditions_[candidate.condition] = uint32_t(candidates_.size());
    candidates_.push_back({candidate.instance, candidate.prototype,
                           uint32_t(batches_.size() - 1), 1});
    fullIndices += prototypes_[candidate.prototype].draw.originalIndexCount;
  }
  source_.assign(source.begin(), source.end());
  classes_.assign(classes.begin(), classes.end());
  materialCoverage_.assign(coverage.begin(), coverage.end());
  auto identity = std::make_shared<const uint8_t>(0);
  instanceVersion_ = instances.version();
  geometryGeneration_ = residency.generation();
  residencyRevision_ = residency.revision();
  enabled_ = enabled;
  coverageSupported_ = coverageSupported;
  fullIndexCount_ = fullIndices;
  sourceIdentity_.remember(metadata.draws, source);
  classesIdentity_.remember(metadata.materials, classes);
  coverageIdentity_.remember(metadata.materials, coverage);
  identity_ = std::move(identity);
  valid_ = true;
  ++revision_;
  guard.complete = true;
  return true;
}
} // namespace ovr::detail
