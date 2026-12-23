// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/instance_view.h>
#include <ovr/detail/immutable_span.h>
#include "../draw_metadata.h"
#include "regional_admission.h"
#include "regional_residency.h"
#include <ovr/retained_records.h>

namespace ovr::detail {
// Retained draw partition and compact GPU admission inputs. Transform/camera changes do
// not rebuild the plan; each retired frame slot uploads only a new revision.
// Other passes keep the caller's complete original draw list. Removing a draw
// here requires scheduling BOTH its regional bins and GPU fallback commands.
// Inputs contain only depth-writing draws; the caller retains blended draws
// in its ordinary transparency path. Coverage is evaluated by every consumer
// of a batch marked needsCoverage.
class RegionalPlan {
public:
  struct Batch {
    // These are stable source-candidate ranges, not compact GPU requests.
    uint32_t materialClass{}, firstRequest{}, requestCount{};
    bool cull{}, clockwise{}, needsCoverage{};
  };
  explicit RegionalPlan(uint32_t maxSources = 1u << 20);
  bool prepare(RegionalResidency &, std::span<const Draw>,
               InstanceView,
               std::span<const uint32_t> classes = {},
               std::span<const uint8_t> coverage = {}, bool enabled = true,
               const DrawMetadataOwners& metadata = {});
  bool prepare(RegionalResidency &residency, std::span<const Draw> draws,
               std::span<const Instance> instances,
               std::span<const uint32_t> classes = {},
               std::span<const uint8_t> coverage = {}, bool enabled = true,
               const RetainedRecords<Instance>* retained = nullptr) {
    return prepare(residency, draws, InstanceView(instances, retained), classes,
                   coverage, enabled);
  }
  uint64_t revision() const { return revision_; }
  // One identity covers the completed plan's immutable output spans. Failed
  // preparation invalidates it; equal inputs keep it across owner replacement.
  std::shared_ptr<const void> identity() const {
    return valid_ ? identity_ : std::shared_ptr<const void>{};
  }
  uint64_t fullIndexCount() const { return valid_ ? fullIndexCount_ : 0; }
  uint32_t traversalRounds() const { return valid_ ? traversalRounds_ : 32; }
  size_t coverageChecks() const { return coverageChecks_; }
  size_t metadataScans() const { return metadataScans_; }
  std::span<const Draw> originals() const { return originals_; }
  std::span<const RegionalAdmission::Prototype> prototypes() const { return prototypes_; }
  std::span<const RegionalAdmission::Candidate> candidates() const { return candidates_; }
  std::span<const Batch> batches() const { return batches_; }
  // One entry per source draw-instance (excluding zero-index draws). An
  // absent candidate keeps ordinary camera culling; zero GPU source status suppresses
  // only the original work successfully replaced by regional rendering.
  std::span<const uint32_t> conditions() const { return conditions_; }

private:
  struct PendingCandidate {
    uint32_t prototype{}, instance{}, materialClass{};
    bool cull{}, clockwise{}, needsCoverage{};
    size_t condition{};
  };
  uint32_t maxSources_;
  uint32_t traversalRounds_{32};
  uint64_t revision_{}, geometryGeneration_{}, residencyRevision_{};
  uint64_t fullIndexCount_{};
  bool valid_{}, enabled_{}, coverageSupported_{};
  std::shared_ptr<const void> identity_;
  ImmutableSpanIdentity sourceIdentity_, classesIdentity_, coverageIdentity_;
  std::vector<Draw> source_, originals_;
  std::vector<uint32_t> classes_;
  std::vector<uint32_t> conditions_;
  std::vector<uint8_t> coverage_;
  std::vector<uint8_t> materialCoverage_;
  InstanceView::Version instanceVersion_{};
  std::vector<RetainedRecords<Instance>::Range> changedInstances_;
  size_t coverageChecks_{}, metadataScans_{};
  std::vector<PendingCandidate> pendingCandidates_;
  std::vector<RegionalAdmission::Prototype> prototypes_;
  std::vector<RegionalAdmission::Candidate> candidates_;
  std::vector<Batch> batches_;
};
} // namespace ovr::detail
