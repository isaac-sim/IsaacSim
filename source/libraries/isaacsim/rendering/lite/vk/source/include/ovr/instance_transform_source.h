// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/instance_factors.h>
#include <ovr/instance_transform.h>
#include <ovr/retained_records.h>
#include <array>
#include <memory>
#include <span>
#include <vector>

namespace ovr {
// One authoritative transform source: ordinary records followed by factored
// placements. CPU worlds in the suffix are a lazy derived cache, not another
// publication stream. Publication, cache fills and queries must be serialized.
class InstanceTransformSource {
public:
  using Records = RetainedRecords<InstanceTransform>;
  using Range = Records::Range;
  using Bytes = Records::Bytes;
  struct Version {
    uint64_t owner{}, mapping{};
    Records::Version ordinary{};
    InstanceFactors::Version factors{};
    bool operator==(const Version&) const = default;
  };
  // Global GPU-slot ranges in ascending slot order. A parent can have multiple
  // disjoint ranges; locals are addressed through localIndices(), not slot IDs.
  struct ParentRange {
    uint32_t first{}, count{}, parent{};
    bool operator==(const ParentRange&) const = default;
  };

  explicit InstanceTransformSource(size_t history = 65536);
  ~InstanceTransformSource();
  InstanceTransformSource(const InstanceTransformSource&) = delete;
  InstanceTransformSource& operator=(const InstanceTransformSource&) = delete;

  // Replaces the complete source and retires any previous factor binding.
  void replace(std::vector<InstanceTransform>);
  // The placement list covers exactly [firstFactoredSlot,size()). Mapping and
  // cache storage are staged before publication. No factored world is resolved.
  // Canonical placement IDs may repeat, and locals may be shared or reordered.
  void bind(std::shared_ptr<InstanceFactors>, size_t firstFactoredSlot,
            std::span<const uint32_t> canonicalPlacementIDs);
  // Publishes current factor provenance without expanding parent edits into
  // worlds. Read access also synchronizes, so missed explicit calls cannot
  // expose old matrices. Unknown history checks the fixed mapping for changes.
  bool synchronize();
  size_t size() const;
  bool empty() const { return size() == 0; }
  const InstanceTransform& at(size_t) const;
  Version version() const;

  // Only ordinary prefix records can be directly edited. Factored rows must be
  // changed through their authoritative parent/local source.
  bool update(size_t, const InstanceTransform&);
  bool updateElements(size_t, size_t first, std::span<const float>);
  const Records& ordinary() const;
  size_t firstFactoredSlot() const;
  std::shared_ptr<InstanceFactors> factors() const;
  std::span<const uint32_t> placementIndices() const;
  std::span<const uint32_t> localIndices() const;
  std::span<const ParentRange> parentRanges() const;

  // Changes are GPU-slot ranges. Factor edits conservatively affect every
  // requested matrix field; material/classification histories are independent.
  // False requires complete recovery after replacement or expired history.
  bool changesSince(Version, std::vector<Range>&,
                    Bytes interest = {0,sizeof(InstanceTransform)}) const;
  bool changesSinceAny(Version, std::vector<Range>&,
                       std::span<const Bytes>) const;
  // Diagnostic count of successful lazy compositions. Cache fills never change
  // version() or create journal entries.
  size_t resolvedWorlds() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr
