// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "regional_publication.h"
#include "allocation.h"
#include "source_ranges.h"
#include <functional>
#include <memory>
#include <ovr/geometry_lod_queue.h>
#include <unordered_map>
#include <vector>

namespace ovr::detail {
// Renderer-thread ownership of immutable regional geometry. Preparation runs
// on one bounded CPU worker; uploads use retired staging slots and the normal
// ordered graphics queue. No waits or GPU readbacks occur in this component.
class RegionalResidency {
public:
  struct Limits {
    size_t arenaBytes{64u << 20}, uploadBytes{1u << 20};
    size_t borrowedBytes{128u << 20}, ranges{4096};
    geometry::LodQueue::Limits queue;
    geometry::RegionalLodOptions preparation;
    bool sourceIndices{};
    bool packedIndices{};
    bool provokingIndices{};
    uint32_t maxRasterIndex{UINT32_MAX};
  };
  // Use the renderer's existing allocator and memory accounting. The returned
  // owner keeps the allocation alive; mapped allocations must be coherent.
  // Arenas need device-local STORAGE|TRANSFER_DST; staging needs TRANSFER_SRC.
  // An empty owner or bad_alloc stops optional preparation until reset, keeping
  // every original draw and any already published ranges available.
  // Admission also stops when the next priority result cannot fit the arena;
  // unused tail capacity may remain until eviction/repacking is implemented.
  using Allocation = GeometryAllocation;
  using Allocate = AllocateGeometry;
  enum class Admission { Accepted, Existing, Unsupported, Full };
  RegionalResidency(VkPhysicalDevice, Allocate, Limits);
  ~RegionalResidency();
  RegionalResidency(const RegionalResidency &) = delete;
  RegionalResidency &operator=(const RegionalResidency &) = delete;
  // All old readers/copies must retire and unsubmitted commands be discarded
  // before reset/destruction. Retained chunks are not copied. Borrowed chunks
  // may be copied within borrowedBytes; others remain original geometry.
  void reset(std::span<const GeometryChunk>);
  void resetSources(std::shared_ptr<const GeometrySources>);
  std::shared_ptr<const GeometrySources> sources() const { return sources_; }
  // Call when the draw/material plan changes, only for admitted material
  // ranges. Bounds, camera, transform and instance changes do not trigger
  // preparation.
  Admission request(const Draw &);
  // A ready result is published only after the final copy's successful queue
  // submission. Earlier frame plans therefore continue drawing the original.
  const RegionalPublication::Published *find(uint64_t key) const;
  static uint64_t key(const Draw &draw) {
    return (uint64_t(draw.firstIndex) << 32) | draw.indexCount;
  }
  size_t prepare(unsigned retiredSlot);
  void record(VkCommandBuffer, unsigned slot) const;
  bool submitted(unsigned slot); // true iff a new complete range is published
  void abort(unsigned slot);     // discard its command buffer before calling
  VkDescriptorBufferInfo arena() const { return arena_.buffer; }
  uint64_t generation() const { return generation_; }
  uint64_t revision() const { return revision_; }
  size_t usedBytes() const { return publication_.usedBytes(); }
  size_t residentRanges() const { return resident_; }
  bool idle() const;
  bool diagnosticsEnabled() const { return diagnostics_; }
  // Surface keeps source positions and protects attribute seams. Its draws
  // can evaluate ordinary cutout coverage; Aggregate's dilated positions and
  // relaxed boundaries still require certified opaque material admission.
  bool supportsCoverageEvaluation() const {
    return limits_.preparation.policy == geometry::RegionalLodPolicy::Surface ||
           limits_.preparation.policy == geometry::RegionalLodPolicy::Contour;
  }

private:
  struct Entry {
    geometry::LodQueue::Request request;
    uint32_t vertex{}, vertices{};
    uint64_t priority{};
    bool queueBlocked{}; // Log a transient Full outcome once, not every frame.
    std::optional<RegionalPublication::Published> published;
  };
  void admit();
  void drain();
  Allocation allocate(size_t bytes, VkBufferUsageFlags, bool mapped);
  void report(uint64_t key, const char *event, const char *outcome,
              size_t eventBytes = 0) const;
  Allocate allocate_;
  Limits limits_;
  geometry::LodQueue queue_;
  uint64_t generation_{}, revision_{};
  size_t cursor_{}, resident_{};
  bool prioritiesChanged_{}, admissionStopped_{};
  bool diagnostics_{};
  std::shared_ptr<const GeometrySources> sources_;
  std::unordered_map<uint64_t, Entry> entries_;
  std::vector<uint64_t> waiting_;
  Allocation arena_;
  std::array<Allocation, 3> staging_;
  std::optional<unsigned> preparedSlot_;
  std::optional<uint64_t> pendingKey_;
  RegionalPublication publication_;
};
} // namespace ovr::detail
