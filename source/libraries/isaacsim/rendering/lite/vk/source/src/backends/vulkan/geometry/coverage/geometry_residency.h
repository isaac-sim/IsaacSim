// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../allocation.h"
#include "../source_ranges.h"
#include <ovr/geometry_lod_queue.h>
#include <unordered_map>

namespace ovr::detail {
// Renderer-thread ownership of reusable aggregate source partitions. One
// bounded worker builds each unique index range, independent of its material
// aliases. Captured appearance must still use separate material namespaces.
// Uploads share the normal ordered graphics queue; no internal waits/readbacks.
class CoverageGeometryResidency {
public:
  struct Limits {
    size_t arenaBytes{64u << 20}, uploadBytes{1u << 20};
    size_t metadataBytes{32u << 20}, ranges{4096};
    geometry::LodQueue::Limits queue;
    geometry::CoverageHierarchyOptions preparation;
  };
  struct Published {
    uint64_t generation{}, key{};
    uint32_t firstIndex{}, indexCount{}; // Addresses the reordered GPU index arena.
    // Node index ranges are relocated to the arena; escapes remain local so
    // the scene owner can publish separate node/view namespaces per material.
    std::vector<geometry::HierarchyNode> nodes;
    std::vector<uint32_t> sourceTriangles; // Original draw-relative occurrences.
    GeometryAllocation indices;
    size_t metadataBytes() const;
  };
  enum class Admission { Accepted, Existing, Unsupported, Full };
  CoverageGeometryResidency(VkPhysicalDevice, AllocateGeometry, Limits);
  ~CoverageGeometryResidency();
  CoverageGeometryResidency(const CoverageGeometryResidency&) = delete;
  CoverageGeometryResidency& operator=(const CoverageGeometryResidency&) = delete;
  // Retire all old GPU readers/copies and discard unsubmitted commands before
  // reset/destruction. The shared catalog avoids copying borrowed inputs twice.
  void reset(std::shared_ptr<const GeometrySources>);
  // Submit on draw-plan changes, never once per instance or transform change.
  Admission request(const Draw&);
  static uint64_t key(const Draw& draw) {
    return (uint64_t(draw.firstIndex) << 32) | draw.indexCount;
  }
  std::shared_ptr<const Published> find(uint64_t key) const;
  // Retired coherent staging slots only. Publication becomes visible after
  // the final copy's successful submission, not after a partial upload.
  size_t prepare(unsigned retiredSlot);
  void record(VkCommandBuffer, unsigned slot) const;
  bool submitted(unsigned slot);
  void abort(unsigned slot); // Discard its unsubmitted command buffer first.
  uint64_t generation() const { return generation_; }
  uint64_t revision() const { return revision_; }
  size_t usedBytes() const { return used_; }
  size_t metadataBytes() const { return metadata_; }
  size_t residentRanges() const { return resident_; }
  bool idle() const;
private:
  struct Entry {
    geometry::LodQueue::Request request;
    uint64_t priority{};
    std::shared_ptr<const Published> published;
  };
  struct Pending {
    std::shared_ptr<Published> publication;
    std::vector<uint32_t> indices;
    size_t cursor{};
  };
  void admit();
  void drain();
  GeometryAllocation allocate(size_t, VkBufferUsageFlags, bool mapped);
  AllocateGeometry allocate_;
  Limits limits_;
  geometry::LodQueue queue_;
  std::shared_ptr<const GeometrySources> sources_;
  std::unordered_map<uint64_t, Entry> entries_;
  std::vector<uint64_t> waiting_;
  size_t next_{}, used_{}, metadata_{}, resident_{};
  uint64_t generation_{}, revision_{};
  bool prioritiesChanged_{}, stopped_{};
  GeometryAllocation arena_;
  std::array<GeometryAllocation, 3> staging_;
  std::optional<Pending> pending_;
  std::optional<unsigned> prepared_;
  VkBufferCopy copy_{};
};
} // namespace ovr::detail
