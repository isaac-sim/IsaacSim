// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <exception>
#include <memory>
#include <ovr/geometry.h>
#include <ovr/geometry_lod.h>
#include <ovr/geometry_regional_lod.h>
#include <ovr/geometry_coverage.h>

namespace ovr::geometry {
// Bounded single-worker preparation; no renderer, SDK or GPU calls on the
// worker. reset/enqueue/take are non-waiting with respect to simplification.
// Destruction joins the worker, which can finish its current non-interruptible
// library call.
class LodQueue {
public:
  struct Limits {
    size_t jobs{4};
    size_t sourceBytes{128u * 1024u * 1024u};
    size_t resultBytes{32u * 1024u * 1024u};
    // Preparation threads. Completions may become ready out of admission order.
    size_t workers{1};
  };
  struct Request {
    uint64_t generation{}, key{};
    std::shared_ptr<const GeometryStorage> source;
    // firstIndex/count select one draw/material range within source->indices.
    // The stored indices address source->vertices starting at vertexBase.
    uint32_t firstIndex{}, indexCount{}, vertexBase{};
    LodOptions options{};
    // When present, prepare a regional hierarchy instead of a single LOD.
    // Reserve its complete outputBytes allowance before queue admission.
    std::optional<RegionalLodOptions> regional;
    // Alternatively prepare exact source partitions for aggregate capture.
    // Mutually exclusive with regional; source vertices remain shared.
    std::optional<CoverageHierarchyOptions> coverage;
  };
  struct Completion {
    uint64_t generation{}, key{};
    std::optional<Lod> lod;   // indices use the input's vertexBase addressing
    std::exception_ptr error; // keep original geometry on failure/no reduction
    std::vector<HierarchyNode> hierarchy; // local index/escape offsets
    // Regional output retains local addresses, including source references.
    // Publication relocates them once into the current GPU geometry generation.
    std::optional<RegionalLod> regional;
    // Indices use vertexBase addressing; triangle identities remain relative
    // to the requested input draw. Nodes retain local index/escape offsets.
    std::optional<CoverageHierarchy> coverage;
  };
  enum class Admission { Queued, Duplicate, Full, TooLarge, Stale };
  struct Status {
    uint64_t generation{};
    size_t jobs{}, sourceBytes{}, reservedResultBytes{}, ready{};
    bool running{};
  };
  LodQueue();
  explicit LodQueue(Limits);
  ~LodQueue();
  LodQueue(const LodQueue &) = delete;
  LodQueue &operator=(const LodQueue &) = delete;
  // Advance geometry generation, cancel old work and discard its completions.
  // Old running work remains charged against admission until it releases input.
  uint64_t reset();
  Admission enqueue(Request);
  // Taking transfers ownership and releases queue credits. A publisher must
  // still reject taken completions if geometry is reset before publication.
  std::optional<Completion> take();
  Status status() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::geometry
