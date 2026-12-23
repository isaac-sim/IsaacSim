// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../../materials/dependencies.h"
#include "view_requests.h"
#include <memory>
#include <functional>
#include <ovr/instance_view.h>

namespace ovr::detail {
// Retained grouping of ordinary depth-writing draw instances for prototype
// capture. This prepares identities/data, not representation-quality admission
// or removal of source work. GPU view requests still consume current matrices.
// Keep this identity namespace alive for the lifetime of its residency cache;
// constructing a new plan requires a new/reset cache as well.
class CoverageSourcePlan {
public:
  enum class MaterialModel { Legacy, Common, Unsupported };
  struct Input {
    // Renderer-owned immutable geometry publication, including vertex/index
    // contents. Change on every upload, even when ranges/bounds stay equal.
    uint64_t geometryRevision{};
    uint32_t indexCount{};
    MaterialModel model{MaterialModel::Legacy};
    std::shared_ptr<const MaterialDependencies> materials;
    std::span<const std::shared_ptr<const void>> images;
    // Optional immutable span owners. Borrowed inputs use content comparison.
    std::shared_ptr<const void> imagesOwner, drawsOwner;
  };
  struct Limits {
    uint32_t candidates{1u << 20}, prototypes{1u << 16};
  };
  struct Statistics {
    size_t materialReads{}, bindingChecks{}, topologyBuilds{};
  };
  explicit CoverageSourcePlan(Limits);
  ~CoverageSourcePlan();
  CoverageSourcePlan(const CoverageSourcePlan &) = delete;
  // No world-transform access. Retained material edits update only their source
  // memberships. Draw topology/publication changes rebuild bounded grouping.
  // False means complete source fallback (unsupported model/candidate budget).
  // Disabled individual candidates likewise retain their original geometry.
  bool prepare(std::span<const Draw> depthWritingDraws, InstanceView,
               const Input &);
  bool ready() const;
  uint64_t revision() const;
  Statistics statistics() const;
  const RetainedRecords<CoverageViewRequests::Candidate> &candidates() const;
  const RetainedRecords<CoverageCapture::Prototype> &prototypes() const;
  // Retained membership, without rescanning instances. The callback must not
  // mutate this plan; indices address the ordinary source-candidate domain.
  void forEachCandidate(uint32_t prototype, const std::function<void(uint32_t)> &) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
