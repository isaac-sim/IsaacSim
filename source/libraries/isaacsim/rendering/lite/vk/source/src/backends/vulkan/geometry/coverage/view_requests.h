// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "capture.h"

namespace ovr::detail {
// Produces cache keys from retained source/material prototypes and the ordinary
// GPU instance matrix prefix. Never removes source work: only resolved, ready
// cache results may do that. Camera/instance motion does not revise prototypes.
class CoverageViewRequests {
public:
  struct Candidate { uint32_t instance{}, prototype{}, priority{}, enabled{1}; };
  static_assert(sizeof(Candidate) == 16);
  struct Limits { uint32_t candidates{}, prototypes{}, instances{}, directions{}, firstMip{}; };
  struct Camera {
    std::array<float, 16> viewProjection{};
    std::array<float, 4> eye{};
    float width{}, height{}, maxSourcePixels{48};
  };
  enum Binding { Candidates, Prototypes, Instances, Directions, Requests, BindingCount };
  static std::array<VkDeviceSize, BindingCount> bufferBytes(Limits);
  CoverageViewRequests(VkPhysicalDevice, VkDevice, VkPipelineCache = VK_NULL_HANDLE);
  // Directions are immutable finite unit vectors, validated/generated at
  // publication, in the same order as capture uses. Prototypes identify BOTH
  // geometry and material binding, with revisions for their actual dependencies.
  // Inputs may share read-only storage; the output must be disjoint. Retired
  // descriptor slots only; caller retains all resources through submission.
  void prepare(unsigned frame, const std::array<VkDescriptorBufferInfo, BindingCount>&, Limits);
  // Perspective cameras only for this qualified representation. Orthographic,
  // invalid/singular transforms, near-plane crossings and oversized footprints
  // emit disabled requests, preserving source fallback. No CPU counts/reads.
  // Request reserved words carry float bits of source size and the conservative
  // proxy Jacobian bound, for later transitions/diagnostics; not cache identity.
  void record(VkCommandBuffer, unsigned frame, const Camera&);
  // The qualified cube-shell grid: 26 legacy directions, then the other points
  // of a 13³-11³ shell. Shared by CPU publication and native GPU qualification.
  static std::span<const std::array<float, 4>> directionGrid();
private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Frame { Limits limits{}; bool ready{}; };
  std::array<Frame, 3> frames_{};
};
} // namespace ovr::detail
