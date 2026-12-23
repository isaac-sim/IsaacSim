// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "regional_draw.h"
#include "regional_work.h"

namespace ovr::detail {
// Stable source IDs are candidate indices. GPU visibility compacts requests,
// but never changes those IDs used by CameraWork's original-geometry fallback.
// Bounds must conservatively enclose every selectable root/derived surface.
class RegionalAdmission {
public:
  struct Prototype {
    RegionalWork::Request work;
    RegionalDraw::Request draw;
    std::array<float, 4> lower{}, upper{};
  };
  struct Candidate { uint32_t instance{}, prototype{}, bin{}, variants{1}; };
  // Private frame-local replacement by a compatible external consumer. Exact
  // sentinel only: malformed variants still fall back. These candidates emit
  // no regional requests and keep their source flag zero through finalization.
  // They are excluded from admission diagnostics, not counted as bad inputs.
  static constexpr uint32_t externalReplacement = 0x80000000u;
  static_assert(sizeof(Prototype) == 96 && sizeof(Candidate) == 16);
  struct Limits {
    uint32_t sources{}, prototypes{}, requests{}, maskWords{}, bins{};
    bool transformClasses{};
  };
  enum Binding {
    Prototypes, Candidates, Instances, Scratch, Requests, DrawRequests,
    Control, Specifications, BindingCount
  };
  struct Layout {
    uint32_t sourceFlagsFirst{}, requestSourcesFirst{}, visibilityFirst{},
        blocksFirst{}, totalWords{};
  };
  // Scratch header counters describe admission, not finalized raster work:
  // visible includes individually oversized requests; rejected request/mask
  // budget counts are disjoint (request budget takes precedence). Invalid and
  // frustum-rejected candidates never enter either prefix. Oversized requests
  // are excluded before prefixing, so a later fitting request can still enter.
  enum Header : uint32_t {
    Visible = 0, Admitted = 1, UsedMaskWords = 2, RequestBudget = 3,
    MaskBudget = 4, Invalid = 5, Frustum = 6, MaskDispatch = 8, StatusDispatch = 11,
    HeaderWords = 16
  };
  static constexpr uint32_t fallbackStatus = RegionalDraw::fallbackBit;
  static constexpr uint32_t actualCountWord = 14;
  // Header, source flags, compact-request -> source map, visibility bitset,
  // then four words/block: count, mask words, exclusive count/word prefixes.
  static Layout layout(Limits);
  static VkDeviceSize scratchBytes(Limits l) { return VkDeviceSize(layout(l).totalWords) * 4; }
  RegionalAdmission(VkPhysicalDevice, VkDevice);
  // Retired slots only. Inputs and current packed instance matrices must be
  // compute-visible. All buffers need STORAGE; Scratch additionally requires
  // TRANSFER_DST/INDIRECT, Control TRANSFER_DST/INDIRECT. No writable range may
  // alias another descriptor. Owners retain resources through GPU retirement.
  void prepare(unsigned slot,
               const std::array<VkDescriptorBufferInfo, BindingCount>&, Limits);
  // Initializes Control header/status/class planes and only admitted masks.
  // Control[14] is the actual count; [8..10] dispatch one group/request (capped
  // by device X limit). Specifications retain their CPU-built bin prefix;
  // compact request mask specifications begin at Limits::bins.
  void record(VkCommandBuffer, unsigned slot, const RegionalWork::Camera&) const;
  // Call after whole-bin failure propagation, before original seed generation.
  // Invisible/unadmitted sources retain fallbackStatus, letting CameraWork do
  // its ordinary culling. After seed/HiZ, OR statuses: never clear a prior
  // failure. Late fallback is safe only with ORIGINAL-only seed depth.
  void recordStatuses(VkCommandBuffer, unsigned slot, bool preserveFailures = false) const;

private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {
    VkDescriptorBufferInfo scratch{}, control{};
    Limits limits{};
    Layout offsets{};
    bool ready{};
  };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
