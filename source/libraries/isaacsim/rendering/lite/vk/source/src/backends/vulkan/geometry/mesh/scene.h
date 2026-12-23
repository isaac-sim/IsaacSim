// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../regional_scene.h"
#include "work.h"
namespace ovr::detail {
// Optional color-pass work over RegionalScene's final cut. Keep its original
// indexed counts for AO, diagnostics and any other indexed consumer. Only our
// private count copy transfers ownership to mesh rendering.
class RegionalMeshScene {
public:
  RegionalMeshScene(VkPhysicalDevice, VkDevice, RegionalScene &,
                    uint32_t maxGroups, bool profile);
  bool prepare(unsigned retiredSlot, bool enabled);
  void record(VkCommandBuffer, unsigned slot);
  void report(unsigned slot, uint64_t serial) const;
  bool active(unsigned slot) const { return slots_.at(slot).active; }
  uint64_t generation(unsigned slot) const {
    const auto &s = slots_.at(slot);
    return s.active ? s.generation : 0;
  }
  VkDescriptorBufferInfo pairs(unsigned slot) const {
    return slots_.at(slot).pairs.buffer;
  }
  VkBuffer dispatches(unsigned slot) const {
    return slots_.at(slot).dispatches.buffer.buffer;
  }
  VkBuffer counts(unsigned slot) const {
    return slots_.at(slot).counts.buffer.buffer;
  }
  std::span<const RegionalMeshWork::Bin> bins(unsigned slot) const {
    return slots_.at(slot).bins;
  }
  uint32_t maxGroups() const { return maxGroups_; }

private:
  using Allocation = RegionalResidency::Allocation;
  RegionalScene &source_;
  RegionalMeshWork work_;
  uint32_t maxGroups_{};
  bool profile_{}, allocationReported_{};
  struct Slot {
    Allocation table, statistics, pairs, dispatches, counts, readback;
    RegionalMeshWork::Limits limits{};
    std::vector<RegionalMeshWork::Bin> bins;
    uint64_t revision{}, generation{};
    bool classified{}, active{}, recorded{};
  };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
