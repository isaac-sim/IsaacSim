// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../compute/program.h"
#include "../geometry/allocation.h"
#include <optional>
#include <string_view>

namespace ovr::detail {
// Observes final RG32_UINT identities, including facing, without changing them.
// Spatial occupancy is NOT a hardware warp/occupancy measurement. A shade
// ordinal is the first sample containing a distinct non-background identity.
class SurfaceGroupProfile {
public:
  enum Counter : uint32_t {
    Pixels,
    CoveredSamples,
    SurfaceGroups,
    GroupsFirst,                    // five bins: 0..4 groups per pixel
    OrdinalFirst = GroupsFirst + 5, // four original sample ordinals
    QuadFirst = OrdinalFirst + 4,   // four ordinals x five 2x2 bins
    TileFirst = QuadFirst + 4 * 5,  // four ordinals x 65 8x8 bins
    CounterCount = TileFirst + 4 * 65
  };
  using Counts = std::array<uint32_t, CounterCount>;
  static constexpr VkDeviceSize counterBytes = sizeof(Counts);
  // Empty/unset disables the diagnostic. Otherwise accept at most 32 unique,
  // positive decimal frame serials, comma-separated; reject malformed input.
  static std::vector<uint64_t> parseSerials(std::string_view);
  SurfaceGroupProfile(VkPhysicalDevice, VkDevice, VkPipelineCache,
                      VkSampleCountFlagBits, VkSampler, AllocateGeometry,
                      std::vector<uint64_t> serials);
  ~SurfaceGroupProfile();
  SurfaceGroupProfile(const SurfaceGroupProfile &) = delete;
  SurfaceGroupProfile &operator=(const SurfaceGroupProfile &) = delete;
  bool selected(uint64_t serial) const;
  // Caller retires the slot first and keeps the sampled image alive. The view
  // must cover extent and have the sample count supplied to the constructor.
  void prepare(unsigned slot, uint64_t serial, VkImageView, VkExtent2D);
  // After ordinary rendering/query scopes; input is SHADER_READ_ONLY_OPTIMAL.
  // No queue submission/wait. Producer visibility is established here.
  void record(VkCommandBuffer, unsigned slot, uint64_t serial);
  // Caller must have completed this slot's frame fence before
  // reading/reporting.
  std::optional<Counts> counts(unsigned slot, uint64_t serial) const;
  void report(unsigned slot, uint64_t serial) const;

private:
  void destroy();
  VkDevice device_{};
  VkSampler sampler_{}; // borrowed
  VkSampleCountFlagBits samples_{};
  AllocateGeometry allocate_;
  std::vector<uint64_t> serials_;
  VkDescriptorSetLayout imageLayout_{};
  VkDescriptorPool pool_{};
  std::array<VkDescriptorSet, 3> images_{};
  std::unique_ptr<ComputeProgram> program_;
  struct Slot {
    GeometryAllocation counters, readback;
    VkExtent2D extent{};
    uint64_t serial{};
    bool recorded{};
  };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
