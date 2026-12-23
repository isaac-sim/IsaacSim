// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../../compute/program.h"
#include <array>

namespace ovr::detail {
// Bounded GPU metadata/work scheduling for prepared prototype views. This does
// not choose an approximation, capture images, or enable a renderer feature.
class CoverageViewCache {
public:
  struct Key {
    uint32_t prototype{}, geometryRevision{}, materialRevision{}, view{};
    bool operator==(const Key &) const = default;
  };
  struct alignas(16) Request {
    Key key;
    uint32_t priority{}, enabled{1}, preparationGroup{}, reserved{};
  };
  enum State : uint32_t { Empty, Preparing, Ready };
  struct alignas(16) Entry {
    Key key;
    uint32_t state{}, lastUsed{}, generation{}, reserved{};
  };
  struct alignas(16) Job {
    Key key;
    uint32_t slot{}, generation{}, request{}, active{};
  };
  struct Result {
    uint32_t slot{UINT32_MAX}, generation{};
  };
  enum Completion : uint32_t { Pending, Success, Failed };
  struct Limits {
    uint32_t requests{}, slots{}, buckets{}, budget{}, epoch{};
  };
  static_assert(sizeof(Request) == 32 && sizeof(Entry) == 32 &&
                sizeof(Job) == 32 && sizeof(Result) == 8 && sizeof(Limits) == 20);
  enum Binding { Requests, Entries, Scratch, Jobs, Completions, Results, BindingCount };
  static constexpr uint32_t maxSlots = 1024, maxBuckets = 4096, maxBudget = 8;
  // Scratch word 0 is the scheduled count. Records have y=scheduled, z=1;
  // x is the number of workgroups for the corresponding preparation phase.
  enum Dispatch : uint32_t { Texels = 16, Single = 32, Targets = 48,
                             Mip64 = 64, Mip32 = 80, Mip16 = 96 };
  static constexpr uint32_t headerWords = 28;
  static constexpr uint32_t residentBuckets = 512;
  static std::array<VkDeviceSize, BindingCount> bufferBytes(Limits);
  CoverageViewCache(VkPhysicalDevice, VkDevice, VkPipelineCache = VK_NULL_HANDLE);
  // Retired descriptor slots only. All ranges must be disjoint and STORAGE;
  // Entries/Scratch/Jobs/Completions also need TRANSFER_DST, Scratch INDIRECT.
  // Entries persist across frames; other bindings belong to a retired frame.
  // Requests are immutable GPU-produced keys for this transaction. Per-source
  // benefit is max(1, UINT32_MAX - priority), summed for identical requested keys.
  // Equal-benefit misses prefer the lower preparationGroup, then request index.
  // Group zero retains the ordinary producer's request-index tie order.
  // Requested residents may yield to a view with >~12.5% greater benefit;
  // unrequested residents use LRU. Bounded hash probing can defer misses.
  // Evicted generations and unresolved requests always return source fallback.
  void prepare(unsigned frame,
               const std::array<VkDescriptorBufferInfo, BindingCount> &, Limits);
  // Reset on allocation/table layout changes, scene reset, or before epoch wrap.
  void recordReset(VkCommandBuffer, unsigned frame) const;
  // One transaction in one command buffer on the renderer queue. Record the
  // producer between these calls, writing Success only after its complete
  // image/metadata writes. Pending/failure never publishes an entry. No count
  // or result readback is needed. Discard only an unsubmitted command buffer.
  void recordAcquire(VkCommandBuffer, unsigned frame);
  void recordResolve(VkCommandBuffer, unsigned frame);
  void discard() noexcept;

private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {
    std::array<VkDescriptorBufferInfo, BindingCount> buffers{};
    Limits limits{};
    bool ready{};
  };
  std::array<Slot, 3> slots_{};
  VkCommandBuffer activeCommand_{};
  unsigned activeFrame_{};
  void dispatch(VkCommandBuffer, unsigned frame, unsigned phase,
                uint32_t groups) const;
};
} // namespace ovr::detail
