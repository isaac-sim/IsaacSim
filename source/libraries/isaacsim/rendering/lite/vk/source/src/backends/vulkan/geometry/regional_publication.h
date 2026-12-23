// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <optional>
#include <ovr/geometry_regional_upload.h>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Renderer-thread transaction for append-only regional uploads. The renderer
// owns allocation, coherent staging windows, queue submission and retirement.
// No source readback, device waits or full-size temporary packed payload.
class RegionalPublication {
public:
  enum class Admission { Accepted, Busy, Full, Stale };
  struct Published {
    uint64_t generation{}, key{};
    geometry::RegionalUploadLayout layout;
    uint32_t roots{}, traversalRounds{32};
    std::array<float, 3> lower{}, upper{};
  };
  // All readers/copies must be retired before reset or arena reuse/replacement;
  // discard any unsubmitted command buffers that recorded old windows.
  // Offsets returned in Published are relative to this descriptor's start.
  void reset(uint64_t generation, VkDescriptorBufferInfo arena,
             size_t firstByte = 0);
  // Moves data only on acceptance. Original geometry remains the fallback
  // until submitted() returns Published after the final window is enqueued.
  Admission enqueue(uint64_t generation, uint64_t key, geometry::RegionalLod &&,
                    uint32_t sourceVertex, uint32_t sourceVertexCount,
                    bool sourceIndices = false, bool packedIndices = false,
                    bool provokingIndices = false);
  // Retired staging slots only; mapped points to staging.offset, is coherent,
  // and remains valid through submission retirement. Budget is in bytes.
  // Staging and arena allocations must not alias, even through distinct
  // handles.
  size_t prepare(unsigned slot, VkDescriptorBufferInfo staging, void *mapped,
                 size_t budget);
  void record(VkCommandBuffer, unsigned slot) const;
  // Call only after successful submission on the same ordered queue as readers.
  // Submitted copies need not finish before subsequent queue-ordered readers.
  std::optional<Published> submitted(unsigned slot);
  // Discard an unsubmitted command buffer before aborting its prepared window.
  void abort(unsigned slot);
  // Discard an unpublished candidate after aborting any prepared window.
  // Already submitted partial copies stay unreferenced; future reuse of their
  // arena bytes must remain ordered on the same queue.
  void discard();
  bool pending() const { return pending_.has_value(); }
  size_t usedBytes() const { return used_; }
  size_t pendingBytes() const;

private:
  struct Pending {
    Published publication;
    geometry::RegionalLod data;
    size_t cursor{};
  };
  struct Window {
    VkBuffer source{};
    VkBufferCopy copy{};
  };
  uint64_t generation_{};
  VkDescriptorBufferInfo arena_{};
  size_t used_{};
  std::optional<Pending> pending_;
  std::optional<unsigned> preparedSlot_;
  std::array<Window, 3> slots_{};
};
} // namespace ovr::detail
