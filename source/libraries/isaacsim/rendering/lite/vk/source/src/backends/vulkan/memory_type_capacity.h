// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Filter impossible allocations before trying a preferred memory type. A
// host-visible device-local BAR heap can be smaller than the buffer itself.
// Use the allocation requirement (including padding), not the buffer size.
// Total heap capacity is only an upper bound: ordinary OOM fallback is still
// needed when other allocations consume a compatible heap's available space.
inline uint32_t memoryTypesWithCapacity(
    const VkPhysicalDeviceMemoryProperties& memory,
    const VkMemoryRequirements& requirements) noexcept {
  uint32_t types = 0;
  for (uint32_t i = 0; i < memory.memoryTypeCount && i < VK_MAX_MEMORY_TYPES; ++i) {
    const auto heap = memory.memoryTypes[i].heapIndex;
    if ((requirements.memoryTypeBits & (uint32_t(1) << i)) &&
        heap < memory.memoryHeapCount && heap < VK_MAX_MEMORY_HEAPS &&
        requirements.size <= memory.memoryHeaps[heap].size)
      types |= uint32_t(1) << i;
  }
  return types;
}
} // namespace ovr::detail
