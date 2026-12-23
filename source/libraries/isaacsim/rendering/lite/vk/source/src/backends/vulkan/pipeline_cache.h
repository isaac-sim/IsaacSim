// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Driver output only, never material data or baked textures. Invalid,
// inaccessible and stale files are optional misses. Flush only after pipeline
// workers have stopped; the owning Vulkan device must outlive this object.
class PipelineCache {
public:
  PipelineCache(VkPhysicalDevice, VkDevice);
  ~PipelineCache();
  PipelineCache(const PipelineCache &) = delete;
  PipelineCache &operator=(const PipelineCache &) = delete;
  VkPipelineCache handle() const { return handle_; }
  void markDirty() { dirty_.store(true, std::memory_order_relaxed); }
  void flush() noexcept;

private:
  VkDevice device_{};
  VkPipelineCache handle_{};
  std::filesystem::path path_;
  uint64_t loadedHash_{};
  std::atomic<bool> dirty_{};
};
} // namespace ovr::detail
