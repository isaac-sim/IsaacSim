// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstddef>
#include <filesystem>
#include <string>

namespace ovr::webgpu {
// Persistent Dawn blob cache: the WebGPU counterpart of the Vulkan backend's
// VkPipelineCache file (src/backends/vulkan/pipeline_cache.cpp). Dawn stores
// translated shaders and its own Vulkan pipeline cache through these calls,
// so warm starts skip WGSL translation and driver compilation.
// OVR_WEBGPU_PIPELINE_CACHE=0 disables it; OVR_WEBGPU_PIPELINE_CACHE_DIR
// selects an absolute directory. The default follows the Vulkan cache under
// ov-raster-engine/webgpu. Browsers cache pipelines themselves.
class BlobCache {
public:
  BlobCache();
  bool enabled() const { return !directory_.empty(); }
  // Dawn semantics: with no destination, report the stored size; otherwise
  // copy a value of exactly that size. Zero means a miss.
  size_t load(const void *key, size_t keySize, void *value, size_t valueSize) const;
  void store(const void *key, size_t keySize, const void *value, size_t valueSize) const;

private:
  std::filesystem::path entry(const void *key, size_t keySize) const;
  std::filesystem::path directory_;
};
} // namespace ovr::webgpu
