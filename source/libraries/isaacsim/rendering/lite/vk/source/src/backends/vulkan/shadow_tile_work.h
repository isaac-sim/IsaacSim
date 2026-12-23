// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Owns only the two experimental GPU work-generation pipelines. The compatible
// ShadowReuseAudit pipeline layout is borrowed and must outlive this helper.
// Destruction requires the caller to retire all pipeline users.
class ShadowTileWork {
public:
  ShadowTileWork(VkDevice device, VkPipelineLayout layout,
                 bool boundedVisibility);
  ~ShadowTileWork();
  ShadowTileWork(const ShadowTileWork &) = delete;
  ShadowTileWork &operator=(const ShadowTileWork &) = delete;
  VkPipeline satPipeline() const { return satPipeline_; }
  VkPipeline classifyPipeline() const { return classifyPipeline_; }

private:
  void destroy();
  VkDevice device_{};
  VkPipeline satPipeline_{};
  VkPipeline classifyPipeline_{};
};
} // namespace ovr::detail
