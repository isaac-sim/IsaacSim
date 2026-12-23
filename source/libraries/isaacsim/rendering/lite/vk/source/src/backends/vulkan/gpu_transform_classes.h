// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <vulkan/vulkan.h>
namespace ovr::detail {
// Flags use PackedPoseTransforms::Class and cover every global instance slot.
// The ordinary prefix is classified from its current GPU matrix. Suffix flags
// must describe this submission's matrix; nonadmitted holes must not be draws.
struct GpuTransformClasses {
  VkDescriptorBufferInfo flags{};
  uint32_t firstGpuInstance{};
  bool cullCollapsed{};
};
} // namespace ovr::detail
