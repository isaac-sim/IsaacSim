// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <functional>
#include <memory>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Geometry components borrow the renderer's allocation policy/accounting.
// Owners keep resources alive; mapped buffers must be host-coherent.
struct GeometryAllocation {
  std::shared_ptr<void> owner;
  VkDescriptorBufferInfo buffer{};
  void* mapped{};
};
using AllocateGeometry = std::function<GeometryAllocation(VkDeviceSize, VkBufferUsageFlags, bool)>;
struct GeometryImageAllocation {
  std::shared_ptr<void> owner;
  VkImage image{};
  // Array view of every mip/layer in the requested base format.
  VkImageView view{};
  VkDeviceSize bytes{};
};
using AllocateGeometryImage = std::function<GeometryImageAllocation(const VkImageCreateInfo&)>;
} // namespace ovr::detail
