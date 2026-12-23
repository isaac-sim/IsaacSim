// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <vulkan/vulkan.h>

namespace ovr::vulkan {
// Escaped immutable storage may keep the device alive without retaining the
// renderer. This owner deliberately has no renderer, pool or resource links.
// The submission owner must retire all device work before releasing its lease.
struct DeviceLifetime {
  VkInstance instance{};
  VkPhysicalDevice physical{};
  VkDevice device{};
  DeviceLifetime() = default;
  DeviceLifetime(const DeviceLifetime&) = delete;
  DeviceLifetime& operator=(const DeviceLifetime&) = delete;
  ~DeviceLifetime();
};
} // namespace ovr::vulkan
