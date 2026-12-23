// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "device_lifetime.h"

namespace ovr::vulkan {
DeviceLifetime::~DeviceLifetime() {
  if (device) vkDestroyDevice(device, nullptr);
  if (instance) vkDestroyInstance(instance, nullptr);
}
} // namespace ovr::vulkan
