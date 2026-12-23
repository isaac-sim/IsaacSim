// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace ovr::detail {
// Transport for changed PointInstancer poses. Quaternion normalization remains
// a source operation; the GPU consumes these actual binary64 values as integer
// words. It does not normalize again or require shaderFloat64. Little-endian
// transport stores each quaternion's low uint32 word first.
struct alignas(16) InstancePose {
  static constexpr uint32_t HasOrientation = 1;
  std::array<float,3> position{};
  uint32_t prototype{};
  std::array<float,3> scale{1,1,1};
  uint32_t flags{HasOrientation};
  std::array<double,4> normalizedQuaternion{0,0,0,1};
};
static_assert(std::is_standard_layout_v<InstancePose> && std::is_trivially_copyable_v<InstancePose>);
static_assert(sizeof(InstancePose)==64 && alignof(InstancePose)==16);
static_assert(offsetof(InstancePose,prototype)==12 && offsetof(InstancePose,scale)==16 &&
              offsetof(InstancePose,flags)==28 && offsetof(InstancePose,normalizedQuaternion)==32);
} // namespace ovr::detail
