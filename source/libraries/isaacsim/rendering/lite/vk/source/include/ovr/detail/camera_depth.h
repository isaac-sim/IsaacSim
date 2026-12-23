// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>

namespace ovr::detail {
// Public camera matrices use Vulkan/Metal NDC depth 0 near, 1 far. Camera
// rasterization uses reverse-Z internally for D32 precision. Apply the clip
// transform to matrix rows, before perspective division; swapping the viewport
// depth range after division would retain the original forward-Z precision loss.
inline std::array<float, 16> reverseCameraDepth(
    const std::array<float, 16> &matrix) {
  auto reversed = matrix;
  for (unsigned column = 0; column < 4; ++column)
    reversed[column * 4 + 2] = matrix[column * 4 + 3] - matrix[column * 4 + 2];
  return reversed;
}
} // namespace ovr::detail
