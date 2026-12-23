// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <stdexcept>
namespace ovr::detail {
inline uint32_t renderExtent(uint32_t output, uint32_t percent) {
  if (!output || !percent || percent > 100)
    throw std::invalid_argument(
        "Render dimensions must be positive and scale must be 1..100 percent");
  return uint32_t((uint64_t(output) * percent + 99) / 100);
}
} // namespace ovr::detail
