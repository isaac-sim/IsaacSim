// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>

namespace ovr {
// Tightly packed renderer matrix, whether published directly or resolved from
// authoritative factors into a CPU cache.
struct InstanceTransform {
  std::array<float,16> matrix{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
};
static_assert(sizeof(InstanceTransform) == 64);
} // namespace ovr
