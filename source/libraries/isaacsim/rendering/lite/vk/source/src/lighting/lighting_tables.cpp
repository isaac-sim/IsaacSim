// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <cstring>
#include <limits>
#include <memory>
#include <ovr/detail/lighting_tables.h>
#include "data/lighting_tables_precomputed.h"

namespace ovr::detail {
const LightingTables &lightingTables() {
  static const auto tables = [] {
    auto result = std::make_unique<LightingTables>();
    result->ltc = ltcTables();
    static_assert(sizeof(float) == sizeof(uint32_t) &&
                  std::numeric_limits<float>::is_iec559);
    static_assert(sizeof(precomputedBrdfBits) == sizeof(result->brdf));
    static_assert(sizeof(precomputedEnvironmentBits) ==
                  sizeof(result->environment));
    std::memcpy(result->brdf.data(), precomputedBrdfBits,
                sizeof(result->brdf));
    std::memcpy(result->environment.data(), precomputedEnvironmentBits,
                sizeof(result->environment));
    return result;
  }();
  return *tables;
}
} // namespace ovr::detail
