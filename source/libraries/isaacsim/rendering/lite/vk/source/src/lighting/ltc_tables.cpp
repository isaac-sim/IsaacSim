// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "ltc_data.h"
#include <cmath>
#include <cstdint>
#include <ovr/detail/ltc_tables.h>
#include <stdexcept>

namespace ovr::detail {
const LtcTables &ltcTables() {
  static const auto tables = [] {
    LtcTables result{};
    for (int table = 0; table < 2; ++table) {
      const auto *data = table ? ltc_2 : ltc_1;
      const auto size = table ? sizeof(ltc_2) : sizeof(ltc_1);
      auto u32 = [&](int at) {
        return uint32_t(data[at]) | uint32_t(data[at + 1]) << 8 |
               uint32_t(data[at + 2]) << 16 | uint32_t(data[at + 3]) << 24;
      };
      if (size != 128 + 64 * 64 * 8 || u32(0) != 0x20534444 || u32(12) != 64 ||
          u32(16) != 64 || u32(84) != 113)
        throw std::runtime_error("Unexpected pinned LTC DDS layout");
      for (int i = 0; i < 64 * 64 * 4; ++i) {
        uint16_t half =
            uint16_t(data[128 + i * 2]) | uint16_t(data[129 + i * 2]) << 8;
        int e = (half >> 10) & 31, m = half & 1023;
        float value =
            e ? std::ldexp(float(m + 1024), e - 25) : std::ldexp(float(m), -24);
        if (half & 0x8000)
          value = -value;
        if (e == 31 || !std::isfinite(value))
          throw std::runtime_error("Non-finite LTC data");
        result[table * 4096 + i / 4][i % 4] = value;
      }
    }
    return result;
  }();
  return tables;
}
} // namespace ovr::detail
