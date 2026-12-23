// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <bit>
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace ovr {
// Round to nearest even, including subnormals. Reject overflow instead of
// clipping HDR.
inline uint16_t half(float value) {
  if (!std::isfinite(value) || std::abs(value) > 65504.f)
    throw std::runtime_error("Texture exceeds finite RGBA16F range");
  const auto bits = std::bit_cast<uint32_t>(value);
  const uint16_t sign = uint16_t((bits >> 16) & 0x8000);
  const int exponent = int((bits >> 23) & 255) - 127;
  if (exponent < -25)
    return sign;
  uint32_t mantissa = (bits & 0x7fffff) | 0x800000;
  const unsigned shift = exponent < -14 ? unsigned(-exponent - 1) : 13;
  const auto rounded =
      (mantissa + ((1u << (shift - 1)) - 1) + ((mantissa >> shift) & 1)) >>
      shift;
  return uint16_t(
      sign | (exponent < -14 ? rounded : ((exponent + 14) << 10) + rounded));
}
} // namespace ovr
