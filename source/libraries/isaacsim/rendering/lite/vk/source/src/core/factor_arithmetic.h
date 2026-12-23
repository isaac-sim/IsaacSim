// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <bit>
#include <cfenv>
#include <cstdint>
#include <limits>

namespace ovr::detail::factor_arithmetic {
static_assert(sizeof(double)==sizeof(uint64_t) && std::numeric_limits<double>::is_iec559 &&
              std::numeric_limits<double>::radix==2 && std::numeric_limits<double>::digits==53 &&
              std::numeric_limits<double>::max_exponent==1024);
// Adjacent binary64 values toward +/-infinity, without floating operations.
// These provide nextafter's numerical enclosure, not its exception flags:
// proof callers already keep arithmetic flags private. Preserve NaN sign and
// payload while quieting signaling NaNs. In particular, a rounded zero still
// expands to the smallest subnormal; it is never assumed to be an exact zero.
constexpr double nextUp(double value) noexcept {
  constexpr uint64_t sign=UINT64_C(0x8000000000000000);
  constexpr uint64_t infinity=UINT64_C(0x7ff0000000000000),quiet=UINT64_C(0x0008000000000000);
  const uint64_t bits=std::bit_cast<uint64_t>(value),magnitude=bits&~sign;
  if (magnitude>infinity) return std::bit_cast<double>(bits|quiet);
  if (!magnitude) return std::bit_cast<double>(UINT64_C(1));
  if (bits==infinity) return value;
  return std::bit_cast<double>((bits&sign)?bits-1:bits+1);
}
constexpr double nextDown(double value) noexcept {
  constexpr uint64_t sign=UINT64_C(0x8000000000000000);
  constexpr uint64_t infinity=UINT64_C(0x7ff0000000000000),quiet=UINT64_C(0x0008000000000000);
  const uint64_t bits=std::bit_cast<uint64_t>(value),magnitude=bits&~sign;
  if (magnitude>infinity) return std::bit_cast<double>(bits|quiet);
  if (!magnitude) return std::bit_cast<double>(sign|UINT64_C(1));
  if (bits==(sign|infinity)) return value;
  return std::bit_cast<double>((bits&sign)?bits+1:bits-1);
}

// Proof arithmetic can intentionally underflow/overflow. Keep its traps,
// rounding and sticky flags private; ordinary transform evaluation must remain
// outside this scope and retain the caller's numerical semantics.
struct Environment {
  std::fenv_t previous{};
  bool held{std::feholdexcept(&previous) == 0};
  bool ready{held && std::fesetround(FE_TONEAREST) == 0};
  Environment() = default;
  Environment(const Environment&) = delete;
  Environment& operator=(const Environment&) = delete;
  ~Environment() { if (held) std::fesetenv(&previous); }
};

// FE_TONEAREST does not disable host FTZ/DAZ. Reject those modes rather than
// silently changing them. Volatile operands prevent constant folding; integer
// inspection avoids an FP comparison that could itself flush a subnormal.
inline bool gradualDouble() {
  static_assert(sizeof(double) == sizeof(uint64_t) &&
                std::numeric_limits<double>::is_iec559 &&
                std::numeric_limits<double>::digits == 53);
  volatile double normal = std::numeric_limits<double>::min(), half = .5;
  volatile double subnormal = std::numeric_limits<double>::denorm_min(), one = 1;
  volatile double produced = normal * half, consumed = subnormal * one;
  return std::bit_cast<uint64_t>(double(produced)) == UINT64_C(0x0008000000000000) &&
         std::bit_cast<uint64_t>(double(consumed)) == 1;
}

inline bool qualified() {
  const Environment environment;
  return environment.ready && gradualDouble();
}
} // namespace ovr::detail::factor_arithmetic
