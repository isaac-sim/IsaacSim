// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <bit>
#include <complex>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>
namespace ovr::detail {
// Immutable radix-two plan, shared by independent latitude workers.
class LongitudeFft {
  using C = std::complex<double>;
  std::vector<size_t> permutation_;
  std::vector<C> roots_;

public:
  explicit LongitudeFft(size_t size) : permutation_(size), roots_(size / 2) {
    if (size < 2 || !std::has_single_bit(size))
      throw std::invalid_argument("Invalid longitude FFT size");
    for (size_t i = 0; i < size; ++i) {
      size_t value = i, reversed = 0;
      for (size_t bit = size / 2; bit; bit >>= 1) {
        reversed = (reversed << 1) | (value & 1);
        value >>= 1;
      }
      permutation_[i] = reversed;
    }
    for (size_t i = 0; i < roots_.size(); ++i) {
      const double phase = -2 * std::numbers::pi * i / size;
      roots_[i] = {std::cos(phase), std::sin(phase)};
    }
  }
  void transform(std::span<C> values, bool inverse = false) const {
    const size_t size = permutation_.size();
    if (values.size() != size)
      throw std::invalid_argument("Longitude FFT extent mismatch");
    for (size_t i = 0; i < size; ++i)
      if (i < permutation_[i])
        std::swap(values[i], values[permutation_[i]]);
    for (size_t length = 2; length <= size; length *= 2)
      for (size_t begin = 0; begin < size; begin += length)
        for (size_t i = 0; i < length / 2; ++i) {
          const auto root = inverse ? std::conj(roots_[i * (size / length)])
                                    : roots_[i * (size / length)];
          const C odd = root * values[begin + i + length / 2],
                  even = values[begin + i];
          values[begin + i] = even + odd;
          values[begin + i + length / 2] = even - odd;
        }
    if (inverse)
      for (auto &value : values)
        value /= double(size);
  }
};
} // namespace ovr::detail
