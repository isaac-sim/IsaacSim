// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <span>
namespace ovr {
struct SelectionStyle {
  uint32_t group{};
  std::array<float,4> outline{1,.6f,0,1}, fill{};
};
struct SelectionOutlines {
  // One group per input instance. Empty disables outlines; group zero is
  // unselected. Groups 1..255 compose in ascending order. Missing styles use
  // orange outlines and transparent fill. Inputs are consumed during submit.
  std::span<const uint32_t> groups{};
  std::span<const SelectionStyle> styles{};
  uint32_t width{2}, fillMode{};
  // X-ray masks exclude unselected occluders. Otherwise nearest visible
  // geometry determines the selection mask. Coverage respects opacity.
  bool xray{false};
};
}
