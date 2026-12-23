// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace ovr::detail {
// Rebase only AO's reconstruction/projection coordinates around the existing
// camera eye. Compute the translation in double before inverting: subtracting
// the eye from already reconstructed float world positions loses this precision.
inline std::array<float, 16>
aoRelativeProjection(const std::array<float, 16> &worldProjection,
                     const std::array<float, 4> &eye) {
  auto relative = worldProjection;
  for (unsigned row = 0; row < 4; ++row) {
    double translation = worldProjection[12 + row];
    for (unsigned axis = 0; axis < 3; ++axis)
      translation += double(worldProjection[axis * 4 + row]) * eye[axis];
    relative[12 + row] = float(translation);
    if (!std::isfinite(relative[12 + row]))
      throw std::invalid_argument("AO relative camera is not finite");
  }
  return relative;
}
} // namespace ovr::detail
