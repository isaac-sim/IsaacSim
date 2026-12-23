// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <limits>
namespace ovr {
// Convert normalized [0,1] depth to perpendicular camera distance. The supplied
// planes must be the exact positive planes used to construct the projection.
inline float linearDepth(float depth, double near, double far,
                         bool orthographic) {
  if (depth >= 1.f)
    return std::numeric_limits<float>::infinity();
  return float(orthographic
                   ? near + double(depth) * (far - near)
                   : near * far / (far - double(depth) * (far - near)));
}
} // namespace ovr
