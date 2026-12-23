// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace ovr::lighting {

// Convert a direction authored in the view camera's basis into world space.
// A missing camera direction uses the conventional -Z view direction.
inline bool cameraLocalDirection(const double eye[3], const double target[3],
                                 const double upHint[3], const float local[3],
                                 float world[3]) {
  using Vector = std::array<double, 3>;
  auto finite = [](const auto& vector) {
    return std::isfinite(vector[0]) && std::isfinite(vector[1]) &&
           std::isfinite(vector[2]);
  };
  auto cross = [](const Vector& a, const Vector& b) -> Vector {
    return {a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
  };
  auto length = [](const Vector& v) {
    return std::hypot(v[0], v[1], v[2]);
  };

  const Vector cameraEye{eye[0], eye[1], eye[2]};
  const Vector cameraTarget{target[0], target[1], target[2]};
  Vector hint{upHint[0], upHint[1], upHint[2]};
  const Vector authored{local[0], local[1], local[2]};
  if (!finite(cameraEye) || !finite(cameraTarget) || !finite(hint) ||
      !finite(authored)) return false;

  Vector forward{cameraTarget[0] - cameraEye[0],
                 cameraTarget[1] - cameraEye[1],
                 cameraTarget[2] - cameraEye[2]};
  double forwardLength = length(forward);
  if (!std::isfinite(forwardLength)) return false;
  if (forwardLength == 0.0) {
    forward = {0.0, 0.0, -1.0};
  } else {
    for (double& component : forward) component /= forwardLength;
  }
  Vector right = cross(forward, hint);
  double rightLength = length(right);
  if (!std::isfinite(rightLength)) return false;
  if (rightLength <= 1e-12) {
    hint = std::abs(forward[2]) > .95 ? Vector{0.0, 1.0, 0.0}
                                        : Vector{0.0, 0.0, 1.0};
    right = cross(forward, hint);
    rightLength = length(right);
  }
  if (!(rightLength > 0.0) || !std::isfinite(rightLength)) return false;
  for (double& component : right) component /= rightLength;
  const Vector up = cross(right, forward);
  const double localLength = length(authored);
  if (!(localLength > 0.0) || !std::isfinite(localLength)) return false;

  Vector result{};
  for (int axis = 0; axis < 3; ++axis) {
    result[axis] = (right[axis] * authored[0] + up[axis] * authored[1] -
                    forward[axis] * authored[2]) / localLength;
    if (!std::isfinite(result[axis])) return false;
  }
  for (int axis = 0; axis < 3; ++axis)
    world[axis] = static_cast<float>(result[axis]);
  return std::isfinite(world[0]) && std::isfinite(world[1]) &&
         std::isfinite(world[2]);
}

// Hold a shadow projection's size while its filter guard still fits.
inline float stableShadowHalf(float required, float previous, int tilePixels) {
  const float size = static_cast<float>(std::max(tilePixels, 16));
  const float guarded = required / (1.0f - 8.0f / size);
  const float target = std::max(required * 1.04f, guarded);
  if (std::isfinite(previous) && previous >= guarded &&
      previous <= target / .9f) return previous;
  return target;
}

inline double stableShadowCenter(float center, float translation, float texel) {
  return std::round((static_cast<double>(center) - translation) / texel) *
             texel + translation;
}

} // namespace ovr::lighting
