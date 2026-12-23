// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace ovr::lighting {
// Rec.709 blackbody samples, 1000..10000 K at 500 K spacing. These are the
// spectral-integration table values used by UsdLuxBlackbodyTemperatureAsRgb:
// https://github.com/PixarAnimationStudios/OpenUSD/blob/release/pxr/usd/usdLux/blackbody.cpp
// Interpolate with clamped Catmull-Rom endpoints and normalize to unit
// luminance.
inline std::array<float, 3> blackbody(float kelvin) {
  if (!std::isfinite(kelvin))
    throw std::invalid_argument("Non-finite light color temperature");
  constexpr std::array<std::array<float, 3>, 19> colors{
      {{1, .027490f, 0},
       {1, .149664f, 0},
       {1, .256644f, .008095f},
       {1, .372033f, .067450f},
       {1, .476725f, .153601f},
       {1, .570376f, .259196f},
       {1, .653480f, .377155f},
       {1, .726878f, .501606f},
       {1, .791543f, .628050f},
       {1, .848462f, .753228f},
       {1, .898581f, .874905f},
       {1, .942771f, .991642f},
       {.906947f, .890456f, 1},
       {.828247f, .841838f, 1},
       {.765791f, .801896f, 1},
       {.715255f, .768579f, 1},
       {.673683f, .740423f, 1},
       {.638992f, .716359f, 1},
       {.609681f, .695588f, 1}}};
  float index = std::clamp((kelvin - 1000) / 500, 0.f, 18.f);
  int i = int(index);
  float t = index - i;
  std::array<float, 3> result{};
  for (int c = 0; c < 3; ++c) {
    auto sample = [&](int offset) {
      return colors[std::clamp(i + offset, 0, 18)][c];
    };
    float a = sample(-1), b = sample(0), d = sample(1), e = sample(2);
    result[c] = b + .5f * t *
                        ((d - a) + t * ((2 * a - 5 * b + 4 * d - e) +
                                        t * (3 * b - a - 3 * d + e)));
  }
  float luminance =
      .2126f * result[0] + .7152f * result[1] + .0722f * result[2];
  for (float &c : result)
    c = std::max(0.f, c / luminance);
  return result;
}
} // namespace ovr::lighting
