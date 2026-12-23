// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cmath>
#include <ovr/scene.h>
#include <stdexcept>
namespace ovr::detail {
inline void validateIrradianceTexture(uint32_t width, uint32_t height) {
  if (width < 8 || width > 512 || width % 2 || height != width / 2 + 1)
    throw std::invalid_argument("Invalid diffuse environment map dimensions");
}

inline void validateEnvironmentLighting(const Lighting &light,
                                        size_t textureCount) {
  const auto &control = light.environmentControl;
  if (control[3] != 0 && control[3] != 1)
    throw std::invalid_argument("Invalid environment enable value");
  if (control[3] == 0)
    return;
  for (int i = 0; i < 2; ++i)
    if (!std::isfinite(control[i]) || control[i] < 0 ||
        control[i] != std::floor(control[i]) ||
        control[i] >= double(textureCount))
      throw std::invalid_argument(
          "Environment texture index outside resident array");
  if (!std::isfinite(control[2]) || control[2] < 0 || control[2] > 16)
    throw std::invalid_argument("Invalid environment LOD");
  const auto &diffuse = light.environmentDiffuseControl;
  if (diffuse[0] != -1 || diffuse[1] != -1)
    for (unsigned i = 0; i < 2; ++i)
      if (!std::isfinite(diffuse[i]) || diffuse[i] < 0 ||
          diffuse[i] != std::floor(diffuse[i]) ||
          diffuse[i] >= double(textureCount))
        throw std::invalid_argument(
            "Diffuse environment texture index outside resident array");
  const auto &radiance = light.environmentDiffuseRadiance;
  if (!std::isfinite(radiance[0]) || radiance[0] < -1 ||
      radiance[0] != std::floor(radiance[0]) ||
      radiance[0] >= double(textureCount))
    throw std::invalid_argument(
        "Diffuse radiance texture index outside resident array");
  if (!std::isfinite(radiance[1]) || radiance[1] < 0)
    throw std::invalid_argument("Invalid diffuse radiance multiplier");
  if (radiance[2] != 0 && radiance[2] != 1)
    throw std::invalid_argument("Invalid uniform diffuse dome marker");
  for (int c = 0; c < 2; ++c)
    if (!std::isfinite(light.environmentLobes[c]) ||
        light.environmentLobes[c] < 0)
      throw std::invalid_argument("Invalid environment lobe weight");
  for (int c = 0; c < 3; ++c)
    if (!std::isfinite(light.environmentTint[c]) ||
        light.environmentTint[c] < 0)
      throw std::invalid_argument("Invalid environment radiance multiplier");
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double dot = 0;
      for (int c = 0; c < 3; ++c)
        dot += double(light.environmentRotation[i][c]) *
               light.environmentRotation[j][c];
      if (!std::isfinite(dot) || std::abs(dot - (i == j ? 1 : 0)) > 1e-3)
        throw std::invalid_argument("Environment rotation must be orthonormal");
    }
  for (const auto &coefficient : light.environmentSH)
    for (float c : coefficient)
      if (!std::isfinite(c))
        throw std::invalid_argument("Non-finite environment irradiance");
}
} // namespace ovr::detail
