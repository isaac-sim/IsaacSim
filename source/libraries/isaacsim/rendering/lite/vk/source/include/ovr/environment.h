// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <vector>
namespace ovr {
// Float RGBA storage. Radiance images require nonnegative RGB and ignore alpha;
// BRDF LUTs use all channels as data (see prepareBrdfLut). For radiance images,
// row zero is +Y; longitude zero (u=.5) is +X, increasing U turns toward +Z.
struct LinearImage {
  uint32_t width{}, height{};
  std::vector<float> rgba;
};
using EnvironmentSH = std::array<std::array<float, 4>, 9>;
struct Environment {
  // Complete mip chain; levels [0,maxSpecularLod] are normalized cosine-cap
  // filters at evenly spaced widths (cutoff cosine=1-width^2). These maps
  // must be paired with this renderer's lobe tables; regenerate older GGX
  // prefilters. The shader blends by kernel angular moment
  // (detail::environmentSpecularLod); later levels only complete the texture.
  // Diffuse coefficients represent irradiance / pi.
  std::vector<LinearImage> specular;
  EnvironmentSH diffuseSH{};
  float maxSpecularLod{};
};
struct EnvironmentOptions {
  uint32_t width{512}; // power of two; height is width/2
  uint32_t samples{256};
  uint32_t workers{0}; // 0 chooses a bounded hardware concurrency
};
Environment prepareEnvironment(const LinearImage &,
                               const EnvironmentOptions & = {});
// Project diffuse irradiance / pi without building a specular mip pyramid.
// Integrates bilinear latlong radiance with longitude wrap and pole clamping.
EnvironmentSH prepareEnvironmentDiffuse(const LinearImage &);
// Reduce a radiance image by exact spherical pixel overlap, which preserves small bright sources.
// Successive reductions on nested grids (each extent dividing the last) equal one reduction to the
// final extent.
LinearImage resizeEnvironment(const LinearImage &, uint32_t width, uint32_t height);
struct EnvironmentIrradiance {
  // Diffuse irradiance/pi and its incoming Schlick(.04) transmission factor.
  // Multiply diffuse by coatTransmission for a fully coated diffuse layer.
  // Nonnegative latlong maps with W columns and W/2+1 rows, including both poles.
  // Longitude samples start at -pi. Shader interpolation restores the linear
  // SH band of the uncoated map; retain matching source SH coefficients.
  LinearImage diffuse, coatTransmission;
};
struct EnvironmentIrradianceOptions {
  uint32_t width{256};
  uint32_t integrationWidth{1024};
  uint32_t workers{0};
};
EnvironmentIrradiance
prepareEnvironmentIrradiance(const LinearImage &,
                             const EnvironmentIrradianceOptions & = {});
// Split-sum GGX coefficients (A,B) for F0*A + F90*B. Texel centers cover
// NdotV horizontally and perceptual roughness vertically; clamp when sampling.
// Blue and alpha carry environment lookup directions: blue=-1-w for unit
// Fresnel, alpha=w for dielectric Fresnel F0=.04. The direction is
// normalize(mix(N,reflect(-V,N),w)); weights are not restricted to [0,1].
// These are first moments, not exact lobe shapes. RG-only legacy tables (B=0)
// keep mirror-direction lookups. Alpha is metadata, not opacity.
LinearImage prepareBrdfLut(uint32_t extent = 128, uint32_t samples = 1024);
std::array<float, 9> environmentBasis(const std::array<float, 3> &direction);
} // namespace ovr
