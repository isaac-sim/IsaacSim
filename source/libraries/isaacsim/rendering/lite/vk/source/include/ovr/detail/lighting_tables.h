// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstddef>
#include <ovr/detail/lighting_table_layout.h>
#include <ovr/detail/ltc_tables.h>
#include <ovr/environment.h>
namespace ovr::detail {
// One immutable shader buffer; lighting_table_layout.h also defines shader
// offsets.
struct LightingTables {
  LtcTables ltc;
  // RG: GGX A/B. BA: A/B weighted by incoming Schlick(.04) coat Fresnel.
  // Texel-center grid: X is sqrt(NdotV), Y is perceptual roughness.
  // Environment texture LUTs have a different BA payload (lookup directions).
  std::array<std::array<float, 4>, 128 * 128> brdf;
  // One record per mirrored pair: negative-Y local direction XY, roughness,
  // and energy per component. Unit and Schlick-tail endpoints; reflecting
  // Y recovers the second component without another table read.
  std::array<std::array<float, 4>, OVR_ENVIRONMENT_LOBE_VECTORS> environment;
};
static_assert(offsetof(LightingTables, brdf) == OVR_LTC_TABLE_VECTORS * 16);
static_assert(offsetof(LightingTables, environment) ==
              OVR_ENVIRONMENT_LOBE_BASE * 16);
static_assert(sizeof(LightingTables) ==
              OVR_LIGHTING_TABLE_FLOATS * sizeof(float));
LinearImage prepareLightingBrdfLut();
void prepareEnvironmentLobes(LightingTables &);
const LightingTables &lightingTables();
} // namespace ovr::detail
