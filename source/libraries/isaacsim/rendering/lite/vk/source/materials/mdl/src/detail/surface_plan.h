// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <mi/mdl_sdk.h>
#include <ovr/mdl/material.h>
#include <utility>
namespace ovr::mdl::detail {
enum class MaterialProfile { FastDiffuse, GeneralRaster };
// Pure surface interpretation: no image access, code generation, evaluation or
// baking. Paths refer to the caller-owned compiled or distilled material. Both profiles use
// this planner; future compact translation and generated fallback consume the
// same requested outputs. Emission validation is still separate from surface.
struct SurfacePlan {
  std::vector<std::pair<Channel, std::string>> channels;
  float metallicDefault{};
  // General raster must validate a distinct coat normal against its supported
  // single-normal model. Empty for FastDiffuse; do not prepare this dependency.
  std::string coatNormalPath;
};
SurfacePlan planSurface(mi::neuraylib::ITransaction *,
                        const mi::neuraylib::ICompiled_material *,
                        MaterialProfile);
// Admit an authored class graph only when every Fast Diffuse output lowers to
// the compact evaluator. Unsupported source graphs retain ordinary distillation.
bool supportsSourceDiffuse(mi::neuraylib::ITransaction *,
                           const mi::neuraylib::ICompiled_material *);
} // namespace ovr::mdl::detail
