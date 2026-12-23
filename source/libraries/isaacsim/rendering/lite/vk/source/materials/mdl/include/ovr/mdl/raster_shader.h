// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/mdl/diffuse_shader.h>
#include <span>

namespace ovr::mdl {
// The diffuse header's final word contains a relative byte offset to seven
// raster-channel records. Zero means this material has no raster payload.
// Records are ordered: normal, roughness, metallic, emission, specular, coat,
// coat roughness. Each is eight words: four constant bits, a relative byte
// offset to a common-material or compact evaluation record (zero for a
// constant), then three reserved
// words. Both table and graphs are 16-byte aligned. Base color and opacity
// retain the diffuse header layout, so coverage shaders can use either kind.
// The returned class source also defines ovrRasterNormal, Roughness, Metallic,
// Emission, Specular, Coat and CoatRoughness. Compact channels use topology-
// specialized straight-line GLSL while all numeric values remain record data.
DiffuseShader assembleRasterShader(const RasterProgram &);
DiffuseShader assemblePrefixedRasterShader(const RasterProgram &,
                                           std::string_view prefix);

// Emit one compact-class module with distinct helpers and an explicit class
// dispatch for visible-surface Lit evaluation. Null classes use the caller's
// ordinary material path. Source-only: records/images remain in DiffuseBatch.
// Generated SDK expressions are not admitted to this compact dispatch.
std::string assembleRasterDispatchShader(
    std::span<const RasterProgram *const> classes);
} // namespace ovr::mdl
