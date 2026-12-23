// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/mdl/program.h>
#include <string_view>
namespace ovr::mdl {
struct DiffuseShader {
  // Includes its version directive; SDK comments may precede it. Source is
  // preserved verbatim. Append
  // the shared sampler runtime, backend accessors and the stage entry point.
  std::string source;
  ProgramBindings bindings;
};
// Assemble both channels into one relocatable material record and shader class.
// Constants/arguments/resource values are data, never shader specializations.
// Call ovrDiffuseColor(uv, baseWord) or ovrDiffuseOpacity(uv, baseWord); the
// latter is the coverage entry point for depth/shadow/selection passes.
// baseWord must address a 16-byte-aligned record in the argument-word accessor.
// Record header: float3 color, float opacity, uint colorByteOffset,
// uint opacityByteOffset, uint resourceTableBase, uint rasterByteOffset
// (32 bytes). rasterByteOffset is zero for a diffuse-only record; see
// raster_shader.h for its nonzero payload layout.
// Offsets are relative to the record. The uploader sets resourceTableBase;
// common evaluation passes that base explicitly. Generated/compact fallback
// evaluation uses ovrMdlSetResourceBase(uint) to select its metadata table.
// Default table base is zero. Local texture indices and shared snapshots remain
// in bindings.textures. SDK argument bytes follow the header unchanged, then
// aligned common-material or compact evaluation records. The matching shader
// class determines their representation. Keep byte offsets within signed 32-bit
// range. Use the shared shader precision policy. No SDK calls, compilation,
// baking or GPU allocation occur here. Returned resources survive the input's
// destruction.
// A nonempty prefix gives every emitted class helper a distinct GLSL name.
// This is for linking multiple compact classes into one material evaluator;
// generated SDK modules require separate linkage and are rejected.
DiffuseShader assembleDiffuseShader(const DiffuseProgram &);
DiffuseShader assemblePrefixedDiffuseShader(const DiffuseProgram &,
                                            std::string_view prefix);
} // namespace ovr::mdl
