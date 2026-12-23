// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <string_view>
namespace ovr::shader {
// Embedded GLSL definitions for UV-only MDL programs; valid in vertex, fragment
// and compute shaders. Append after the SDK-generated GLSL, preserving its bytes.
// The consumer supplies four resource accessors declared by this source:
//   uvec2 ovrMdlTextureSize(int textureIndex);
//   float ovrMdlTextureGamma(int textureIndex);
//   vec4 ovrMdlTexel(int textureIndex, ivec2 position);
//   uint ovrMdlArgumentWord(uint wordIndex);
// Texture indices are material-local MDL indices (zero is invalid). Texels are
// raw, with increasing-V rows; finite positive gamma applies before filtering.
// Argument words contain SDK-packed bytes; offsets include State.arg_block_offset.
// Consumer bindings must provide valid extents, coordinates and buffer ranges.
// Supports static 2D level-zero biquintic filtering, wrap/crop and int/float/bool
// arguments. Mip selection, derivatives, UV tiles and animation are not supported.
// No resource layouts, stage declarations, main(), SDK handles, file access or
// source rewriting. The view remains valid for the library's lifetime.
std::string_view mdlRuntimeSource() noexcept;
// Shared evaluator for validated packCompact() records. Append together with
// mdlRuntimeSource(); call ovrCompactEvaluate(uv, graphBaseWord). This uses the
// same resource accessors, with graph records in ovrMdlArgumentWord(). No stage
// or descriptor layout is imposed. Current evaluator uses level-zero sampling.
std::string_view compactRuntimeSource() noexcept;
// Optional packed-resource adapter shared by shading and coverage passes.
// Implements the texture callbacks above and ovrMdlSetResourceBase(baseEntry).
// Consumer supplies uint ovrMdlResourceWord(uint index) and
// vec4 ovrMdlImageTexel(uint imageIndex, ivec2 position). Resource layout is
// DiffuseResource: image index, width, height, gamma bits. Image index zero is
// valid; UINT32_MAX is invalid. Select the table before evaluating a material.
// Fetch native image values without hardware gamma conversion. No descriptor
// layouts or stage-specific operations; argument access stays with the backend.
std::string_view mdlResourceSource() noexcept;
} // namespace ovr::shader
