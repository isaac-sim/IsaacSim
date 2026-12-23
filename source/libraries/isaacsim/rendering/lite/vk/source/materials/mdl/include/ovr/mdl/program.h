// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/mdl/material.h>
#include <ovr/mdl/compact.h>

namespace ovr::mdl {
// Owned snapshots of original texture pixels, not resampled material channels.
// Rows follow increasing V. Gamma applies to RGB before filtering; alpha is
// linear. Neither storage format requests Vulkan's sRGB transfer function.
enum class ProgramTextureFormat { Rgba8Unorm, Rgba32Float };
struct ProgramImage {
  uint32_t width{}, height{};
  ProgramTextureFormat format{ProgramTextureFormat::Rgba8Unorm};
  std::vector<uint8_t> pixels;
};
struct ProgramTexture {
  // Sampler interpretation is separate from immutable native pixel ownership.
  std::shared_ptr<const ProgramImage> image;
  float gamma{1};
};
struct GlslModule {
  // Complete GLSL 450 source from the SDK, including State and entry-point
  // definitions. Consumers supply the MDL texture-runtime callbacks. No SDK
  // interfaces, transaction names, or argument-block pointers escape here.
  std::string source;
};
struct ProgramBindings {
  // MDL texture indices map directly into this table; index zero is invalid.
  // Within one Runtime, live file-backed snapshots at the same loaded
  // dependency revision share an owned allocation across preparation calls.
  std::vector<std::shared_ptr<const ProgramTexture>> textures;
  // SDK-packed class arguments. Offsets in generated accessors are byte
  // offsets, relative to State.arg_block_offset. Empty when no arguments are needed.
  std::vector<uint8_t> arguments;
};
struct GlslExpression {
  std::shared_ptr<const GlslModule> module;
  std::string entryPoint;
  // Add to the material's argument-buffer base for this callable's State.
  uint32_t argumentOffset{};
};
// GeneratedOnly is a reference/qualification control, not a rendering profile.
enum class ProgramTranslation { CompactPreferred, GeneratedOnly };
struct ProgramValue {
  unsigned components{3}; // 1 = scalar, 3 = RGB/vector
  std::array<float, 4> constant{0, 0, 0, 1};
  std::shared_ptr<const CompactExpression> compact;
  // Both compact and expression null means constant. At most one is populated.
  // Scalar values use constant[0]; other RGB entries
  // have no semantic meaning for a scalar output.
  std::shared_ptr<const GlslExpression> expression;
};
struct ProgramParameter {
  std::string name; // Original source-material argument name.
  // 0 = base color, 1 = opacity; RasterProgram uses 2 + Channel for PBR extras.
  uint32_t channel{};
  uint32_t node{}; // UINT32_MAX means ProgramValue::constant.
};
struct DiffuseProgram {
  // SDK hash for an ordinary program. Rebound programs use a stable
  // "parametric:" recipe digest because no second SDK material is compiled.
  std::string compiledHash;
  uint64_t generation{};
  ProgramBindings bindings;
  ProgramValue baseColor;
  ProgramValue opacity{1, {1, 0, 0, 1}, {}};
  // Compact class parameters can be rebound without another SDK preparation.
  // This metadata is never uploaded. A false flag or an unlisted argument
  // requires the normal SDK path for that variant.
  bool parameterizationSafe{};
  std::vector<ProgramParameter> parameters;
  std::vector<std::string> staticParameters;
  std::vector<std::string> diagnostics;
};
// The general raster profile extends the same base-color/opacity program and
// resource table. A class is admitted only when all requested PBR outputs can
// use constants or compact graphs. The caller explicitly chooses a fallback
// for unsupported definitions; this object does not silently approximate them.
struct RasterProgram : DiffuseProgram {
  ProgramValue normal{3, {0, 0, 1, 1}};
  ProgramValue roughness{1, {.5f, 0, 0, 1}}; // MDL GGX alpha
  ProgramValue metallic{1, {0, 0, 0, 1}};
  ProgramValue emission{3, {0, 0, 0, 1}}; // MDL radiant exitance; divide by pi in shader
  ProgramValue specular{1, {0, 0, 0, 1}};
  ProgramValue coat{1, {0, 0, 0, 1}};
  ProgramValue coatRoughness{1, {.1f, 0, 0, 1}};
  ProgramValue &channel(Channel);
  const ProgramValue &channel(Channel) const;
};
} // namespace ovr::mdl
