// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <optional>
#include <ovr/mdl/program.h>

namespace ovr::mdl {
// Small ordinary texture transforms, not a general material interpreter.
// Keep the operation order, including V reversals, rather than reassociating
// an affine expression around sampling/cutout boundaries.
enum class UvOperation : uint32_t {
  Multiply,
  Add,
  Subtract,
  ReverseSubtract,
  Divide
};
struct UvAxis {
  struct Step {
    UvOperation operation{};
    float value{};
  };
  uint32_t coordinate{}; // 0/1 = input U/V, 2 = constant
  float constant{};
  std::array<Step, 4> steps{};
  uint32_t count{};
};
enum class TextureSampling : uint32_t { MdlLevelZero, NativeFootprint };
struct CommonLookup {
  CompactSample sample;
  std::array<UvAxis, 2> uv;
  // Optional row-major 2x3 transform of input (U,V,1), applied before the
  // ordered axis operations. Numeric edits remain record data. Ordinary
  // axis-only lookups retain their existing storage and evaluation order.
  std::optional<std::array<std::array<float, 3>, 2>> affine;
  // Native filtering requires a full crop and unit resource gamma. Appended
  // so existing aggregate initializers retain their field order.
  TextureSampling sampling{TextureSampling::MdlLevelZero};
  struct Tile { uint32_t u{}, v{}, texture{}; };
  // Sparse tiles in transformed lookup coordinates; absent tiles return zero.
  // Each tile references an ordinary ProgramBindings image. Full crop only;
  // tile-local filtering clamps edges instead of wrapping into another tile.
  // An engaged empty table is a valid entirely missing texture.
  std::optional<std::vector<Tile>> tiles;
  bool flipTileV{}; // Top-down images; flip only after selecting the authored tile.
};
enum class CommonColorMode : uint32_t {
  TextureTint,
  TextureMask,
  Palette,
  Constant,
  // TextureTint followed by colors[1].rgb addition, before optional clamping.
  TextureScaleBias
};
struct CommonColor {
  CommonColorMode mode{};
  bool clamp{};
  std::optional<CommonLookup> texture, mask;
  std::array<std::array<float, 4>, 5> colors{{{1, 1, 1, 1}}};
  // Palette layers use consecutive RGBA mask channels. A textureLayer less
  // than layerCount replaces that layer's constant color with texture RGB.
  uint32_t layerCount{}, textureLayer{UINT32_MAX};
  std::array<uint32_t, 4> maskChannels{0, 1, 2, 3};
  float desaturation{};
  std::array<float, 3> luminance{.3f, .59f, .11f};
};
enum class CommonScalarMode : uint32_t { Texture, Range, Predicate, Constant };
struct CommonScalar {
  CommonScalarMode mode{};
  CommonLookup lookup;
  uint32_t channel{};
  bool clampInput{}, clampOutput{}, square{}, subtractInput{};
  float low{}, high{1}, threshold{}, inputSubtract{};
  CompactOp comparison{CompactOp::Less};
};
struct CommonNormal {
  CommonLookup lookup;
  bool constant{};
  std::array<float, 3> value{0, 0, 1};
  // Optional RGB scale/bias, in authored tangent space. Preserve all three
  // sampled components; the evaluator reverses Y for the renderer's flipped
  // V coordinates, leaving tangent-frame normalization to the caller. Without
  // this field the existing MDL RG reconstruction remains unchanged.
  // Constant and RGB lookup modes are mutually exclusive.
  std::optional<std::array<std::array<float, 3>, 2>> rgbScaleBias;
  // Prepared normal texture: RGB defaults to .5*mean(unit normal)+.5 and alpha
  // stores normal variance. Retain both through native footprint filtering.
  // Mutually exclusive with constant/RGB expression modes; no image mutation.
  bool preparedMoments{};
  // Prepared RGB decodes as 2*sample+preparedZero. Rebased pyramids allow
  // portable transparent-black sampling with the correct border normal.
  std::array<float,3> preparedZero{-1,-1,-1};
};

// Recognize fully bound, validated expressions using ordinary material
// operations. Unknown forms return nullopt and retain their existing fallback.
// These functions do not compile, evaluate pixels, mutate/rebind the source,
// retain SDK handles, or acquire/decode any image. Lookups address the original
// ProgramBindings, whose owner must outlive a prepared material.
std::optional<CommonLookup> commonLookup(const CompactExpression &,
                                         uint32_t textureNode);
std::optional<CommonColor> commonColor(const CompactExpression &,
                                       const ProgramBindings &);
std::optional<CommonScalar> commonScalar(const CompactExpression &,
                                         const ProgramBindings &);
std::optional<CommonNormal> commonNormal(const CompactExpression &,
                                         const ProgramBindings &);
// Relocatable, validated word records for the fixed common-material shader.
// Numeric values and sampling metadata remain data. Fixed feature choices
// select shared shader classes. Resource indices still address the enclosing
// ProgramBindings texture table.
std::vector<uint32_t> packCommon(const CommonColor &, size_t textureCount);
std::vector<uint32_t> packCommon(const CommonScalar &, size_t textureCount);
std::vector<uint32_t> packCommon(const CommonNormal &, size_t textureCount);

// Data-only preparation for the fixed commonRecordSource evaluator. Constants
// and supported bound expressions share the existing diffuse/raster packet
// layout; unsupported expressions return nullopt and retain their normal
// fallback. Invalid inputs still throw. No SDK calls, pixel evaluation, GLSL
// generation or compilation. Snapshots are already prepared by the caller;
// returned texture owners survive the input. The uploader relocates the root
// resource base after pooling its texture metadata. Original programs and
// parameter node indices remain unchanged.
std::optional<ProgramBindings> prepareCommonRecord(const DiffuseProgram &);
std::optional<ProgramBindings> prepareCommonRecord(const RasterProgram &);
// Shared diffuse entry points for an already packed common record. Resource
// indices address the caller's retained image table. No SDK, image acquisition
// or per-instance source specialization. Uses the ordinary program callbacks.
std::string commonDiffuseShader();
} // namespace ovr::mdl
