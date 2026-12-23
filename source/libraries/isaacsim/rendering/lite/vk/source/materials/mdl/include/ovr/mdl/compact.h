// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>
namespace ovr::mdl {
enum class CompactOp : uint32_t {
  Constant = 0,
  Coordinate = 1,
  Construct = 2,
  Component = 3,
  Add = 4,
  Subtract = 5,
  Multiply = 6,
  Lerp = 7,
  Saturate = 8,
  Texture = 9,
  NormalizedAverage = 10,
  Dot = 11,
  Minimum = 12,
  Maximum = 13,
  Normalize3 = 14,
  Divide = 15,
  SquareRoot = 16,
  Less = 17,
  LessEqual = 18,
  Greater = 19,
  GreaterEqual = 20,
  Equal = 21,
  NotEqual = 22,
  Select = 23
};
struct CompactNode {
  CompactOp op{};
  uint32_t components{1};
  std::array<uint32_t, 4> inputs{};
  std::array<float, 4> value{};
  uint32_t auxiliary{};
};
// Resource slots address the enclosing ProgramBindings::textures table.
// Sampling coordinates come from the texture node's first input. Gamma is
// carried by that owned texture; crop and wrap are properties of the lookup.
struct CompactSample {
  uint32_t texture{}, wrapU{}, wrapV{};
  std::array<float, 2> cropU{0, 1}, cropV{0, 1};
};
struct CompactExpression {
  std::vector<CompactNode> nodes;
  std::vector<CompactSample> samples;
  uint32_t output{};
};
// Validate topology, shape, bounds and finite parameters, then pack 32-bit
// words for compactRuntimeSource() or compactGlsl(). Header: count, output, sample-word offset,
// reserved. Each node: op/width/aux/reserved, four input indices, four float
// bit patterns (12 words). Each sample: texture/wrapU/wrapV/reserved, two crop
// float2 bit patterns (8 words). Offsets are relative to this graph's base.
// Throws on invalid input. No SDK/GPU handles or compilation are involved.
std::vector<uint32_t> packCompact(const CompactExpression &,
                                  size_t textureCount);
// Specialize a fully bound graph: fold finite constant subexpressions, route
// vector constructors/components directly, and remove unreachable nodes and
// samples. Sampling semantics and the source graph are unchanged. Call after
// class-argument rebinding: node indices in ProgramParameter refer to the
// original graph, never to this disposable evaluation graph.
CompactExpression specializeCompact(const CompactExpression &,
                                    size_t textureCount);
// Stage-independent straight-line GLSL for the validated graph topology.
// Uses the same packed words and sampler callbacks as compactRuntimeSource().
// Numeric constants, resource indices, wrap and crop stay in the GPU records;
// equal topology yields equal source across material instances. Callers must
// bind records with this topology and compile with the shared material shader
// precision policy. Source generation does not compile shaders.
std::string compactGlsl(const CompactExpression &, size_t textureCount,
                        std::string_view entryPoint = "ovrCompactEvaluate");
} // namespace ovr::mdl
