// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace ovr::mdl {
enum class ValueKind {
  Boolean,
  Integer,
  Float,
  Double,
  Color,
  Vector,
  String,
  Enum,
  Texture,
  Unsupported
};
struct Parameter {
  std::string name;
  ValueKind kind{ValueKind::Unsupported};
  unsigned components{1};
  std::vector<std::string> enumValues;
};
struct MaterialSource;
struct Argument {
  ValueKind kind{ValueKind::Float};
  std::vector<double> numbers;
  std::string text; // string, enum symbol, or resolved texture filename
  float gamma{};    // 0 = use image metadata / SDK default
  std::shared_ptr<MaterialSource> call; // typed MDL function connection
};
struct MaterialSource {
  // Absolute module filename or fully-qualified MDL module name.
  std::string module;
  std::string definition;
  std::map<std::string, Argument> arguments;
};
struct BakeOptions {
  std::uint32_t resolution{512};
  std::uint32_t samples{4};
  float metersPerSceneUnit{1};
  float animationTime{};
  // Explicit approximation: evaluate potential normal/time dependencies in
  // the baker's canonical tangent frame at animationTime, with diagnostics.
  bool allowStaticState{false};
  // Evaluate only the exact base-color and cutout-opacity outputs for minimal
  // viewport shading. Other channels keep defaults; compile again with false
  // before PBR use. Compilation, distillation and profile validation still run.
  bool baseColorOpacityOnly{false};
};
// Roughness channels contain MDL GGX alpha. Raster perceptual roughness is
// sqrt(alpha).
enum class Channel : unsigned {
  BaseColor,
  Normal,
  Roughness,
  Metallic,
  Emission,
  Opacity,
  Specular,
  Coat,
  CoatRoughness,
  Count
};
struct BakedValue {
  std::array<float, 4> constant{};
  std::uint32_t width{}, height{};
  // Linear floating point RGBA, bottom row first, tangent-space normal in
  // [-1,1]. Empty pixels means the value is uniform. No borrowed SDK memory.
  std::shared_ptr<const std::vector<float>> storage;
  std::array<float, 4> scale{1, 1, 1, 1};
  // Extrema of unscaled RGB pixels, computed while copying baked image data.
  std::array<float, 3> pixelMin{}, pixelMax{};
  bool pixelBoundsValid{};
  std::uint64_t imageId{};
  std::span<const float> pixels() const {
    return storage ? std::span<const float>(*storage)
                   : std::span<const float>();
  }
};
struct MaterialArtifact {
  std::string compiledHash;
  std::uint64_t
      generation{}; // unique prepared artifact, including resource reloads
  std::array<BakedValue, static_cast<unsigned>(Channel::Count)> values;
  std::vector<std::string> diagnostics;
  const BakedValue &operator[](Channel channel) const {
    return values.at(static_cast<unsigned>(channel));
  }
};
} // namespace ovr::mdl
