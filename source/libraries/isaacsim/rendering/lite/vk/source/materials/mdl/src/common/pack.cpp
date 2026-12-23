// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <bit>
#include <algorithm>
#include <cmath>
#include <ovr/detail/material_record_layout.h>
#include <ovr/mdl/common.h>
#include <stdexcept>

namespace ovr::mdl {
namespace {
static_assert(uint32_t(UvOperation::Multiply) == OVR_COMMON_UV_MULTIPLY &&
              uint32_t(UvOperation::Add) == OVR_COMMON_UV_ADD &&
              uint32_t(UvOperation::Subtract) == OVR_COMMON_UV_SUBTRACT &&
              uint32_t(UvOperation::ReverseSubtract) ==
                  OVR_COMMON_UV_REVERSE_SUBTRACT &&
              uint32_t(UvOperation::Divide) == OVR_COMMON_UV_DIVIDE);
static_assert(uint32_t(CommonColorMode::TextureTint) == OVR_COMMON_COLOR_TINT &&
              uint32_t(CommonColorMode::TextureMask) == OVR_COMMON_COLOR_MASK &&
              uint32_t(CommonColorMode::Palette) == OVR_COMMON_COLOR_PALETTE &&
              uint32_t(CommonColorMode::Constant) == OVR_COMMON_COLOR_CONSTANT &&
              uint32_t(CommonColorMode::TextureScaleBias) == OVR_COMMON_COLOR_SCALE_BIAS);
static_assert(
    uint32_t(CommonScalarMode::Texture) == OVR_COMMON_SCALAR_TEXTURE &&
    uint32_t(CommonScalarMode::Range) == OVR_COMMON_SCALAR_RANGE &&
    uint32_t(CommonScalarMode::Predicate) == OVR_COMMON_SCALAR_PREDICATE &&
    uint32_t(CommonScalarMode::Constant) == OVR_COMMON_SCALAR_CONSTANT);
static_assert(uint32_t(CompactOp::Less) == OVR_COMMON_LESS &&
              uint32_t(CompactOp::LessEqual) == OVR_COMMON_LESS_EQUAL &&
              uint32_t(CompactOp::Greater) == OVR_COMMON_GREATER &&
              uint32_t(CompactOp::GreaterEqual) == OVR_COMMON_GREATER_EQUAL &&
              uint32_t(CompactOp::Equal) == OVR_COMMON_EQUAL &&
              uint32_t(CompactOp::NotEqual) == OVR_COMMON_NOT_EQUAL);
void require(bool ok) {
  if (!ok)
    throw std::invalid_argument("Invalid common material record");
}
void append(std::vector<uint32_t> &out, float value) {
  require(std::isfinite(value));
  out.push_back(std::bit_cast<uint32_t>(value));
}
void lookup(std::vector<uint32_t> &out, const CommonLookup &value,
            size_t count) {
  const auto &s = value.sample;
  require(!value.flipTileV || value.tiles.has_value());
  require((value.tiles || (s.texture > 0 && s.texture < count)) && s.wrapU < 4 && s.wrapV < 4);
  require(value.sampling <= TextureSampling::NativeFootprint);
  const bool native = value.sampling == TextureSampling::NativeFootprint;
  // Native filtering addresses complete image views. MDL sub-image crops keep
  // their existing evaluator rather than filtering across a crop boundary.
  require((!native && !value.tiles) || (s.cropU == std::array<float,2>{0,1} &&
                      s.cropV == std::array<float,2>{0,1}));
  out.insert(out.end(), {s.texture, s.wrapU, s.wrapV,
                        (value.affine ? OVR_COMMON_LOOKUP_AFFINE : 0u) |
                        (native ? OVR_COMMON_LOOKUP_NATIVE : 0u) |
                        (value.tiles ? OVR_COMMON_LOOKUP_TILED : 0u) |
                        (value.flipTileV ? OVR_COMMON_LOOKUP_TILE_FLIP_V : 0u)});
  for (auto crop : {s.cropU, s.cropV})
    for (float v : crop)
      append(out, v);
  for (const auto &axis : value.uv) {
    require(axis.coordinate < 3 && axis.count <= OVR_COMMON_UV_STEPS);
    uint32_t header = axis.coordinate | axis.count << 2;
    for (unsigned i = 0; i < axis.count; ++i) {
      const auto &step = axis.steps[i];
      require(step.operation <= UvOperation::Divide &&
              (step.operation != UvOperation::Divide || step.value != 0));
      header |= uint32_t(step.operation) << (5 + 3 * i);
    }
    out.push_back(header);
    append(out, axis.constant);
    for (const auto &step : axis.steps)
      append(out, step.value);
  }
  if (value.affine)
    for (const auto &row : *value.affine) {
      for (float v : row)
        append(out, v);
      out.push_back(0);
    }
  if (value.tiles) {
    auto tiles = *value.tiles;
    require(tiles.size() <= UINT32_MAX / 2);
    for (const auto& tile : tiles)
      require(tile.u < 65536 && tile.v < 65536 && tile.texture > 0 && tile.texture < count);
    const auto key = [](const auto& tile) { return tile.v * 65536u + tile.u; };
    std::sort(tiles.begin(), tiles.end(), [&](const auto& a, const auto& b) { return key(a)<key(b); });
    out.push_back(uint32_t(tiles.size()));
    for (size_t i=0;i<tiles.size();++i) {
      require(!i || key(tiles[i-1]) != key(tiles[i]));
      out.push_back(key(tiles[i])); out.push_back(tiles[i].texture);
    }
  }
}
uint32_t offset(const std::vector<uint32_t> &out) {
  return uint32_t(out.size());
}
} // namespace
std::vector<uint32_t> packCommon(const CommonColor &value,
                                 size_t textureCount) {
  require(value.mode <= CommonColorMode::TextureScaleBias && value.layerCount <= 4 &&
          (value.mode != CommonColorMode::TextureScaleBias || value.texture) &&
          (value.mode != CommonColorMode::Palette ||
           (value.layerCount > 0 && value.mask)) &&
          (value.mode != CommonColorMode::TextureMask ||
           (value.texture && value.mask)) &&
          (value.textureLayer == UINT32_MAX ||
           (value.mode == CommonColorMode::Palette &&
            value.textureLayer < value.layerCount && value.texture)));
  uint32_t channels = 0;
  for (unsigned i = 0; i < value.layerCount; ++i) {
    require(value.maskChannels[i] < 4);
    channels |= value.maskChannels[i] << (2 * i);
  }
  std::vector<uint32_t> out{
      uint32_t(value.mode), uint32_t(value.clamp), 0,       0, 8,
      value.layerCount,     value.textureLayer,    channels};
  const unsigned colors =
      value.mode == CommonColorMode::Palette ? value.layerCount + 1 :
      value.mode == CommonColorMode::TextureScaleBias ? 2 : 1;
  for (unsigned i = 0; i < colors; ++i)
    for (float v : value.colors[i])
      append(out, v);
  // Desaturation stays a uniform parameter, not a shader specialization.
  out[1] |= offset(out) << 1;
  for (float v : value.luminance)
    append(out, v);
  append(out, value.desaturation);
  if (value.texture) {
    out[2] = offset(out);
    lookup(out, *value.texture, textureCount);
  }
  if (value.mask) {
    out[3] = offset(out);
    lookup(out, *value.mask, textureCount);
  }
  return out;
}
std::vector<uint32_t> packCommon(const CommonScalar &value,
                                 size_t textureCount) {
  require(value.mode <= CommonScalarMode::Constant && value.channel < 4 &&
          (value.mode != CommonScalarMode::Predicate ||
           (value.comparison >= CompactOp::Less &&
            value.comparison <= CompactOp::NotEqual)));
  const uint32_t flags =
      uint32_t(value.clampInput) | uint32_t(value.clampOutput) << 1 |
      uint32_t(value.square) << 2 | uint32_t(value.subtractInput) << 3;
  std::vector<uint32_t> out{uint32_t(value.mode), flags, value.channel,
                            uint32_t(value.comparison)};
  append(out, value.low);
  append(out, value.high);
  append(out, value.threshold);
  append(out, value.inputSubtract);
  if (value.mode != CommonScalarMode::Constant)
    lookup(out, value.lookup, textureCount);
  return out;
}
std::vector<uint32_t> packCommon(const CommonNormal &value,
                                 size_t textureCount) {
  require(!value.constant || !value.rgbScaleBias);
  require(!value.preparedMoments || (!value.constant && !value.rgbScaleBias &&
      value.lookup.sampling == TextureSampling::NativeFootprint));
  if(value.preparedMoments)
    for(float v:value.preparedZero)require(std::abs(v)<=1.f);
  const uint32_t mode=value.constant ? OVR_COMMON_NORMAL_CONSTANT :
      value.rgbScaleBias ? OVR_COMMON_NORMAL_RGB :
      value.preparedMoments ? OVR_COMMON_NORMAL_MOMENTS : OVR_COMMON_NORMAL_RECONSTRUCTED;
  std::vector<uint32_t> out{mode};
  // RGB mode uses the existing header's otherwise unused words. Coefficients
  // remain numeric record data, not shader-specialization keys.
  for (float v : value.rgbScaleBias ? (*value.rgbScaleBias)[1] : std::array<float,3>{})
    append(out, v);
  for (float v : value.rgbScaleBias ? (*value.rgbScaleBias)[0] :
       value.preparedMoments ? value.preparedZero : value.value)
    append(out, v);
  append(out, 0.f);
  if (!value.constant)
    lookup(out, value.lookup, textureCount);
  return out;
}
} // namespace ovr::mdl
