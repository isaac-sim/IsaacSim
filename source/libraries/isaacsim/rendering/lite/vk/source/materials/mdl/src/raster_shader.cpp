// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/bound_common.h"
#include "detail/common_shader.h"
#include "detail/shader_assembly.h"
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <ovr/mdl/common.h>
#include <ovr/mdl/raster_shader.h>
#include <stdexcept>
#include <string>

namespace ovr::mdl {
detail::MaterialAssembly
detail::assembleRasterMaterial(const RasterProgram &program,
                               std::string_view prefix, bool emitSource) {
  constexpr size_t channelCount = 7, channelBytes = 32;
  constexpr size_t limit = std::numeric_limits<int32_t>::max();
  constexpr std::array channels{Channel::Normal,       Channel::Roughness,
                                Channel::Metallic,     Channel::Emission,
                                Channel::Specular,     Channel::Coat,
                                Channel::CoatRoughness};
  constexpr std::array names{"Normal",       "Roughness", "Metallic",
                             "Emission",     "Specular",  "Coat",
                             "CoatRoughness"};
  auto result = assembleDiffuseMaterial(program, prefix, emitSource);
  if (!emitSource)
    result.layout += 'R';
  auto &bytes = result.bindings.arguments;
  auto appendAt = [&](size_t offset, size_t count) {
    if (offset > limit || count > limit - offset)
      throw std::length_error(
          "Raster material record exceeds shader offset range");
    bytes.resize(offset + count, 0);
  };
  auto write = [&](size_t byteOffset, uint32_t value) {
    std::memcpy(bytes.data() + byteOffset, &value, sizeof(value));
  };
  const size_t table = (bytes.size() + 15) & ~size_t(15);
  appendAt(table, channelCount * channelBytes);
  write(28, uint32_t(table));
  for (size_t index = 0; index < channels.size(); ++index) {
    auto value = program.channel(channels[index]);
    const unsigned width = channels[index] == Channel::Normal ||
                                   channels[index] == Channel::Emission
                               ? 3u
                               : 1u;
    if (value.components != width || value.expression)
      throw std::runtime_error(
          "Raster channel has unsupported width or generated expression");
    if (value.compact)
      value.compact = std::make_shared<const CompactExpression>(
          specializeCompact(*value.compact, program.bindings.textures.size()));
    const size_t entry = table + index * channelBytes;
    for (unsigned component = 0; component < 4; ++component) {
      if (!std::isfinite(value.constant[component]))
        throw std::runtime_error("Non-finite raster material constant");
      write(entry + component * 4,
            std::bit_cast<uint32_t>(value.constant[component]));
    }
    const std::string name = names[index];
    std::vector<uint32_t> common;
    const auto commonKind = width == 1 ? CommonKind::Scalar
                            : channels[index] == Channel::Normal
                                ? CommonKind::Normal
                                : CommonKind::Color;
    if (value.compact) {
      if (channels[index] == Channel::Normal) {
        if (const auto recognized =
                commonNormalBound(*value.compact, program.bindings))
          common = packCommon(*recognized, program.bindings.textures.size());
      } else if (width == 3) {
        if (const auto recognized =
                commonColorBound(*value.compact, program.bindings))
          common = packCommon(*recognized, program.bindings.textures.size());
      } else if (const auto recognized =
                     commonScalarBound(*value.compact, program.bindings))
        common = packCommon(*recognized, program.bindings.textures.size());
      const auto words =
          common.empty()
              ? packCompact(*value.compact, program.bindings.textures.size())
              : common;
      result.commonOnly &= !common.empty();
      if (value.compact->nodes[value.compact->output].components != width)
        throw std::runtime_error("Compact raster output width mismatch");
      for (const auto &sample : value.compact->samples)
        if (!program.bindings.textures.at(sample.texture))
          throw std::runtime_error("Missing compact raster texture snapshot");
      const size_t graph = (bytes.size() + 15) & ~size_t(15);
      appendAt(graph, words.size() * sizeof(uint32_t));
      std::memcpy(bytes.data() + graph, words.data(),
                  words.size() * sizeof(uint32_t));
      write(entry + 16, uint32_t(graph));
      if (emitSource) {
        if (common.empty())
          result.source +=
              compactGlsl(*value.compact, program.bindings.textures.size(),
                          std::string(prefix) + "ovrRasterGraph" + name);
        else {
          if (!result.commonIncluded) {
            result.source += commonShaderPreamble();
            result.commonIncluded = true;
          }
          result.source +=
              commonShader(commonKind, common,
                           std::string(prefix) + "ovrRasterGraph" + name);
        }
      } else {
        layoutWord(result.layout, common.empty() ? 1 : 3);
        if (common.empty())
          compactLayout(result.layout, *value.compact);
        else
          layoutText(result.layout, commonShaderLayout(commonKind, common));
      }
    } else if (!emitSource) {
      layoutWord(result.layout, 0);
    }
    if (!emitSource)
      continue;
    result.source += std::string(width == 3 ? "vec3 " : "float ") +
                     std::string(prefix) + "ovrRaster" + name +
                     "(vec2 uv,uint base) {\n" +
                     " uint at=base+ovrMdlArgumentWord(base+7u)/4u+" +
                     std::to_string(index * 8) + "u;\n";
    if (value.compact) {
      if (common.empty())
        result.source +=
            " ovrMdlSetResourceBase(ovrMdlArgumentWord(base+6u));\n";
      result.source +=
          std::string(" return ") + std::string(prefix) + "ovrRasterGraph" +
          name + "(uv,base+ovrMdlArgumentWord(at+4u)/4u" +
          (common.empty() ? ")" : ",ovrMdlArgumentWord(base+6u))") +
          (common.empty() ? (width == 3 ? ".xyz;\n" : ".x;\n") : ";\n");
    } else if (width == 3) {
      result.source +=
          " return uintBitsToFloat(uvec3(ovrMdlArgumentWord(at),"
          "ovrMdlArgumentWord(at+1u),ovrMdlArgumentWord(at+2u)));\n";
    } else {
      result.source += " return uintBitsToFloat(ovrMdlArgumentWord(at));\n";
    }
    result.source += "}\n";
  }
  return result;
}
DiffuseShader assemblePrefixedRasterShader(const RasterProgram &program,
                                           std::string_view prefix) {
  return detail::assembleRasterMaterial(program, prefix, true);
}
DiffuseShader assembleRasterShader(const RasterProgram &program) {
  return assemblePrefixedRasterShader(program, {});
}
} // namespace ovr::mdl
