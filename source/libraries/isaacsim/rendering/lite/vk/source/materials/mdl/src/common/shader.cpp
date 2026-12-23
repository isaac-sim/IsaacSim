// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "../detail/common_shader.h"
#include "../detail/glsl_name.h"
#include "../detail/shader_assembly.h"
#include "common_material_source.h"
#include <array>
#include <ovr/detail/material_record_layout.h>
#include <ovr/mdl/common.h>
#include <stdexcept>

namespace ovr::mdl::detail {
namespace {
std::vector<uint32_t> lookups(CommonKind kind,
                              std::span<const uint32_t> words) {
  if (kind == CommonKind::Color)
    return {words[2], words[3]};
  const bool constant = kind == CommonKind::Normal
                            ? words[0] == OVR_COMMON_NORMAL_CONSTANT
                            : words[0] == uint32_t(CommonScalarMode::Constant);
  return {constant ? 0u : 8u};
}
std::string axis(uint32_t header, std::string_view offset, std::string_view uv) {
  const uint32_t coordinate = header & 3u, count = (header >> 2u) & 7u;
  const auto word = [offset](uint32_t at) {
    return "uintBitsToFloat(ovrMdlArgumentWord(" + std::string(offset) + "+" +
           std::to_string(at) + "u))";
  };
  std::string value =
      coordinate < 2u ? std::string(uv) + (coordinate ? ".y" : ".x") : word(1);
  for (uint32_t i = 0; i < count; ++i) {
    const auto parameter = word(2 + i);
    constexpr std::array names{
        "ovrCommonUvMultiply", "ovrCommonUvAdd", "ovrCommonUvSubtract",
        "ovrCommonUvReverseSubtract", "ovrCommonUvDivide"};
    value = std::string(names.at((header >> (5 + 3 * i)) & 7u)) + "(" + value +
            "," + parameter + ")";
  }
  return value;
}
} // namespace

std::string commonShaderLayout(CommonKind kind,
                               std::span<const uint32_t> words) {
  std::string result;
  layoutWord(result, uint32_t(kind));
  // Headers contain only immutable operations, components and record offsets.
  // Constants, texture identities, sampling parameters and UV operands remain
  // record data. Every header choice used by source emission belongs here.
  const size_t headerWords = kind == CommonKind::Color    ? 8
                             : kind == CommonKind::Scalar ? 4
                                                          : 1;
  for (size_t i = 0; i < headerWords; ++i)
    layoutWord(result, words[i]);
  for (const auto offset : lookups(kind, words)) {
    layoutWord(result, offset != 0);
    if (offset) {
      layoutWord(result, words[offset + 3]);
      layoutWord(result, words[offset + 8]);
      layoutWord(result, words[offset + 14]);
    }
  }
  return result;
}

std::string commonShader(CommonKind kind, std::span<const uint32_t> words,
                         std::string_view name) {
  if (!glslIdentifier(name))
    throw std::invalid_argument("Invalid common material entry point");
  const auto offsets = lookups(kind, words);
  std::string result =
      std::string(kind == CommonKind::Scalar ? "float " : "vec3 ") +
      std::string(name) + "(vec2 uv,uint at,uint resourceBase) {\n";
  for (uint32_t i = 0; i < offsets.size(); ++i) {
    const auto offset = offsets[i];
    const auto label = "lookup" + std::to_string(i);
    if (!offset) {
      result += " OvrCommonCoordinates " + label + "Uv=ovrCommonCoordinates(uv);\n";
      continue;
    }
    const auto at = "at+" + std::to_string(offset) + "u";
    result += " uint " + label + "=" + at + ";\n";
    if (words[offset + 3] & OVR_COMMON_LOOKUP_NATIVE) {
      result += " OvrCommonCoordinates " + label +
                "Uv=ovrCommonUv(OVR_COMMON_COORDINATES(uv)," + label + ");\n" +
                " " + label + "Uv.nativeFilter=true;\n";
      continue;
    }
    std::string coordinates = "uv";
    if (words[offset + 3] & OVR_COMMON_LOOKUP_AFFINE) {
      coordinates = label + "Source";
      result += " vec2 " + coordinates + "=ovrCommonAffineUv(uv," + label + ");\n";
    }
    result += " OvrCommonCoordinates " + label + "Uv=ovrCommonCoordinates(vec2(" +
              axis(words[offset + 8], label + "+8u", coordinates) + "," +
              axis(words[offset + 14], label + "+14u", coordinates) + "));\n";
  }
  const auto literal = [](uint32_t value) {
    return std::to_string(value) + "u";
  };
  const auto header = [&](uint32_t index) { return literal(words[index]); };
  if (kind == CommonKind::Color) {
    switch (CommonColorMode(words[0])) {
    case CommonColorMode::TextureTint:
      result += " return ovrCommonColorTint(lookup0Uv,at,resourceBase," +
                header(1) + "," + header(2) + "," + header(4);
      break;
    case CommonColorMode::TextureScaleBias:
      result += " return ovrCommonColorScaleBias(lookup0Uv,at,resourceBase," +
                header(1) + "," + header(2) + "," + header(4);
      break;
    case CommonColorMode::TextureMask:
      result +=
          " return ovrCommonColorMask(lookup0Uv,lookup1Uv,at,resourceBase," +
          header(1) + "," + header(2) + "," + header(3) + "," + header(4);
      break;
    case CommonColorMode::Palette:
      result += " vec3 value=ovrCommonFloats(at+" + header(4) + ").rgb;\n";
      result += " vec4 mask=ovrCommonLookup(lookup1Uv,at+" + header(3) +
                ",resourceBase);\n";
      for (uint32_t i = 0; i < words[5]; ++i)
        result += " value=ovrCommonPaletteLayer(value,mask,lookup0Uv,at,"
                  "resourceBase," +
                  header(2) + "," + header(4) + "," + literal(i) + "," +
                  header(6) + "," + literal((words[7] >> (2 * i)) & 3u) +
                  ");\n";
      result += " return ovrCommonColorFinish(value," + header(1);
      break;
    case CommonColorMode::Constant:
      result +=
          " return ovrCommonColorConstant(at," + header(1) + "," + header(4);
      break;
    }
  } else if (kind == CommonKind::Scalar) {
    const auto mode = CommonScalarMode(words[0]);
    if (mode == CommonScalarMode::Constant)
      result += " return ovrCommonScalarConstant(at";
    else {
      const auto name =
          mode == CommonScalarMode::Texture ? "ovrCommonScalarTexture"
          : mode == CommonScalarMode::Range ? "ovrCommonScalarRange"
                                            : "ovrCommonScalarPredicate";
      result += std::string(" return ") + name + "(lookup0Uv,at,resourceBase," +
                header(1) + "," + header(2);
      if (mode == CommonScalarMode::Predicate)
        result += "," + header(3);
    }
  } else {
    result += " return ovrCommonNormalValue(lookup0Uv,at,resourceBase," +
              std::to_string(words[0]) + "u";
  }
  result += ");\n}\n";
  return result;
}

std::string_view commonShaderPreamble() {
  static const std::string source = std::string(R"(
#ifndef OVR_COMMON_MDL_ADAPTER_SOURCE
#define OVR_COMMON_MDL_ADAPTER_SOURCE
uint ovrMdlArgumentWord(uint at);
uint ovrMdlResourceWord(uint at);
vec4 ovrMdlImageTexel(uint image,ivec2 position);
uint ovrCommonWord(uint at) {return ovrMdlArgumentWord(at);}
uint ovrCommonResourceWord(uint at) {return ovrMdlResourceWord(at);}
vec4 ovrCommonImageTexel(uint image,ivec2 p) {return ovrMdlImageTexel(image,p);}
#endif
)") + std::string(commonMaterialSource);
  return source;
}
} // namespace ovr::mdl::detail

namespace ovr::mdl {
std::string commonDiffuseShader() {
  return "#version 450\n" + std::string(detail::commonShaderPreamble()) + R"(
vec3 ovrDiffuseColor(vec2 uv,uint base) {
    uint offset=ovrCommonWord(base+OVR_MATERIAL_COLOR_OFFSET);
    return offset==0u ? ovrCommonFloats(base).rgb :
        ovrCommonColorRecord(OVR_COMMON_COORDINATES(uv),base+offset/4u,
                            ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
}
float ovrDiffuseOpacity(vec2 uv,uint base) {
    uint offset=ovrCommonWord(base+OVR_MATERIAL_OPACITY_OFFSET);
    return offset==0u ? uintBitsToFloat(ovrCommonWord(base+3u)) :
        ovrCommonScalarRecord(OVR_COMMON_COORDINATES(uv),base+offset/4u,
                             ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
}
)";
}
} // namespace ovr::mdl
