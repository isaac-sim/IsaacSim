// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/bound_common.h"
#include "detail/common_shader.h"
#include "detail/glsl_name.h"
#include "detail/shader_assembly.h"
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <ovr/mdl/common.h>
#include <ovr/mdl/diffuse_shader.h>
#include <stdexcept>

namespace ovr::mdl {
detail::MaterialAssembly
detail::assembleDiffuseMaterial(const DiffuseProgram &program,
                                std::string_view prefix, bool emitSource) {
  constexpr size_t headerBytes = 32,
                   limit = std::numeric_limits<int32_t>::max();
  auto require = [](bool ok, const char *message) {
    if (!ok)
      throw std::runtime_error(message);
  };
  require(prefix.empty() || detail::glslIdentifier(prefix),
          "Invalid compact material class prefix");
  const auto name = [prefix](std::string_view suffix) {
    return std::string(prefix) + std::string(suffix);
  };
  require(program.bindings.arguments.size() <= limit - headerBytes &&
              program.bindings.arguments.size() % 4 == 0,
          "Invalid diffuse argument arena");
  MaterialAssembly result;
  if (!emitSource)
    result.layout = "D";
  result.bindings.textures = program.bindings.textures;
  result.bindings.arguments.resize(headerBytes, 0);
  result.bindings.arguments.insert(result.bindings.arguments.end(),
                                   program.bindings.arguments.begin(),
                                   program.bindings.arguments.end());
  auto write = [&](unsigned word, uint32_t value) {
    std::memcpy(result.bindings.arguments.data() + word * 4, &value, 4);
  };
  // Class parameters still address the retained program's original nodes.
  // Specialize only this fully bound evaluation copy, after rebinding.
  ProgramValue color = program.baseColor, opacity = program.opacity;
  for (auto *value : {&color, &opacity})
    if (value->compact)
      value->compact = std::make_shared<const CompactExpression>(
          specializeCompact(*value->compact, program.bindings.textures.size()));
  const ProgramValue *values[]{&color, &opacity};
  std::array<std::vector<uint32_t>, 2> common;
  std::shared_ptr<const GlslModule> module;
  for (unsigned i = 0; i < 2; ++i) {
    const auto &v = *values[i];
    require(v.components == (i ? 1u : 3u) && !(v.compact && v.expression),
            "Invalid diffuse channel");
    if (v.expression) {
      result.commonOnly = false;
      const auto &e = *v.expression;
      require(e.module && !e.module->source.empty() &&
                  detail::glslIdentifier(e.entryPoint),
              "Invalid generated diffuse expression");
      require(e.argumentOffset % 16 == 0 &&
                  (program.bindings.arguments.empty()
                       ? e.argumentOffset == 0
                       : e.argumentOffset < program.bindings.arguments.size()),
              "Invalid generated argument offset");
      require(!module || module == e.module ||
                  module->source == e.module->source,
              "Diffuse generated channels must share a linked module");
      module = e.module;
      write(4 + i, uint32_t(headerBytes + e.argumentOffset));
      if (!emitSource) {
        layoutWord(result.layout, 2);
        layoutText(result.layout, e.entryPoint);
      }
    } else if (v.compact) {
      if (i == 0) {
        if (const auto value = commonColorBound(*v.compact, program.bindings))
          common[i] = packCommon(*value, program.bindings.textures.size());
      } else if (const auto value =
                     commonScalarBound(*v.compact, program.bindings))
        common[i] = packCommon(*value, program.bindings.textures.size());
      const auto words =
          common[i].empty()
              ? packCompact(*v.compact, program.bindings.textures.size())
              : common[i];
      result.commonOnly &= !common[i].empty();
      require(v.compact->nodes[v.compact->output].components == v.components,
              "Compact diffuse output width mismatch");
      for (const auto &sample : v.compact->samples)
        require(bool(program.bindings.textures[sample.texture]),
                "Missing compact texture snapshot");
      const auto offset = (result.bindings.arguments.size() + 15) & ~size_t(15);
      require(offset <= limit && words.size() * 4 <= limit - offset,
              "Diffuse record exceeds shader offset range");
      result.bindings.arguments.resize(offset + words.size() * 4, 0);
      std::memcpy(result.bindings.arguments.data() + offset, words.data(),
                  words.size() * 4);
      write(4 + i, uint32_t(offset));
      if (!emitSource) {
        layoutWord(result.layout, common[i].empty() ? 1 : 3);
        if (common[i].empty())
          compactLayout(result.layout, *v.compact);
        else
          layoutText(result.layout, commonShaderLayout(i ? CommonKind::Scalar
                                                         : CommonKind::Color,
                                                       common[i]));
      }
    } else {
      for (unsigned c = 0; c < v.components; ++c) {
        require(std::isfinite(v.constant[c]), "Non-finite diffuse constant");
        write(i ? 3 : c, std::bit_cast<uint32_t>(v.constant[c]));
      }
      if (!emitSource)
        layoutWord(result.layout, 0);
    }
  }
  require(prefix.empty() || !module,
          "Generated MDL source cannot join compact material dispatch");
  if (!emitSource) {
    if (module)
      layoutText(result.layout, module->source);
    return result;
  }
  result.source = module ? module->source : "#version 450\n";
  result.source += R"(
uint ovrMdlArgumentWord(uint wordIndex);
void ovrMdlSetResourceBase(uint resourceTableBase);
)";
  if (module)
    result.source += R"(
State ovrDiffuseState(vec2 uv,uint byteOffset) {
 return State(vec3(0,0,1),vec3(0,0,1),vec3(0),0,
  vec3[1](vec3(uv,0)),vec3[1](vec3(1,0,0)),vec3[1](vec3(0,1,0)),
  0,mat4(1),mat4(1),0,1,int(byteOffset));
}
)";
  if (!common[0].empty() || !common[1].empty()) {
    result.source += commonShaderPreamble();
    result.commonIncluded = true;
  }
  for (unsigned i = 0; i < 2; ++i) {
    const auto &v = *values[i];
    const std::string compactName =
        name(i ? "ovrCompactOpacity" : "ovrCompactColor");
    const std::string commonName =
        name(i ? "ovrCommonOpacity" : "ovrCommonColor");
    if (v.compact && common[i].empty())
      result.source += compactGlsl(*v.compact, program.bindings.textures.size(),
                                   compactName);
    else if (!common[i].empty())
      result.source += commonShader(i ? CommonKind::Scalar : CommonKind::Color,
                                    common[i], commonName);
    result.source += std::string(i ? "float " : "vec3 ") +
                     name(i ? "ovrDiffuseOpacity" : "ovrDiffuseColor") +
                     "(vec2 uv,uint base) {\n";
    if (v.compact || v.expression) {
      if (common[i].empty())
        result.source +=
            " ovrMdlSetResourceBase(ovrMdlArgumentWord(base+6u));\n";
      const auto offset =
          "ovrMdlArgumentWord(base+" + std::to_string(4 + i) + "u)";
      if (!common[i].empty())
        result.source += " return " + commonName + "(uv,base+" + offset +
                         "/4u,ovrMdlArgumentWord(base+6u));\n";
      else if (v.compact)
        result.source += " return " + compactName + "(uv,base+" + offset +
                         "/4u)" + (i ? ".x" : ".rgb") + ";\n";
      else {
        // Some SDK callables take State inout. A constructor/function result
        // is not a GLSL l-value. Each channel gets its own writable state so
        // callable-local mutations cannot leak into another channel.
        result.source += " State state=ovrDiffuseState(uv,base*4u+" + offset + ");\n";
        result.source += " return " + v.expression->entryPoint + "(state);\n";
      }
    } else if (i)
      result.source +=
          " return uintBitsToFloat(ovrMdlArgumentWord(base+3u));\n";
    else
      result.source +=
          " return "
          "uintBitsToFloat(uvec3(ovrMdlArgumentWord(base),ovrMdlArgumentWord("
          "base+1u),ovrMdlArgumentWord(base+2u)));\n";
    result.source += "}\n";
  }
  result.source += "vec4 " + name("ovrDiffuse") +
                   "(vec2 uv,uint base) { return vec4(" +
                   name("ovrDiffuseColor") + "(uv,base)," +
                   name("ovrDiffuseOpacity") + "(uv,base)); }\n";
  return result;
}
DiffuseShader assemblePrefixedDiffuseShader(const DiffuseProgram &program,
                                            std::string_view prefix) {
  return detail::assembleDiffuseMaterial(program, prefix, true);
}
DiffuseShader assembleDiffuseShader(const DiffuseProgram &program) {
  return assemblePrefixedDiffuseShader(program, {});
}
} // namespace ovr::mdl
