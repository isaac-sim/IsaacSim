// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/glsl_name.h"
#include <locale>
#include <ovr/mdl/compact.h>
#include <sstream>
#include <stdexcept>

namespace ovr::mdl {
std::string compactGlsl(const CompactExpression &graph, size_t textureCount,
                        std::string_view entryPoint) {
  if (!detail::glslIdentifier(entryPoint))
    throw std::invalid_argument("Invalid compact GLSL entry point");
  const std::string words = entryPoint == "ovrCompactEvaluate"
                                ? "ovrCompactWords"
                                : std::string(entryPoint) + "Words";
  // Reuse the upload validator. Source depends on topology, never instance
  // data.
  (void)packCompact(graph, textureCount);
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << R"(uint ovrMdlArgumentWord(uint wordIndex);
vec4 tex_lookup_float4_2d(int tex,vec2 coord,int wu,int wv,vec2 cu,vec2 cv,float frame);
)" << "uvec4 "
      << words << R"((uint at) {
 return uvec4(ovrMdlArgumentWord(at),ovrMdlArgumentWord(at+1),
              ovrMdlArgumentWord(at+2),ovrMdlArgumentWord(at+3));
}
)" << "vec4 "
      << entryPoint << R"((vec2 uv,uint base) {
)";
  for (size_t i = 0; i < graph.nodes.size(); ++i) {
    const auto &node = graph.nodes[i];
    const std::string v = "v" + std::to_string(i);
    auto input = [&](unsigned n) {
      return "v" + std::to_string(node.inputs[n]);
    };
    std::string expression;
    switch (node.op) {
    case CompactOp::Constant:
      expression = "uintBitsToFloat(" + words + "(base+" +
                   std::to_string(12 + 12 * i) + "u))";
      break;
    case CompactOp::Coordinate:
      expression = "vec4(uv,0,0)";
      break;
    case CompactOp::Construct:
      expression = input(0);
      break;
    case CompactOp::Component:
      expression =
          "vec4(" + input(0) + "[" + std::to_string(node.auxiliary) + "])";
      break;
    case CompactOp::Add:
      expression = input(0) + "+" + input(1);
      break;
    case CompactOp::Subtract:
      expression = input(0) + "-" + input(1);
      break;
    case CompactOp::Multiply:
      expression = input(0) + "*" + input(1);
      break;
    case CompactOp::Divide:
      expression = input(0) + "/" + input(1);
      break;
    case CompactOp::Lerp:
      expression =
          input(0) + "*(1-" + input(2) + ")+" + input(1) + "*" + input(2);
      break;
    case CompactOp::Saturate:
      expression = "clamp(" + input(0) + ",0,1)";
      break;
    case CompactOp::Texture:
      out << " uvec4 s" << i << "=" << words << "(base+"
          << 4 + 12 * graph.nodes.size() + 8 * node.auxiliary << "u);\n"
          << " vec4 c" << i << "=uintBitsToFloat(" << words << "(base+"
          << 8 + 12 * graph.nodes.size() + 8 * node.auxiliary << "u));\n";
      expression = "tex_lookup_float4_2d(int(s" + std::to_string(i) + ".x)," +
                   input(0) + ".xy,int(s" + std::to_string(i) + ".y),int(s" +
                   std::to_string(i) + ".z),c" + std::to_string(i) + ".xy,c" +
                   std::to_string(i) + ".zw,0)";
      break;
    case CompactOp::NormalizedAverage: {
      const auto a = "a" + std::to_string(i), b = "b" + std::to_string(i);
      out << " float " << a << "=clamp(" << input(0) << ".x,0,1)," << b
          << "=clamp(" << input(2) << ".x,0,1);\n";
      expression = a + "+" + b + ">0.00001 ? (" + a + "*" + input(1) + "+" + b +
                   "*" + input(3) + ")/(" + a + "+" + b + ") : vec4(0)";
      break;
    }
    case CompactOp::Dot:
      out << " float d" << i << "=0;\n";
      for (unsigned c = 0; c < graph.nodes[node.inputs[0]].components; ++c)
        out << " d" << i << "+=" << input(0) << "[" << c << "]*" << input(1)
            << "[" << c << "];\n";
      expression = "vec4(d" + std::to_string(i) + ")";
      break;
    case CompactOp::Minimum:
      expression = "min(" + input(0) + "," + input(1) + ")";
      break;
    case CompactOp::Maximum:
      expression = "max(" + input(0) + "," + input(1) + ")";
      break;
    case CompactOp::Normalize3:
      expression = "vec4(normalize(" + input(0) + ".xyz),0)";
      break;
    case CompactOp::SquareRoot:
      expression = "sqrt(" + input(0) + ")";
      break;
    case CompactOp::Less:
    case CompactOp::LessEqual:
    case CompactOp::Greater:
    case CompactOp::GreaterEqual:
    case CompactOp::Equal:
    case CompactOp::NotEqual: {
      const char *op = node.op == CompactOp::Less ? "<" :
          node.op == CompactOp::LessEqual ? "<=" :
          node.op == CompactOp::Greater ? ">" :
          node.op == CompactOp::GreaterEqual ? ">=" :
          node.op == CompactOp::Equal ? "==" : "!=";
      expression = "vec4(" + input(0) + ".x" + op + input(1) +
                   ".x ? 1.0 : 0.0)";
      break;
    }
    case CompactOp::Select:
      expression = input(0) + ".x != 0.0 ? " + input(1) + " : " + input(2);
      break;
    }
    out << " vec4 " << v << "=" << expression << ";\n";
    if (node.op == CompactOp::Construct && node.auxiliary > 1)
      for (unsigned c = 1; c < node.auxiliary; ++c)
        out << " " << v << "[" << c << "]=" << input(c) << ".x;\n";
    if (node.components == 1)
      out << " " << v << "=vec4(" << v << ".x);\n";
  }
  out << " return v" << graph.output << ";\n}\n";
  return out.str();
}
} // namespace ovr::mdl
