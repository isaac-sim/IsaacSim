// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/mdl/diffuse_shader.h>

namespace ovr::mdl::detail {
// A binding-only assembly has an exact binary layout key instead of GLSL.
// Numeric values and sampling metadata remain in records. This key permits
// batch assembly to emit source once per class without keeping another cache
// of SDK objects or material instances.
struct MaterialAssembly : DiffuseShader {
  std::string layout;
  bool commonIncluded{};
  bool commonOnly{true};
};
inline void layoutWord(std::string &key, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i)
    key.push_back(char(value >> (i * 8)));
}
inline void layoutText(std::string &key, std::string_view value) {
  // Source and entry-point strings can contain arbitrary bytes. Length-prefix
  // them so combinations cannot alias even when the underlying GLSL differs.
  layoutWord(key, uint32_t(value.size()));
  key.append(value);
}
inline void compactLayout(std::string &key, const CompactExpression &graph) {
  layoutWord(key, uint32_t(graph.nodes.size()));
  layoutWord(key, graph.output);
  layoutWord(key, uint32_t(graph.samples.size()));
  for (const auto &node : graph.nodes) {
    layoutWord(key, uint32_t(node.op));
    layoutWord(key, node.components);
    layoutWord(key, node.auxiliary);
    for (const auto input : node.inputs)
      layoutWord(key, input);
  }
}
MaterialAssembly assembleDiffuseMaterial(const DiffuseProgram &,
                                         std::string_view prefix,
                                         bool emitSource);
MaterialAssembly assembleRasterMaterial(const RasterProgram &,
                                        std::string_view prefix,
                                        bool emitSource);
} // namespace ovr::mdl::detail
