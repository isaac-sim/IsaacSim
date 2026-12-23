// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/mdl/compact.h>
#include <mi/mdl_sdk.h>
#include <string>
#include <vector>
namespace ovr::mdl::detail {
struct CompactTexture {
  // Transaction-local resource identity, resolved to owned texture records by
  // the eventual material publisher. No SDK interface is retained.
  std::string name;
  unsigned wrapU{}, wrapV{};
  float gamma{1};
  std::array<float, 2> cropU{0, 1}, cropV{0, 1};
};
struct CompactGraph {
  struct ParameterNode {
    unsigned node{};
    std::string name;
  };
  std::vector<CompactNode> nodes;
  std::vector<CompactTexture> textures;
  // Class-compiled parameters that survive as ordinary value nodes. Parameters
  // consumed by sampling metadata are recorded separately: changing those
  // requires another SDK preparation rather than patching a graph constant.
  std::vector<ParameterNode> parameters;
  std::vector<std::string> staticParameters;
  unsigned output{};
  // Nonempty means explicit fallback; partial graphs are never returned.
  std::string unsupported;
};
enum class CompactStateProfile {
  UvOnly,
  // The MDL baker evaluates supported normal outputs in a canonical tangent
  // frame. These three state values reproduce that frame; the renderer later
  // transforms the tangent-space result through the mesh's actual TBN.
  CanonicalTangentNormal
};
// Bounded lowering of public SDK expression semantics, without texture decode,
// generated shader compilation, baking, or retained SDK references. Only
// float/color/vector arithmetic, scalar boolean conditions and static 2D UV
// sampling are supported here.
// State substitutions require explicit opt-in for a normal output only.
CompactGraph lowerCompact(mi::neuraylib::ITransaction *,
                          const mi::neuraylib::ICompiled_material *,
                          const std::string &path,
                          CompactStateProfile = CompactStateProfile::UvOnly);
} // namespace ovr::mdl::detail
