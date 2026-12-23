// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <bit>
#include <cmath>
#include <ovr/mdl/common.h>
#include <unordered_map>
namespace ovr::mdl::detail {
struct CommonMatch {
  const CompactExpression &graph;
  mutable std::unordered_map<uint64_t, bool> comparisons;
  const CompactNode &node(uint32_t id) const { return graph.nodes.at(id); }
  bool constant(uint32_t id, float value) const {
    const auto &n = node(id);
    return n.op == CompactOp::Constant && n.components == 1 &&
           n.value[0] == value;
  }
  bool equal(uint32_t a, uint32_t b, unsigned depth = 0) const {
    if (a == b)
      return true;
    if (depth > 128)
      return false;
    const auto key = uint64_t(a) << 32 | b;
    if (const auto found = comparisons.find(key); found != comparisons.end())
      return found->second;
    const auto compare = [&] {
      const auto &x = node(a), &y = node(b);
      if (x.op != y.op || x.components != y.components ||
          x.auxiliary != y.auxiliary)
        return false;
      if (x.op == CompactOp::Constant) {
        for (unsigned c = 0; c < x.components; ++c)
          if (std::bit_cast<uint32_t>(x.value[c]) !=
              std::bit_cast<uint32_t>(y.value[c]))
            return false;
        return true;
      }
      unsigned count = 2;
      switch (x.op) {
      case CompactOp::Coordinate:
        count = 0;
        break;
      case CompactOp::Construct:
        count = x.auxiliary;
        break;
      case CompactOp::Component:
      case CompactOp::Saturate:
      case CompactOp::Texture:
      case CompactOp::Normalize3:
      case CompactOp::SquareRoot:
        count = 1;
        break;
      case CompactOp::Lerp:
      case CompactOp::Select:
        count = 3;
        break;
      case CompactOp::NormalizedAverage:
        count = 4;
        break;
      default:
        break;
      }
      for (unsigned i = 0; i < count; ++i)
        if (!equal(x.inputs[i], y.inputs[i], depth + 1))
          return false;
      return true;
    };
    const bool result = compare();
    comparisons.emplace(key, result);
    return result;
  }
  bool channel(uint32_t id, uint32_t &texture, uint32_t &component) const {
    const auto &n = node(id);
    if (n.op == CompactOp::Texture && n.components == 1) {
      texture = id;
      component = 0;
      return true;
    }
    if (n.op != CompactOp::Component ||
        node(n.inputs[0]).op != CompactOp::Texture)
      return false;
    texture = n.inputs[0];
    component = n.auxiliary;
    return true;
  }
  bool rgb(uint32_t id, uint32_t &texture) const {
    const auto &n = node(id);
    if (n.op == CompactOp::Texture && n.components == 3) {
      texture = id;
      return true;
    }
    if (n.op != CompactOp::Construct || n.components != 3 || n.auxiliary != 3)
      return false;
    for (unsigned c = 0; c < 3; ++c) {
      uint32_t t{}, channelIndex{};
      if (!channel(n.inputs[c], t, channelIndex) || channelIndex != c ||
          (c && t != texture))
        return false;
      texture = t;
    }
    return true;
  }
  bool unorm(uint32_t textureNode, const ProgramBindings &bindings) const {
    const auto &sample = graph.samples.at(node(textureNode).auxiliary);
    if (sample.texture >= bindings.textures.size())
      return false;
    const auto &texture = bindings.textures[sample.texture];
    return texture && texture->image && std::isfinite(texture->gamma) &&
           texture->gamma > 0 &&
           texture->image->format == ProgramTextureFormat::Rgba8Unorm;
  }
  // The distiller mixes equal values using saturated metallic and 1-metallic.
  // For finite normalized samples their sum cannot enter the zero-weight case.
  // Preserve unknown expressions and the SDK's <=1e-5 case explicitly.
  uint32_t equalAverage(uint32_t id, const ProgramBindings &bindings) const {
    const auto &n = node(id);
    if (n.op != CompactOp::NormalizedAverage ||
        !equal(n.inputs[1], n.inputs[3]))
      return id;
    const auto &a = node(n.inputs[0]), &b = node(n.inputs[2]);
    if (a.op == CompactOp::Constant && b.op == CompactOp::Constant &&
        std::clamp(a.value[0], 0.f, 1.f) + std::clamp(b.value[0], 0.f, 1.f) >
            1e-5f)
      return n.inputs[1];
    if (a.op != CompactOp::Saturate || b.op != CompactOp::Subtract ||
        !constant(b.inputs[0], 1) || !equal(n.inputs[0], b.inputs[1]))
      return id;
    uint32_t texture{}, component{};
    if (channel(a.inputs[0], texture, component) && unorm(texture, bindings) &&
        commonLookup(graph, texture))
      return n.inputs[1];
    return id;
  }
};
} // namespace ovr::mdl::detail
