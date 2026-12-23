// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "../detail/bound_common.h"
#include "match.h"
#include <unordered_map>

namespace ovr::mdl {
namespace {
// Recognize the public distiller's canonical tangent-frame normal-map
// construction. Coordinates and resources remain variable; the proof checks
// the entire normal expression rather than accepting any texture near a sqrt.
CompactExpression normalPattern() {
  CompactExpression graph;
  auto push = [&](CompactOp op, uint32_t width,
                  std::array<uint32_t, 4> inputs = {},
                  std::array<float, 4> value = {}, uint32_t auxiliary = 0) {
    graph.nodes.push_back({op, width, inputs, value, auxiliary});
    return uint32_t(graph.nodes.size() - 1);
  };
  auto component = [&](uint32_t id, uint32_t c) {
    return push(CompactOp::Component, 1, {id}, {}, c);
  };
  auto vector = [&](uint32_t width, std::array<uint32_t, 4> inputs) {
    return push(CompactOp::Construct, width, inputs, {}, width);
  };
  auto scalar = [&](float value) {
    return push(CompactOp::Constant, 1, {}, {value});
  };
  auto constant = [&](std::array<float, 4> value) {
    return push(CompactOp::Constant, 3, {}, value);
  };
  auto binary = [&](CompactOp op, uint32_t width, uint32_t a, uint32_t b) {
    return push(op, width, {a, b});
  };
  auto multiply = [&](uint32_t a, uint32_t b) {
    return binary(CompactOp::Multiply, 3, a, b);
  };
  auto add = [&](uint32_t a, uint32_t b) {
    return binary(CompactOp::Add, 3, a, b);
  };
  const auto N = constant({0, 0, 1}), T = constant({1, 0, 0}),
             B = constant({0, 1, 0});
  const auto uv = push(CompactOp::Coordinate, 3);
  const auto coord = vector(2, {component(uv, 0), component(uv, 1)});
  const auto texture = push(CompactOp::Texture, 4, {coord});
  graph.samples.push_back({1, 0, 0});
  const auto rg = vector(2, {component(texture, 0), component(texture, 1)});
  const auto two = push(CompactOp::Constant, 2, {}, {2, 2});
  const auto one = push(CompactOp::Constant, 2, {}, {1, 1});
  const auto xy = binary(CompactOp::Subtract, 2,
                         binary(CompactOp::Multiply, 2, rg, two), one);
  const auto square = binary(CompactOp::Dot, 1, xy, xy);
  const auto z =
      push(CompactOp::SquareRoot, 1,
           {push(CompactOp::Saturate, 1,
                 {binary(CompactOp::Subtract, 1, scalar(1), square)})});
  const auto map = push(CompactOp::Normalize3, 3,
                        {vector(3, {component(xy, 0), component(xy, 1), z})});
  const auto tangent =
      push(CompactOp::Normalize3, 3,
           {add(binary(CompactOp::Subtract, 3, multiply(T, component(map, 0)),
                       multiply(B, component(map, 1))),
                multiply(N, component(map, 2)))});
  auto row = [&](uint32_t c) {
    return vector(3, {component(T, c), component(B, c), component(N, c)});
  };
  const auto Z = row(2), Y = row(1), X = row(0);
  const auto t = add(add(multiply(Z, component(tangent, 2)),
                         add(multiply(Y, component(tangent, 1)),
                             multiply(X, component(tangent, 0)))),
                     N);
  const auto u = multiply(
      add(multiply(Z, component(N, 2)),
          add(multiply(Y, component(N, 1)), multiply(X, component(N, 0)))),
      constant({-1, -1, 1}));
  const auto r = binary(CompactOp::Subtract, 3,
                        binary(CompactOp::Divide, 3,
                               multiply(t, binary(CompactOp::Dot, 1, t, u)),
                               component(t, 2)),
                        u);
  graph.output = push(
      CompactOp::Normalize3, 3,
      {add(multiply(N, component(r, 2)),
           add(multiply(B, component(r, 1)), multiply(T, component(r, 0))))});
  return specializeCompact(graph, 2);
}
struct PatternMatch {
  const CompactExpression &source, &pattern;
  uint32_t texture{UINT32_MAX};
  std::unordered_map<uint64_t, bool> known;
  bool equal(uint32_t a, uint32_t b) {
    const auto key = uint64_t(a) << 32 | b;
    if (const auto found = known.find(key); found != known.end())
      return found->second;
    const auto compare = [&] {
      const auto &x = source.nodes[a], &y = pattern.nodes[b];
      if (x.op != y.op || x.components != y.components)
        return false;
      if (y.op == CompactOp::Texture) {
        if (texture == UINT32_MAX)
          texture = a;
        return texture == a;
      }
      if (x.auxiliary != y.auxiliary)
        return false;
      if (y.op == CompactOp::Constant) {
        for (unsigned c = 0; c < x.components; ++c)
          if (x.value[c] != y.value[c])
            return false;
        return true;
      }
      unsigned count = 2;
      switch (y.op) {
      case CompactOp::Coordinate:
        count = 0;
        break;
      case CompactOp::Construct:
        count = y.auxiliary;
        break;
      case CompactOp::Component:
      case CompactOp::Normalize3:
      case CompactOp::SquareRoot:
      case CompactOp::Saturate:
        count = 1;
        break;
      default:
        break;
      }
      for (unsigned i = 0; i < count; ++i)
        if (!equal(x.inputs[i], y.inputs[i]))
          return false;
      return true;
    };
    const bool result = compare();
    known.emplace(key, result);
    return result;
  }
};
} // namespace
std::optional<CommonNormal>
detail::commonNormalBound(const CompactExpression &bound,
                          const ProgramBindings &bindings) {
  if (bound.nodes[bound.output].components != 3)
    return {};
  const auto &root = bound.nodes[bound.output];
  if (root.op == CompactOp::Constant) {
    CommonNormal result;
    result.constant = true;
    std::copy_n(root.value.begin(), 3, result.value.begin());
    return result;
  }
  static const auto pattern = normalPattern();
  PatternMatch match{bound, pattern};
  if (!match.equal(bound.output, pattern.output) ||
      match.texture == UINT32_MAX ||
      !detail::CommonMatch{bound}.unorm(match.texture, bindings))
    return {};
  const auto lookup = commonLookup(bound, match.texture);
  if (!lookup)
    return {};
  return CommonNormal{*lookup};
}
std::optional<CommonNormal> commonNormal(const CompactExpression &graph,
                                         const ProgramBindings &bindings) {
  return detail::commonNormalBound(
      specializeCompact(graph, bindings.textures.size()), bindings);
}
} // namespace ovr::mdl
