// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/mdl/compact.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace ovr::mdl {
namespace {
unsigned inputCount(const CompactNode &node) {
  switch (node.op) {
  case CompactOp::Constant:
  case CompactOp::Coordinate: return 0;
  case CompactOp::Construct: return node.auxiliary;
  case CompactOp::Component:
  case CompactOp::Saturate:
  case CompactOp::Texture:
  case CompactOp::Normalize3:
  case CompactOp::SquareRoot: return 1;
  case CompactOp::Lerp:
  case CompactOp::Select: return 3;
  case CompactOp::NormalizedAverage: return 4;
  default: return 2; // The public validator has already checked every opcode.
  }
}

bool fold(CompactNode &node, const std::vector<CompactNode> &nodes) {
  if (!inputCount(node) || node.op == CompactOp::Texture) return false;
  for (unsigned i = 0; i < inputCount(node); ++i)
    if (nodes[node.inputs[i]].op != CompactOp::Constant) return false;
  const auto get = [&](unsigned input, unsigned component) {
    const auto &source = nodes[node.inputs[input]];
    return source.value[source.components == 1 ? 0 : component];
  };
  std::array<float, 4> result{};
  for (unsigned c = 0; c < node.components; ++c) {
    switch (node.op) {
    case CompactOp::Construct:
      result[c] = node.auxiliary == 1 ? get(0, c) : get(c, 0);
      break;
    case CompactOp::Component: result[c] = get(0, node.auxiliary); break;
    case CompactOp::Add: result[c] = get(0, c) + get(1, c); break;
    case CompactOp::Subtract: result[c] = get(0, c) - get(1, c); break;
    case CompactOp::Multiply: result[c] = get(0, c) * get(1, c); break;
    case CompactOp::Divide:
      if (get(1, c) == 0) return false;
      result[c] = get(0, c) / get(1, c);
      break;
    case CompactOp::Lerp:
      result[c] = get(0, c) * (1 - get(2, c)) + get(1, c) * get(2, c);
      break;
    case CompactOp::Saturate: result[c] = std::clamp(get(0, c), 0.f, 1.f); break;
    case CompactOp::Dot:
      for (unsigned i = 0; i < nodes[node.inputs[0]].components; ++i)
        result[c] += get(0, i) * get(1, i);
      break;
    case CompactOp::Minimum: result[c] = std::min(get(0, c), get(1, c)); break;
    case CompactOp::Maximum: result[c] = std::max(get(0, c), get(1, c)); break;
    case CompactOp::Normalize3: {
      float square = 0;
      for (unsigned i = 0; i < 3; ++i) square += get(0, i) * get(0, i);
      // Keep undefined/overflowing normalization on the original runtime path.
      if (!(square > 0) || !std::isfinite(square)) return false;
      result[c] = get(0, c) / std::sqrt(square);
      break;
    }
    case CompactOp::SquareRoot:
      if (get(0, c) < 0) return false;
      result[c] = std::sqrt(get(0, c));
      break;
    case CompactOp::Less: result[c] = get(0, 0) < get(1, 0); break;
    case CompactOp::LessEqual: result[c] = get(0, 0) <= get(1, 0); break;
    case CompactOp::Greater: result[c] = get(0, 0) > get(1, 0); break;
    case CompactOp::GreaterEqual: result[c] = get(0, 0) >= get(1, 0); break;
    case CompactOp::Equal: result[c] = get(0, 0) == get(1, 0); break;
    case CompactOp::NotEqual: result[c] = get(0, 0) != get(1, 0); break;
    case CompactOp::Select:
      result[c] = get(0, 0) != 0 ? get(1, c) : get(2, c);
      break;
    case CompactOp::NormalizedAverage: {
      const float a = std::clamp(get(0, 0), 0.f, 1.f),
                  b = std::clamp(get(2, 0), 0.f, 1.f);
      result[c] = a + b > 1e-5f
          ? (a * get(1, c) + b * get(3, c)) / (a + b) : 0;
      break;
    }
    default: return false;
    }
    if (!std::isfinite(result[c])) return false;
  }
  node = {CompactOp::Constant, node.components, {}, result, 0};
  return true;
}
} // namespace

CompactExpression specializeCompact(const CompactExpression &source,
                                    size_t textureCount) {
  // Keep a single public validation policy, including malformed dead nodes.
  (void)packCompact(source, textureCount);
  std::vector<CompactNode> nodes;
  nodes.reserve(source.nodes.size());
  std::vector<uint32_t> remap(source.nodes.size());
  for (size_t index = 0; index < source.nodes.size(); ++index) {
    auto node = source.nodes[index];
    const auto count = inputCount(node);
    for (unsigned i = 0; i < count; ++i) node.inputs[i] = remap[node.inputs[i]];
    uint32_t alias = UINT32_MAX;
    if (node.op == CompactOp::Construct && node.auxiliary == 1 &&
        nodes[node.inputs[0]].components == node.components) {
      alias = node.inputs[0];
    } else if (node.op == CompactOp::Component) {
      const auto &input = nodes[node.inputs[0]];
      if (input.op == CompactOp::Construct)
        alias = input.inputs[input.auxiliary == 1 ? 0 : node.auxiliary];
      // A scalar splat aliases its source. A vector identity constructor was
      // already routed above, so no vector can escape through this scalar alias.
    } else if (node.op == CompactOp::Construct && count > 1) {
      const auto &first = nodes[node.inputs[0]];
      if (first.op == CompactOp::Component && first.auxiliary == 0 &&
          nodes[first.inputs[0]].components == node.components) {
        bool identity = true;
        for (unsigned i = 1; i < count; ++i) {
          const auto &component = nodes[node.inputs[i]];
          identity &= component.op == CompactOp::Component &&
                      component.inputs[0] == first.inputs[0] &&
                      component.auxiliary == i;
        }
        if (identity) alias = first.inputs[0];
      }
    }
    if (alias != UINT32_MAX) {
      remap[index] = alias;
      continue;
    }
    // Keep data-controlled choices as record data even when their condition is
    // currently uniform. Selecting a branch here could create a different GPU
    // shader for every combination of an instance's material parameters.
    (void)fold(node, nodes);
    remap[index] = uint32_t(nodes.size());
    nodes.push_back(node);
  }

  const auto output = remap[source.output];
  std::vector<bool> live(nodes.size());
  live[output] = true;
  for (size_t index = nodes.size(); index-- > 0;)
    if (live[index])
      for (unsigned i = 0; i < inputCount(nodes[index]); ++i)
        live[nodes[index].inputs[i]] = true;
  CompactExpression result;
  result.nodes.reserve(nodes.size());
  std::vector<uint32_t> samples(source.samples.size(), UINT32_MAX);
  remap.resize(nodes.size());
  for (size_t index = 0; index < nodes.size(); ++index) {
    if (!live[index]) continue;
    auto node = nodes[index];
    for (unsigned i = 0; i < inputCount(node); ++i)
      node.inputs[i] = remap[node.inputs[i]];
    if (node.op == CompactOp::Texture) {
      auto &sample = samples[node.auxiliary];
      if (sample == UINT32_MAX) {
        sample = uint32_t(result.samples.size());
        result.samples.push_back(source.samples[node.auxiliary]);
      }
      node.auxiliary = sample;
    }
    remap[index] = uint32_t(result.nodes.size());
    result.nodes.push_back(node);
  }
  result.output = remap[output];
  return result;
}
} // namespace ovr::mdl
