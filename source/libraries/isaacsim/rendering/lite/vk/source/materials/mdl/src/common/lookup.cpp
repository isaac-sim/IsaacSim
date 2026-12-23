// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <ovr/mdl/common.h>

namespace ovr::mdl {
namespace {
struct Projection {
  uint32_t node{}, component{};
};
Projection project(const CompactExpression &graph, Projection p) {
  for (unsigned depth = 0; depth < 128; ++depth) {
    const auto &node = graph.nodes.at(p.node);
    if (node.op == CompactOp::Component) {
      p = {node.inputs[0], node.auxiliary};
      continue;
    }
    if (node.op != CompactOp::Construct)
      return p;
    if (node.auxiliary == 1)
      p = {node.inputs[0],
           graph.nodes.at(node.inputs[0]).components == 1 ? 0 : p.component};
    else
      p = {node.inputs.at(p.component), 0};
  }
  return p;
}
bool scalar(const CompactExpression &graph, Projection p, float &value) {
  p = project(graph, p);
  const auto &node = graph.nodes.at(p.node);
  if (node.op != CompactOp::Constant)
    return false;
  value = node.value.at(node.components == 1 ? 0 : p.component);
  return std::isfinite(value);
}
bool axis(const CompactExpression &graph, Projection p, UvAxis &out,
          unsigned depth = 0) {
  if (depth > 128)
    return false;
  p = project(graph, p);
  const auto &node = graph.nodes.at(p.node);
  if (node.op == CompactOp::Coordinate && p.component < 2) {
    out.coordinate = p.component;
    return true;
  }
  float value{};
  if (scalar(graph, p, value)) {
    out.coordinate = 2;
    out.constant = value;
    return true;
  }
  const auto child = [&](unsigned i) {
    const auto id = node.inputs[i];
    return Projection{id, graph.nodes.at(id).components == 1 ? 0 : p.component};
  };
  if (node.op != CompactOp::Multiply && node.op != CompactOp::Add &&
      node.op != CompactOp::Subtract && node.op != CompactOp::Divide)
    return false;
  bool right = scalar(graph, child(1), value);
  if (!right &&
      (node.op == CompactOp::Divide || !scalar(graph, child(0), value)))
    return false;
  if (node.op == CompactOp::Divide && value == 0)
    return false;
  if (!axis(graph, child(right ? 0 : 1), out, depth + 1) ||
      out.count == out.steps.size())
    return false;
  const auto operation = node.op == CompactOp::Multiply ? UvOperation::Multiply
                         : node.op == CompactOp::Add    ? UvOperation::Add
                         : node.op == CompactOp::Divide ? UvOperation::Divide
                         : right                        ? UvOperation::Subtract
                                 : UvOperation::ReverseSubtract;
  out.steps[out.count++] = {operation, value};
  return true;
}
// Recognize explicit rows only: (U*a +/- V*b) + offset, or one scaled
// coordinate plus an offset. Do not algebraically fold arbitrary graphs:
// (U+large)-large+V need not evaluate like U+V in floating point.
bool affineRow(const CompactExpression &graph, Projection p,
               std::array<float, 3> &out) {
  out = {};
  p = project(graph, p);
  if (scalar(graph, p, out[2])) return true;
  const auto child = [&](Projection parent, unsigned index) {
    const auto id = graph.nodes.at(parent.node).inputs[index];
    return Projection{id, graph.nodes.at(id).components == 1 ? 0 : parent.component};
  };
  const auto term = [&](Projection value, unsigned &coordinate, float &scale) {
    value = project(graph, value);
    const auto &node = graph.nodes.at(value.node);
    scale = 1;
    if (node.op == CompactOp::Multiply) {
      if (scalar(graph, child(value, 1), scale)) value = child(value, 0);
      else if (scalar(graph, child(value, 0), scale)) value = child(value, 1);
      else return false;
      value = project(graph, value);
    }
    if (graph.nodes.at(value.node).op != CompactOp::Coordinate || value.component >= 2)
      return false;
    coordinate = value.component;
    return true;
  };
  const auto op = graph.nodes.at(p.node).op;
  float offset{};
  if ((op == CompactOp::Add || op == CompactOp::Subtract) &&
      scalar(graph, child(p, 1), offset)) {
    out[2] = op == CompactOp::Add ? offset : -offset;
    p = project(graph, child(p, 0));
  }
  unsigned coordinate{};
  float scale{};
  if (term(p, coordinate, scale)) {
    out[coordinate] = scale;
    return true;
  }
  const auto sum = graph.nodes.at(p.node).op;
  if (sum != CompactOp::Add && sum != CompactOp::Subtract) return false;
  unsigned first{}, second{};
  float a{}, b{};
  if (!term(child(p, 0), first, a) || !term(child(p, 1), second, b) ||
      first != 0 || second != 1) return false;
  out[0] = a;
  out[1] = sum == CompactOp::Add ? b : -b;
  return true;
}
} // namespace
std::optional<CommonLookup> commonLookup(const CompactExpression &graph,
                                         uint32_t textureNode) {
  const auto &node = graph.nodes.at(textureNode);
  if (node.op != CompactOp::Texture)
    return {};
  CommonLookup result;
  result.sample = graph.samples.at(node.auxiliary);
  if (axis(graph, {node.inputs[0], 0}, result.uv[0]) &&
      axis(graph, {node.inputs[0], 1}, result.uv[1])) return result;
  std::array<std::array<float, 3>, 2> rows{};
  for (unsigned c = 0; c < 2; ++c) {
    if (!affineRow(graph, {node.inputs[0], c}, rows[c])) return {};
    result.uv[c] = {};
    result.uv[c].coordinate = c;
  }
  result.affine = rows;
  return result;
}
} // namespace ovr::mdl
