// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "../detail/bound_common.h"
#include "match.h"

namespace ovr::mdl {
std::optional<CommonScalar>
detail::commonScalarBound(const CompactExpression &bound,
                          const ProgramBindings &bindings) {
  if (bound.nodes[bound.output].components != 1)
    return {};
  const detail::CommonMatch match{bound};
  auto id = match.equalAverage(bound.output, bindings);
  CommonScalar result;
  if (match.node(id).op == CompactOp::Constant &&
      match.node(id).components == 1) {
    result.mode = CommonScalarMode::Constant;
    result.low = match.node(id).value[0];
    return result;
  }
  // The distiller chooses the minimum of identical anisotropic components.
  if (match.node(id).op == CompactOp::Minimum &&
      match.equal(match.node(id).inputs[0], match.node(id).inputs[1]))
    id = match.node(id).inputs[0];
  if (match.node(id).op == CompactOp::Multiply &&
      match.equal(match.node(id).inputs[0], match.node(id).inputs[1])) {
    result.square = true;
    id = match.node(id).inputs[0];
  }
  if (match.node(id).op == CompactOp::Saturate) {
    result.clampOutput = true;
    id = match.node(id).inputs[0];
  }
  const auto &root = match.node(id);
  if (root.op == CompactOp::Lerp) {
    const auto &low = match.node(root.inputs[0]),
               &high = match.node(root.inputs[1]);
    if (low.op != CompactOp::Constant || high.op != CompactOp::Constant ||
        low.components != 1 || high.components != 1)
      return {};
    result.mode = CommonScalarMode::Range;
    result.low = low.value[0];
    result.high = high.value[0];
    id = root.inputs[2];
  } else if (root.op == CompactOp::Select) {
    const auto &predicate = match.node(root.inputs[0]);
    const auto &yes = match.node(root.inputs[1]),
               &no = match.node(root.inputs[2]);
    if (predicate.op < CompactOp::Less || predicate.op > CompactOp::NotEqual ||
        yes.op != CompactOp::Constant || no.op != CompactOp::Constant ||
        yes.components != 1 || no.components != 1)
      return {};
    const auto &threshold = match.node(predicate.inputs[1]);
    if (threshold.op != CompactOp::Constant || threshold.components != 1)
      return {};
    result.mode = CommonScalarMode::Predicate;
    result.comparison = predicate.op;
    result.low = yes.value[0];
    result.high = no.value[0];
    result.threshold = threshold.value[0];
    id = predicate.inputs[0];
  }
  if (match.node(id).op == CompactOp::Saturate) {
    result.clampInput = true;
    id = match.node(id).inputs[0];
  }
  if (match.node(id).op == CompactOp::Subtract) {
    const auto &offset = match.node(match.node(id).inputs[1]);
    if (offset.op != CompactOp::Constant || offset.components != 1)
      return {};
    result.subtractInput = true;
    result.inputSubtract = offset.value[0];
    id = match.node(id).inputs[0];
  }
  uint32_t texture{};
  if (!match.channel(id, texture, result.channel))
    return {};
  auto lookup = commonLookup(bound, texture);
  if (!lookup)
    return {};
  result.lookup = *lookup;
  return result;
}
std::optional<CommonScalar> commonScalar(const CompactExpression &graph,
                                         const ProgramBindings &bindings) {
  return detail::commonScalarBound(
      specializeCompact(graph, bindings.textures.size()), bindings);
}
} // namespace ovr::mdl
