// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "../detail/bound_common.h"
#include "match.h"

namespace ovr::mdl {
namespace {
bool colorConstant(const detail::CommonMatch &match, uint32_t id,
                   std::array<float, 4> &value) {
  const auto &node = match.node(id);
  if (node.op != CompactOp::Constant ||
      (node.components != 1 && node.components != 3))
    return false;
  for (unsigned c = 0; c < 3; ++c)
    value[c] = node.value[node.components == 1 ? 0 : c];
  value[3] = 1;
  return true;
}
bool sampledColor(const detail::CommonMatch &match, uint32_t id,
                  CommonColor &out) {
  uint32_t texture{};
  if (!match.rgb(id, texture))
    return false;
  out.texture = commonLookup(match.graph, texture);
  return bool(out.texture);
}
bool tinted(const detail::CommonMatch &match, uint32_t id, CommonColor &out) {
  const auto &node = match.node(id);
  if (node.op == CompactOp::Multiply) {
    bool left = colorConstant(match, node.inputs[0], out.colors[0]);
    if (!left && !colorConstant(match, node.inputs[1], out.colors[0]))
      return false;
    id = node.inputs[left ? 1 : 0];
  }
  const auto &input = match.node(id);
  if (input.op == CompactOp::Lerp) {
    const auto &amount = match.node(input.inputs[2]),
               &gray = match.node(input.inputs[1]);
    if (amount.op != CompactOp::Constant || amount.components != 1 ||
        amount.value[0] < 0 || amount.value[0] > 1 ||
        gray.op != CompactOp::Construct || gray.components != 3 ||
        gray.auxiliary != 1)
      return false;
    const auto &dot = match.node(gray.inputs[0]);
    if (dot.op != CompactOp::Dot)
      return false;
    unsigned weights =
        match.node(dot.inputs[0]).op == CompactOp::Constant ? 0 : 1;
    const auto &weight = match.node(dot.inputs[weights]);
    if (weight.op != CompactOp::Constant || weight.components != 3 ||
        !match.equal(dot.inputs[1 - weights], input.inputs[0]))
      return false;
    std::copy_n(weight.value.begin(), 3, out.luminance.begin());
    out.desaturation = amount.value[0];
    id = input.inputs[0];
  }
  return sampledColor(match, id, out);
}
bool palette(const detail::CommonMatch &match, uint32_t id, CommonColor &out) {
  struct Layer {
    uint32_t color, texture, channel;
  };
  std::vector<Layer> layers;
  while (match.node(id).op == CompactOp::Lerp) {
    const auto &node = match.node(id);
    uint32_t texture{}, channel{};
    if (layers.size() == 4 || !match.channel(node.inputs[2], texture, channel))
      return false;
    layers.push_back({node.inputs[1], texture, channel});
    id = node.inputs[0];
  }
  if (layers.empty() || !colorConstant(match, id, out.colors[0]))
    return false;
  std::reverse(layers.begin(), layers.end());
  out.mask = commonLookup(match.graph, layers[0].texture);
  if (!out.mask)
    return false;
  out.layerCount = uint32_t(layers.size());
  for (size_t i = 0; i < layers.size(); ++i) {
    const auto &layer = layers[i];
    if (!match.equal(layers[0].texture, layer.texture))
      return false;
    out.maskChannels[i] = layer.channel;
    if (colorConstant(match, layer.color, out.colors[i + 1]))
      continue;
    uint32_t texture{};
    if (out.texture || !match.rgb(layer.color, texture))
      return false;
    out.texture = commonLookup(match.graph, texture);
    if (!out.texture)
      return false;
    out.textureLayer = uint32_t(i);
  }
  out.mode = CommonColorMode::Palette;
  return true;
}
} // namespace
std::optional<CommonColor>
detail::commonColorBound(const CompactExpression &bound,
                         const ProgramBindings &bindings) {
  if (bound.nodes[bound.output].components != 3)
    return {};
  const detail::CommonMatch match{bound};
  auto id = match.equalAverage(bound.output, bindings);
  CommonColor result;
  if (match.node(id).op == CompactOp::Saturate) {
    result.clamp = true;
    id = match.node(id).inputs[0];
  }
  if (colorConstant(match, id, result.colors[0])) {
    result.mode = CommonColorMode::Constant;
    return result;
  }
  const auto &root = match.node(id);
  if (root.op == CompactOp::Lerp &&
      colorConstant(match, root.inputs[0], result.colors[0])) {
    uint32_t base{}, mask{};
    if (match.rgb(root.inputs[1], base) && match.rgb(root.inputs[2], mask)) {
      result.texture = commonLookup(bound, base);
      result.mask = commonLookup(bound, mask);
      if (result.texture && result.mask) {
        result.mode = CommonColorMode::TextureMask;
        return result;
      }
    }
  }
  CommonColor tintResult;
  tintResult.clamp = result.clamp;
  if (tinted(match, id, tintResult))
    return tintResult;
  CommonColor paletteResult;
  paletteResult.clamp = result.clamp;
  if (palette(match, id, paletteResult))
    return paletteResult;
  return {};
}
std::optional<CommonColor> commonColor(const CompactExpression &graph,
                                       const ProgramBindings &bindings) {
  return detail::commonColorBound(
      specializeCompact(graph, bindings.textures.size()), bindings);
}
} // namespace ovr::mdl
