// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <bit>
#include <cmath>
#include <ovr/mdl/compact.h>
#include <stdexcept>
namespace ovr::mdl {
std::vector<uint32_t> packCompact(const CompactExpression &e,
                                  size_t textureCount) {
  auto require = [](bool ok) {
    if (!ok)
      throw std::runtime_error("Invalid compact material graph");
  };
  require(!e.nodes.empty() && e.nodes.size() <= 128 && e.samples.size() <= 16 &&
          e.output < e.nodes.size());
  std::vector<uint32_t> out{uint32_t(e.nodes.size()), e.output,
                            uint32_t(4 + 12 * e.nodes.size()), 0};
  for (size_t index = 0; index < e.nodes.size(); ++index) {
    const auto &n = e.nodes[index];
    require(n.components >= 1 && n.components <= 4);
    unsigned inputs = 0;
    switch (n.op) {
    case CompactOp::Constant:
      break;
    case CompactOp::Coordinate:
      require(n.components == 3);
      break;
    case CompactOp::Construct:
      inputs = n.auxiliary;
      require(inputs >= 1 && inputs <= 4);
      break;
    case CompactOp::Component:
    case CompactOp::Saturate:
    case CompactOp::Normalize3:
    case CompactOp::SquareRoot:
    case CompactOp::Texture:
      inputs = 1;
      break;
    case CompactOp::Add:
    case CompactOp::Subtract:
    case CompactOp::Multiply:
    case CompactOp::Divide:
    case CompactOp::Dot:
    case CompactOp::Minimum:
    case CompactOp::Maximum:
    case CompactOp::Less:
    case CompactOp::LessEqual:
    case CompactOp::Greater:
    case CompactOp::GreaterEqual:
    case CompactOp::Equal:
    case CompactOp::NotEqual:
      inputs = 2;
      break;
    case CompactOp::Lerp:
    case CompactOp::Select:
      inputs = 3;
      break;
    case CompactOp::NormalizedAverage:
      inputs = 4;
      require(n.components == 1 || n.components == 3);
      break;
    default:
      require(false);
    }
    for (unsigned i = 0; i < inputs; ++i)
      require(n.inputs[i] < index);
    auto width = [&](unsigned i) { return e.nodes[n.inputs[i]].components; };
    if (n.op == CompactOp::Texture)
      require(n.auxiliary < e.samples.size() && width(0) == 2);
    else if (n.op == CompactOp::Component)
      require(n.components == 1 && n.auxiliary < width(0));
    else if (n.op == CompactOp::Dot)
      require(n.components == 1 && width(0) >= 2 && width(0) == width(1));
    else if (n.op == CompactOp::Less || n.op == CompactOp::LessEqual ||
             n.op == CompactOp::Greater || n.op == CompactOp::GreaterEqual ||
             n.op == CompactOp::Equal || n.op == CompactOp::NotEqual)
      require(n.components == 1 && width(0) == 1 && width(1) == 1);
    else if (n.op == CompactOp::Select)
      require(width(0) == 1 && width(1) == n.components &&
              width(2) == n.components);
    else if (n.op == CompactOp::Normalize3)
      require(n.components == 3 && width(0) == 3);
    else if (n.op == CompactOp::NormalizedAverage)
      require(width(0) == 1 && width(1) == n.components &&
              width(2) == 1 && width(3) == n.components);
    else if (n.op == CompactOp::Construct) {
      if (inputs == 1)
        require(width(0) == 1 || width(0) == n.components);
      else {
        require(inputs == n.components);
        for (unsigned i = 0; i < inputs; ++i)
          require(width(i) == 1);
      }
    } else
      for (unsigned i = 0; i < inputs; ++i)
        require(width(i) == 1 || width(i) == n.components);
    out.insert(out.end(), {uint32_t(n.op), n.components, n.auxiliary, 0});
    out.insert(out.end(), n.inputs.begin(), n.inputs.end());
    for (float v : n.value) {
      require(std::isfinite(v));
      out.push_back(std::bit_cast<uint32_t>(v));
    }
  }
  for (const auto &s : e.samples) {
    require(s.texture > 0 && s.texture < textureCount && s.wrapU <= 3 &&
            s.wrapV <= 3);
    out.insert(out.end(), {s.texture, s.wrapU, s.wrapV, 0});
    for (auto crop : {s.cropU, s.cropV})
      for (float v : crop) {
        require(std::isfinite(v));
        out.push_back(std::bit_cast<uint32_t>(v));
      }
  }
  return out;
}
} // namespace ovr::mdl
