// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <span>
#include <ovr/scene.h>
#include <ovr/instance_view.h>

namespace ovr::detail {
// Whether two draw lists hold the same draws, field by field and bitwise (non-finite bounds compare
// equal to themselves). A Draw has padding, which copies and rebuilt lists need not preserve:
// comparing whole records reports an unchanged list as changed.
inline bool sameDraws(std::span<const Draw> a, std::span<const Draw> b) {
  return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const Draw &x, const Draw &y) {
    return x.firstIndex == y.firstIndex && x.indexCount == y.indexCount &&
           x.firstInstance == y.firstInstance && x.instanceCount == y.instanceCount &&
           !std::memcmp(x.boundsMin.data(), y.boundsMin.data(), sizeof(x.boundsMin)) &&
           !std::memcmp(x.boundsMax.data(), y.boundsMax.data(), sizeof(x.boundsMax)) &&
           x.cullBackFaces == y.cullBackFaces && x.frontFaceClockwise == y.frontFaceClockwise;
  });
}
// Projected center is an ordering heuristic, not a visibility test. Invalid
// centers sort last; stable sorting preserves input order for equal keys.
inline double opaqueInstanceDepth(const Draw &draw, const Instance &instance,
                                  const std::array<float, 16>& transform,
                                  const std::array<float, 16> &camera) {
  bool bounded = true;
  for (unsigned c = 0; c < 3; ++c)
    bounded &= std::isfinite(draw.boundsMin[c]) &&
               std::isfinite(draw.boundsMax[c]) &&
               draw.boundsMin[c] <= draw.boundsMax[c];
  double z = 0, w = 0;
  for (unsigned k = 0; k < 4; ++k) {
    double world = transform[12 + k];
    for (unsigned c = 0; c < 3; ++c) {
      const double center =
          bounded ? (double(draw.boundsMin[c]) + draw.boundsMax[c]) * .5
                  : instance.sortCenter[c];
      world += transform[4 * c + k] * center;
    }
    z += camera[4 * k + 2] * world;
    w += camera[4 * k + 3] * world;
  }
  return w > 0 && std::isfinite(z / w)
             ? z / w
             : std::numeric_limits<double>::infinity();
}
inline double opaqueInstanceDepth(const Draw& draw, const Instance& instance,
                                  const std::array<float,16>& camera) {
  return opaqueInstanceDepth(draw, instance, instance.transform, camera);
}
inline double opaqueInstanceDepth(const Draw& draw, InstanceView instances, size_t i,
                                  const std::array<float,16>& camera) {
  return opaqueInstanceDepth(draw, instances.material(i), instances.transform(i), camera);
}
// Keep instanced batches whole, using their nearest center as the sort key.
inline double opaqueDrawDepth(const Draw &draw,
                              InstanceView instances,
                              const std::array<float, 16> &camera) {
  double nearest = std::numeric_limits<double>::infinity();
  for (uint32_t j = 0; j < draw.instanceCount; ++j)
    nearest = std::min(
        nearest,
        opaqueInstanceDepth(draw, instances, draw.firstInstance + j, camera));
  return nearest;
}
inline double opaqueDrawDepth(const Draw& draw, std::span<const Instance> instances,
                              const std::array<float,16>& camera) {
  return opaqueDrawDepth(draw, InstanceView(instances), camera);
}
} // namespace ovr::detail
