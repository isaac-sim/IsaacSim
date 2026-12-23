// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/detail/udim.h>
#include <cmath>
#include <ovr/depth_capture.h>
#include <vector>

namespace ovr::detail {
// Shared capture input validation and depth-writing draw classification.
// No material shading, lighting, shadow scene or frame cache participates.
struct DepthCaptureScene {
  Instance identity;
  InstanceView instances;
  struct Item {
    Draw draw;
    bool opacity;
    uint32_t materialClass{};
  };
  std::vector<Item> draws;
  DepthCaptureScene(const DepthCaptureRequest &request, uint32_t indexCount,
                    uint32_t textureCount,
                    std::span<const uint32_t> materialClasses = {},
                    std::span<const uint8_t> materialBlending = {}) {
    if (!request.width || !request.height || request.width > 4096 ||
        request.height > 4096 || request.viewProjections.empty() ||
        request.viewProjections.size() > 256 ||
        uint64_t(request.width) * request.height *
                request.viewProjections.size() >
            32u * 1024u * 1024u)
      throw std::invalid_argument(
          "Depth capture exceeds bounded extent (128 MiB)");
    for (const auto &matrix : request.viewProjections)
      for (float value : matrix)
        if (!std::isfinite(value))
          throw std::invalid_argument("Non-finite depth capture matrix");
    instances = request.instanceView();
    if (instances.empty()) instances = InstanceView(std::span(&identity, 1));
    if (instances.size() > UINT32_MAX)
      throw std::invalid_argument("Too many depth capture instances");
    if ((!materialClasses.empty() && materialClasses.size()!=instances.size()) ||
        materialBlending.size()!=materialClasses.size())
      throw std::invalid_argument("Depth material mapping differs from instances");
    for (size_t index = 0; index < instances.size(); ++index) {
      const auto& i = instances.material(index);
      for (float value : instances.transform(index))
        if (!std::isfinite(value))
          throw std::invalid_argument("Non-finite depth capture transform");
      if (!validMaterialTexture(i.opacityTexture, textureCount) ||
          i.opacityChannel < 0 || i.opacityChannel > 3 ||
          !std::isfinite(i.opacity) || !std::isfinite(i.opacityThreshold) ||
          !std::isfinite(i.tint[3]))
        throw std::invalid_argument("Invalid depth capture opacity");
    }
    const Draw whole{0, indexCount, 0, uint32_t(instances.size())};
    auto input = request.draws.empty() ? std::span(&whole, 1) : request.draws;
    for (auto draw : input) {
      if (draw.firstIndex > indexCount ||
          draw.indexCount > indexCount - draw.firstIndex ||
          draw.indexCount % 3 || draw.firstInstance > instances.size() ||
          draw.instanceCount > instances.size() - draw.firstInstance)
        throw std::invalid_argument("Depth capture draw range outside scene");
      if (!draw.indexCount)
        continue;
      for (uint32_t j = 0; j < draw.instanceCount; ++j) {
        const auto index = draw.firstInstance + j;
        const auto &i = instances.material(index);
        if (i.opacity <= 0 || i.tint[3] <= 0 ||
            (i.opacityThreshold <= 0 &&
             (i.opacity < .999f || i.tint[3] < .999f || i.opacityTexture >= 0 ||
              (!materialBlending.empty() && materialBlending[index]))))
          continue; // Same no-depth-write rule as the color pass.
        auto resolved = draw;
        resolved.firstInstance = index;
        resolved.instanceCount = 1;
        if (draw.cullBackFaces) {
          const auto &m = instances.transform(index);
          const double determinant =
              double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
              double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
              double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
          resolved.frontFaceClockwise ^= determinant < 0;
        }
        draws.push_back({resolved, !materialClasses.empty() || i.opacity != 1 || i.opacityThreshold > 0 ||
                                       i.tint[3] != 1 ||
                                       i.opacityTexture >= 0,
                         materialClasses.empty()?0u:materialClasses[index]});
      }
    }
  }
  template <class Cull, class Emit>
  void visit(Cull &&outside, Emit &&emit) const {
    Item pending{};
    for (size_t index = 0; index < draws.size(); ++index) {
      const auto &item = draws[index];
      if (outside(index))
        continue;
      if (pending.draw.instanceCount && item.opacity == pending.opacity &&
          item.materialClass == pending.materialClass &&
          item.draw.firstIndex == pending.draw.firstIndex &&
          item.draw.indexCount == pending.draw.indexCount &&
          item.draw.cullBackFaces == pending.draw.cullBackFaces &&
          item.draw.frontFaceClockwise == pending.draw.frontFaceClockwise &&
          item.draw.firstInstance ==
              pending.draw.firstInstance + pending.draw.instanceCount) {
        ++pending.draw.instanceCount;
      } else {
        if (pending.draw.instanceCount)
          emit(pending);
        pending = item;
      }
    }
    if (pending.draw.instanceCount)
      emit(pending);
  }
};
} // namespace ovr::detail
