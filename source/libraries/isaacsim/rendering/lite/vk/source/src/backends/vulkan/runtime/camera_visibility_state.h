// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "camera_work.h"
#include <cstring>
#include <memory>

namespace ovr::detail {
// One retired slot owns its final camera commands, counts, regional masks and
// fallback flags. Keep an O(1) dependency record, not a copy/readback of that
// work. Weak ownership distinguishes publication generations without extending
// the lifetime of old material resources. Untracked instance views never enter
// this cache. Geometry replacement creates a new CameraWork plan generation.
struct CameraVisibilityState {
  CameraWork::OutputState ordinary;
  InstanceView::Version instances;
  std::weak_ptr<const void> materials, textures, regional, coverage;
  std::array<float, 16> matrix{};
  Lighting lighting;
  VkBuffer instanceBuffer{}, regionalCommands{}, regionalCounts{};
  uint64_t lightRevision{}, meshGeneration{};
  uint32_t width{}, height{}, samples{}, regionalOcclusion{};
  bool occlusion{}, strictTransforms{};

  bool operator==(const CameraVisibilityState& other) const {
    const auto sameOwner = [](const auto& a, const auto& b) {
      return !a.owner_before(b) && !b.owner_before(a);
    };
    return ordinary == other.ordinary && instances == other.instances &&
        sameOwner(materials, other.materials) &&
        sameOwner(textures, other.textures) && sameOwner(regional, other.regional) &&
        sameOwner(coverage, other.coverage) &&
        matrix == other.matrix &&
        // Include the complete material-visible lighting block. Different
        // padding, if introduced later, can only cause an unnecessary miss.
        std::memcmp(&lighting, &other.lighting, sizeof(lighting)) == 0 &&
        instanceBuffer == other.instanceBuffer &&
        regionalCommands == other.regionalCommands && regionalCounts == other.regionalCounts &&
        lightRevision == other.lightRevision && meshGeneration == other.meshGeneration &&
        width == other.width && height == other.height && samples == other.samples &&
        regionalOcclusion == other.regionalOcclusion && occlusion == other.occlusion &&
        strictTransforms == other.strictTransforms;
  }
};
} // namespace ovr::detail
