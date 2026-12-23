// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdlib>
#include <ovr/detail/shadow_atlas.h>

namespace ovr::detail {
using ShadowViewEpochs = std::array<uint64_t, shadowViewLimit>;
inline bool shadowViewCacheEnabled() {
  const char *value = std::getenv("OVR_SHADOW_VIEW_CACHE");
  if (!value || std::strcmp(value, "1") == 0)
    return true;
  if (std::strcmp(value, "0") == 0)
    return false;
  throw std::invalid_argument("OVR_SHADOW_VIEW_CACHE must be 0 or 1");
}

// CPU dependency bookkeeping, independent of backend frame slots. Epochs are
// observed at submission and committed to image metadata only after enqueue.
// Old/new caster bounds use precisely the rasterizer's conservative culling.
class ShadowViewState {
public:
  ShadowViewEpochs epochs{}, staticEpochs{};
  // Consecutive updates (saturating) that each advanced a view's static epoch.
  // A long streak marks a static image that is replaced before it is reused,
  // e.g. cascades whose depth range follows moving scene bounds.
  std::array<uint8_t, shadowViewLimit> staticStreak{};

  void update(const ShadowScene &scene, const ShadowPlan &plan) {
    const bool changed = scene.revision != sceneRevision_;
    const bool unknown =
        changed &&
        (scene.allChanged || scene.changesFromRevision != sceneRevision_);
    // Bound dependency classification when a root edit moves many objects.
    // A broad dynamic update must not also refresh unchanged static images.
    constexpr size_t boundsLimit = 64;
    const bool broad =
        unknown || (changed && scene.changedBounds.size() > boundsLimit);
    const bool broadStatic =
        (unknown && scene.staticRevision != staticRevision_) ||
        (changed && scene.changedStaticBounds.size() > boundsLimit);
    for (uint32_t view = 0; view < plan.count; ++view) {
      const bool projection = view >= count_ || tileSize_ != plan.tileSize ||
                              matrices_[view] != plan.matrices[view] ||
                              depth_[view] != plan.depth[view];
      if (projection || broad ||
          (changed && intersects(plan.matrices[view], scene.changedBounds)))
        epochs[view] = ++clock_;
      const bool staticChanged =
          projection || broadStatic ||
          (changed &&
           intersects(plan.matrices[view], scene.changedStaticBounds));
      if (staticChanged)
        staticEpochs[view] = ++clock_;
      staticStreak[view] =
          staticChanged ? uint8_t(std::min(255, staticStreak[view] + 1)) : 0;
    }
    for (uint32_t view = plan.count; view < count_; ++view)
      staticStreak[view] = 0;
    matrices_ = plan.matrices;
    depth_ = plan.depth;
    count_ = plan.count;
    tileSize_ = plan.tileSize;
    sceneRevision_ = scene.revision;
    staticRevision_ = scene.staticRevision;
  }

  bool rangeChanged(const ShadowViewEpochs &previous, uint32_t first,
                    uint32_t count) const {
    if (first >= shadowViewLimit || count > shadowViewLimit - first)
      return true;
    for (uint32_t view = first; view < first + count; ++view)
      if (epochs[view] != previous[view])
        return true;
    return false;
  }

  static bool intersects(const ShadowMatrix &matrix,
                         std::span<const ShadowBounds> bounds) {
    if (bounds.empty())
      return false;
    const auto planes = shadowPlanes(matrix);
    for (const auto &box : bounds)
      if (shadowIntersects(planes, box))
        return true;
    return false;
  }

private:
  uint64_t clock_{}, sceneRevision_{}, staticRevision_{};
  uint32_t count_{}, tileSize_{};
  std::array<ShadowMatrix, shadowViewLimit> matrices_{};
  std::array<ShadowDepth, shadowViewLimit> depth_{};
};
} // namespace ovr::detail
