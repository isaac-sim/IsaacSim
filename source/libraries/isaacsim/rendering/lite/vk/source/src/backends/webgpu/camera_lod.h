// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/detail/camera_lod.h>
#include <ovr/geometry_lod.h>
#include <ovr/geometry_lod_queue.h>
#include <ovr/scene.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <unordered_map>
#include <vector>

namespace ovr {
// Whole-range camera LOD for a backend that resolves draws on the CPU: the WebGPU counterpart of
// the Vulkan backend's GPU-selected candidates (CameraWork::LodState), with the same preparation
// policy and chains (detail::cameraLodOptions). Candidates are draw ranges of at least 384 indices,
// prepared in the background most-triangles-first (index count times instances). A prepared chain's
// indices are appended to the index buffer after the scene's own, within the capacity the caller
// reserved; draws then select a level per instance with detail::LodProjection. Unlike Vulkan there
// is no hysteresis: a level changes exactly at its threshold.
class WebGpuCameraLods {
public:
  struct Level {
    uint32_t firstIndex{}, indexCount{};
    float error{};
  };
  // Preparation threads start with the first publish(), after a scene's loading threads: in a
  // browser, all threads share one fixed pool. When they cannot start, nothing is prepared and
  // draws keep their source geometry.
  explicit WebGpuCameraLods(bool largeScene);
  ~WebGpuCameraLods();
  WebGpuCameraLods(const WebGpuCameraLods &) = delete;
  WebGpuCameraLods &operator=(const WebGpuCameraLods &) = delete;
  // Replace the geometry candidates address and discard every candidate. The index buffer holds the
  // chunks' indices first and has room for indexCapacity indices in all.
  void reset(std::span<const GeometryChunk>, uint32_t indexCapacity);
  // A draw range's published levels, finest first; empty while it has none. Registers new
  // candidates. A returned span stays valid while revision() is unchanged.
  std::span<const Level> levels(const Draw &);
  // Advances whenever a range's levels change (publish(), reset()).
  uint64_t revision() const { return revision_; }
  // Admit waiting candidates and publish prepared ones: write(firstIndex, indices) stores a chain's
  // indices before any draw can select them. Writes at most about byteBudget bytes per call.
  void publish(const std::function<void(uint32_t, std::span<const uint32_t>)> &write,
               size_t byteBudget);
  // The coarsest of a draw's levels whose error projects within the threshold (camera_lod.glsl);
  // null keeps the source geometry.
  const Level *select(std::span<const Level> levels,
                      const detail::LodProjection &projection) const {
    for (size_t k = projection.valid() ? levels.size() : 0; k > 0; --k)
      if (projection.pixels(levels[k - 1].error) <= pixels_) return &levels[k - 1];
    return nullptr;
  }

private:
  struct Source {
    uint32_t firstVertex{}, firstIndex{}, count{};
    std::shared_ptr<const GeometryStorage> owner;
  };
  struct Entry {
    uint64_t priority{};
    geometry::LodQueue::Request request;
    std::vector<Level> levels;
  };
  bool largeScene_{};
  float pixels_{};
  std::unique_ptr<geometry::LodQueue> queue_;
  bool unavailable_{};
  std::vector<Source> sources_;
  std::unordered_map<uint64_t, Entry> entries_;
  std::vector<uint64_t> waiting_;
  size_t cursor_{};
  bool prioritiesChanged_{};
  uint64_t revision_{1};
  uint32_t nextIndex_{}, capacity_{};
};
} // namespace ovr
