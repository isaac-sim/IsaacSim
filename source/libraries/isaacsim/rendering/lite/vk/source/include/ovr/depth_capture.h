// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <memory>
#include <ovr/scene.h>
#include <ovr/instance_view.h>
#include <stdexcept>

namespace ovr {
// A batch shares resident geometry, textures and these instance/draw spans.
// Each matrix produces one top-down, single-sample depth layer. Dimensions are
// independent of the main frame. Empty instance/draw spans follow FrameRequest.
// Use origin-relative instance translations/matrices for local probe captures.
struct DepthCaptureRequest {
  uint32_t width{}, height{};
  std::span<const std::array<float, 16>> viewProjections;
  std::span<const Instance> instances;
  std::span<const Draw> draws;
  std::span<const InstanceTransform> instanceTransforms{};
  const InstanceTransformSource* instanceTransformSource{};
  InstanceView instanceView() const {
    return {instances, nullptr, instanceTransforms, nullptr, instanceTransformSource};
  }
};
class DepthStorage {
public:
  virtual ~DepthStorage() = default;
  // Explicit synchronous readback. Serialize with renderer submissions and
  // other readbacks. Packed layers, top-down float32 depth; clear is exactly 1.
  virtual void copyToHost(std::span<float>) const = 0;
};
// Completed, immutable GPU storage; survives frame reuse, resize, scene uploads
// and renderer destruction. Capturing never allocates/copies host depth pixels.
struct DepthCapture {
  uint32_t width{}, height{}, layers{};
  // Zero when the selected queue does not support timestamp queries.
  double gpuMilliseconds{};
  std::shared_ptr<const DepthStorage> storage;
  void copyToHost(std::span<float> destination) const {
    if (!storage || destination.size() != size_t(width) * height * layers)
      throw std::invalid_argument("Depth capture size mismatch");
    storage->copyToHost(destination);
  }
};
} // namespace ovr
