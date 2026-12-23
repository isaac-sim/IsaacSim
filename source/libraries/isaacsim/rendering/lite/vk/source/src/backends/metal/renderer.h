// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/backend.h>
#include <memory>

namespace ovr {
// Metal implementation of the shared RenderBackend contract. Offscreen only:
// no swapchain/presentation. Native interop (OpaqueFd/CUDA) is deliberately not
// implemented here. Retained GPU capture includes ColorStorage::copyToHost.
// See docs/backend-interface.md for conventions and current limitations, and
// src/backends/vulkan for the reference implementation.
class MetalBackend final : public RenderBackend {
public:
  explicit MetalBackend(const RendererOptions &);
  ~MetalBackend() override;
  BackendKind kind() const noexcept override { return BackendKind::Metal; }
  BackendCapabilities capabilities() const noexcept override;
  void resize(uint32_t width, uint32_t height) override;
  void upload(std::span<const Vertex>, std::span<const uint32_t>) override;
  void uploadChunks(std::span<const GeometryChunk>) override;
  void uploadTextures(std::span<const Texture>) override;
  void uploadLights(std::span<const Light>) override;
  Frame submit(const FrameRequest &) override;
  DepthCapture captureDepth(const DepthCaptureRequest &) override;
  // Snapshot this frame's color into an immutable buffer that outlives resize
  // and renderer destruction. Requires the frame to have requested gpuCapture.
  ColorBuffer retainColor(Frame) override;
  FrameView waitView(Frame) override;
  const std::string &deviceName() const override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
std::unique_ptr<RenderBackend> createMetalBackend(const RendererOptions &);
} // namespace ovr
