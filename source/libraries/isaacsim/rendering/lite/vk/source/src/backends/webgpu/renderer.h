// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/backend.h>
#include <ovr/detail/texture_reuse.h>

#include <memory>

namespace ovr {
// WebGPU implementation of the shared RenderBackend contract, built on Dawn
// natively and on the browser's WebGPU through Emscripten. Offscreen only.
// Pass structure, bindings and shaders follow src/backends/vulkan; README.md
// lists each WebGPU substitution and the features that remain Vulkan-only.
class WebGpuBackend final : public RenderBackend, public detail::TextureReuseBackend {
public:
  explicit WebGpuBackend(const RendererOptions &);
  ~WebGpuBackend() override;
  BackendKind kind() const noexcept override { return BackendKind::WebGPU; }
  BackendCapabilities capabilities() const noexcept override;
  void resize(uint32_t width, uint32_t height) override;
  void setPresentationTarget(std::string_view product) override;
  void upload(std::span<const Vertex>, std::span<const uint32_t>) override;
  void uploadChunks(std::span<const GeometryChunk>) override;
  void uploadTextures(std::span<const Texture>) override;
  // Reused images copy GPU-to-GPU from their previous bucket layer, or resample from it when the
  // bucket extent changed and the caller omitted their bytes.
  void uploadTexturesWithReuse(std::span<const Texture>, std::span<const uint32_t> previousIndices,
                               detail::TextureCoverageChange) override;
  // Entries without bytes or a reuse source keep their layer until written.
  bool acceptsPendingTextures() const override { return true; }
  void writeTextures(std::span<const uint32_t> indices, std::span<const Texture> textures) override;
  void uploadLights(std::span<const Light>) override;
  void setLightFieldRegion(const std::array<float, 3> &, const std::array<float, 3> &) override;
  Frame submit(const FrameRequest &) override;
  DepthCapture captureDepth(const DepthCaptureRequest &) override;
  // Explicit synchronous pick: identities and depth of the rectangle, read back on the CPU.
  std::vector<SelectionHit> select(const SelectionRequest &) override;
  ColorBuffer retainColor(Frame) override;
  ColorBuffer retainColorDeferred(Frame) override;
  FrameView waitView(Frame) override;
  const std::string &deviceName() const override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
std::unique_ptr<RenderBackend> createWebGpuBackend(const RendererOptions &);
} // namespace ovr
