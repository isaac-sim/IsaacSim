// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/backend.h>

namespace ovr {
// Single submission owner. Mesh uploads replace the current scene. Frame tokens
// remain valid until their ring slot is reused; stale tokens are rejected.
class Renderer {
public:
  explicit Renderer(const RendererOptions &);
  explicit Renderer(std::unique_ptr<RenderBackend>);
  Renderer(uint32_t width, uint32_t height, bool validation = false,
           uint32_t samples = 1);
  ~Renderer();
  Renderer(const Renderer &) = delete;
  Renderer &operator=(const Renderer &) = delete;
  // Waits for pending work and replaces outputs; preserves geometry/pipeline.
  // Successful size changes invalidate all frame tokens. Same size is a no-op.
  void resize(uint32_t width, uint32_t height);
  // Names the render product of the next submissions, for per-product
  // presentation; see RenderBackend.
  void setPresentationTarget(std::string_view product);
  // Requires capabilities().retainedViews. Identity zero is the default view.
  // Switching expires ordinary frame tokens, but preserves retained outputs.
  // Inactive views may be evicted under memory pressure, losing motion history.
  void activateView(uint64_t identity, uint32_t width, uint32_t height);
  void releaseView(uint64_t identity);
  void upload(std::span<const Vertex>, std::span<const uint32_t>);
  // Upload concatenated geometry without requiring caller-side flattening.
  // Input spans are consumed before returning.
  void uploadChunks(std::span<const GeometryChunk>);
  // Replace resident RGBA textures in their declared format; input is consumed before returning.
  // Uses supplied mips or generates a full chain. Instance indices address this
  // array.
  void uploadTextures(std::span<const Texture>);
  // Replace persistent direct lights. Input is consumed before return; frame
  // slots retain their previous light data until GPU work completes.
  // These add to Lighting's legacy key/fill pair; zero those radiances when
  // supplying all direct illumination through this list.
  void uploadLights(std::span<const Light>);
  // Receiver region for the far-field light grid (Backend::setLightFieldRegion).
  void setLightFieldRegion(const std::array<float, 3> &lo, const std::array<float, 3> &hi);
  // Empty instances use one identity transform. Empty draws render the entire
  // index buffer with every instance. Draw indices address the shared vertex
  // buffer; firstInstance selects a slice of this frame's transform array.
  // Input spans are consumed before returning; callers may immediately reuse
  // them.
  Frame submit(const FrameRequest &);
  std::vector<SelectionHit> select(const SelectionRequest &);
  // One completed batch, one instance upload; no main-frame resize or slot use.
  DepthCapture captureDepth(const DepthCaptureRequest &);
  Frame submit(const std::array<float, 16> &viewProjection,
               bool readback = false, std::span<const Instance> instances = {},
               std::span<const Draw> draws = {}, bool depthReadback = false,
               const Lighting &lighting = {}, bool gpuCapture = false);
  // Transfer this frame's GPU buffer into an immutable, retained snapshot.
  // Consumes GPU capture: subsequent native export/retainColor calls on the
  // same token fail. Host readback and wait remain available.
  ColorBuffer retainColor(Frame);
  // Own the output immediately, observing production via ColorBuffer::wait.
  ColorBuffer retainColorDeferred(Frame);
  // Read-only mapped staging data. Valid until this slot is submitted again,
  // output dimensions/view change, or the renderer is destroyed. No CPU copy.
  FrameView waitView(Frame);
  FrameResult wait(Frame);
  // Reuse caller-owned output allocations across frames.
  void wait(Frame, FrameResult &output);
  const std::string &deviceName() const;
  BackendKind backendKind() const noexcept;
  BackendCapabilities capabilities() const noexcept;
  template <class Interface> Interface *backendInterface() const noexcept {
    return dynamic_cast<Interface *>(backend_.get());
  }

private:
  std::unique_ptr<RenderBackend> backend_;
};
} // namespace ovr
