// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/renderer.h>
#include <ovr/detail/render_effects.h>
#include <stdexcept>

namespace ovr {
Renderer::Renderer(const RendererOptions &options)
    : Renderer(createBackend(options)) {}
Renderer::Renderer(std::unique_ptr<RenderBackend> backend)
    : backend_(std::move(backend)) {
  if (!backend_)
    throw std::invalid_argument("Renderer requires a backend");
}
Renderer::Renderer(uint32_t w, uint32_t h, bool validation, uint32_t samples)
    : Renderer(RendererOptions{w, h, validation, samples}) {}
Renderer::~Renderer() = default;
void Renderer::resize(uint32_t w, uint32_t h) { backend_->resize(w, h); }
void Renderer::setPresentationTarget(std::string_view product) {
  backend_->setPresentationTarget(product);
}
void Renderer::activateView(uint64_t identity, uint32_t w, uint32_t h) {
  backend_->activateView(identity, w, h);
}
void Renderer::releaseView(uint64_t identity) { backend_->releaseView(identity); }
void Renderer::upload(std::span<const Vertex> vertices,
                      std::span<const uint32_t> indices) {
  backend_->upload(vertices, indices);
}
void Renderer::uploadChunks(std::span<const GeometryChunk> chunks) {
  backend_->uploadChunks(chunks);
}
void Renderer::uploadTextures(std::span<const Texture> textures) {
  backend_->uploadTextures(textures);
}
void Renderer::setLightFieldRegion(const std::array<float, 3> &lo,
                                   const std::array<float, 3> &hi) {
  backend_->setLightFieldRegion(lo, hi);
}
void Renderer::uploadLights(std::span<const Light> lights) {
  backend_->uploadLights(lights);
}
DepthCapture Renderer::captureDepth(const DepthCaptureRequest &request) {
  if (!capabilities().depthCapture)
    throw std::runtime_error(
        "Selected backend does not support depth capture batches");
  return backend_->captureDepth(request);
}
std::vector<SelectionHit> Renderer::select(const SelectionRequest &request) {
  return backend_->select(request);
}
Frame Renderer::submit(const FrameRequest &request) {
  if (request.environmentVisibility.enabled && detail::environmentVisibilityEnabled(request.effects) &&
      !capabilities().environmentVisibility)
    throw std::runtime_error("Selected backend does not support environment visibility");
  if (request.depthOnly && (request.colorReadback || request.gpuCapture))
    throw std::invalid_argument("Depth-only frames cannot capture color");
  if (request.gpuCapture && !capabilities().gpuCapture)
    throw std::runtime_error("Selected backend does not support GPU capture");
  return backend_->submit(request);
}
Frame Renderer::submit(const std::array<float, 16> &matrix, bool readback,
                       std::span<const Instance> instances,
                       std::span<const Draw> draws, bool depthReadback,
                       const Lighting &lighting, bool gpuCapture) {
  return submit(FrameRequest{matrix, instances, draws, lighting, readback,
                             depthReadback, gpuCapture});
}
ColorBuffer Renderer::retainColorDeferred(Frame frame) {
  return backend_->retainColorDeferred(frame);
}
ColorBuffer Renderer::retainColor(Frame frame) {
  return backend_->retainColor(frame);
}
FrameView Renderer::waitView(Frame frame) { return backend_->waitView(frame); }
FrameResult Renderer::wait(Frame frame) {
  FrameResult output;
  wait(frame, output);
  return output;
}
void Renderer::wait(Frame frame, FrameResult &output) {
  const auto view = waitView(frame);
  output.gpuMilliseconds = view.gpuMilliseconds;
  output.rgba.assign(view.rgba.begin(), view.rgba.end());
  output.depth.assign(view.depth.begin(), view.depth.end());
  output.motion.assign(view.motion.begin(), view.motion.end());
}
const std::string &Renderer::deviceName() const {
  return backend_->deviceName();
}
BackendKind Renderer::backendKind() const noexcept { return backend_->kind(); }
BackendCapabilities Renderer::capabilities() const noexcept {
  return backend_->capabilities();
}
} // namespace ovr
