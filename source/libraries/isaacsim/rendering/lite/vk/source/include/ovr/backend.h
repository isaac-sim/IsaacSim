// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/depth_capture.h>
#include <ovr/frame.h>
#include <ovr/selection.h>
#include <ovr/light.h>
#include <ovr/indirect_lighting.h>
#include <ovr/area_shadows.h>
#include <ovr/filterable_area_shadows.h>
#include <ovr/gi_visibility_reuse.h>
#include <array>
#include <stdexcept>
#include <string>
#include <string_view>

namespace ovr {
enum class BackendKind { Default, Vulkan, Metal, WebGPU };
enum class RasterPreset { Automatic, Fast, Quality };
// Automatic honors OVR_RASTER_PRESET=fast|quality and otherwise selects Fast.
// Explicit C++ presets take precedence over that environment setting.
RasterPreset resolveRasterPreset(RasterPreset = RasterPreset::Automatic);
struct RendererOptions {
  uint32_t width{}, height{};
  bool validation{};
  uint32_t samples{1};
  BackendKind backend{BackendKind::Default};
  // Render each axis at ceil(output * percent / 100), then spatially resolve
  // requested outputs on the GPU. 100 preserves native rendering. Depth uses
  // nearest samples; motion remains measured in output pixels. No history.
  uint32_t renderScalePercent{100};
  // Fast selects affordable raster lighting where supported. Individual
  // diagnostic controls still override it; explicit 4x samples retain MSAA.
  RasterPreset preset{RasterPreset::Automatic};
  // SceneProbes adds runtime bounce lighting; Environment preserves the
  // existing fast lighting. Runtime effect switches still apply per frame.
  IndirectLightingOptions indirectLighting{};
  // Optional current-frame opaque screen reflections, with environment
  // fallback. Vulkan 1x; FrameRequest.effects.reflections controls work.
  bool screenSpaceReflections{};
  AreaShadowOptions areaShadows{};
  FilterableAreaShadowOptions filterableAreaShadows{};
  GiVisibilityReuseOptions giVisibilityReuse{};
  // Scene-scale policy for very large scenes (see docs/dsx-realtime.md):
  // whole-range LOD, contribution culling, state-sorted camera work, no
  // occlusion seeds and a local-light energy cutoff become the defaults.
  // Every individual environment setting still overrides its default.
  bool largeScene{};
};
struct BackendCapabilities {
  bool gpuCapture{}; // retainColor is supported; native interop is separate.
  bool gpuTimestamps{};
  uint32_t framesInFlight{};
  // Retained GPU depth batches, independent of frame slots.
  bool depthCapture{};
  bool environmentVisibility{};
  // This renderer was constructed with scene-to-scene diffuse transport.
  bool sceneDiffuseGI{};
  bool screenSpaceReflections{};
  bool retainedAreaShadows{};
  bool selection{};
  bool selectionOutlines{};
  bool debugLines{};
  bool wireframe{};
  bool meshEdges{};
  bool dmaBufCapture{}; // Linux linear RGBA8 DMA-BUF export.
  bool retainedViews{}; // Explicit view identities share scene resources.
};

// Frame-level boundary, deliberately not a command-by-command graphics API.
// One submission owner serializes calls. Borrowed input spans are consumed
// before return; optional immutable GeometryChunk ownership may be retained.
// Implementations own uploads, scheduling, completion and frame slots.
// Construction may run on a worker; ownership is joined and transferred before
// any calls on the submission thread. Do not require creator-thread affinity.
// See docs/backend-interface.md for coordinate, output and lifetime contracts.
class RenderBackend {
public:
  virtual ~RenderBackend() = default;
  virtual BackendKind kind() const noexcept = 0;
  virtual BackendCapabilities capabilities() const noexcept = 0;
  virtual const std::string &deviceName() const = 0;
  virtual void resize(uint32_t width, uint32_t height) = 0;
  // Names the render product whose frames the next submissions draw, for
  // backends that present frames to a target chosen per product (a browser
  // canvas). Empty names no product. Others ignore it.
  virtual void setPresentationTarget(std::string_view) {}
  // Zero names the default view. A switch expires ordinary frame tokens;
  // retained outputs keep their existing lifetime. Inactive attachments may
  // be evicted under memory pressure, resetting that view's correspondence.
  virtual void activateView(uint64_t, uint32_t, uint32_t) {
    throw std::runtime_error("Backend does not support retained views");
  }
  virtual void releaseView(uint64_t) {
    throw std::runtime_error("Backend does not support retained views");
  }
  virtual void upload(std::span<const Vertex>, std::span<const uint32_t>) = 0;
  virtual void uploadChunks(std::span<const GeometryChunk>) = 0;
  virtual void uploadTextures(std::span<const Texture>) = 0;
  virtual void uploadLights(std::span<const Light>) {
    throw std::runtime_error("Backend does not support direct-light lists");
  }
  // World region whose receivers the far-field light grid covers (the scene's
  // bounds). Applies from the next uploadLights; backends without a far field
  // ignore it, and so does a backend before any region is set.
  virtual void setLightFieldRegion(const std::array<float, 3> &,
                                   const std::array<float, 3> &) {}
  virtual Frame submit(const FrameRequest &) = 0;
  virtual std::vector<SelectionHit> select(const SelectionRequest &) {
    throw std::runtime_error("Backend does not support selection queries");
  }
  virtual DepthCapture captureDepth(const DepthCaptureRequest &) {
    throw std::runtime_error("Backend does not support depth capture batches");
  }
  virtual FrameView waitView(Frame) = 0;
  // Optional CPU-ahead path. Owned completion must outlive slot reuse and
  // renderer destruction. Synchronous backends may return ready storage.
  virtual ColorBuffer retainColorDeferred(Frame frame) { return retainColor(frame); }
  virtual ColorBuffer retainColor(Frame) {
    throw std::runtime_error("Backend does not support retained GPU color");
  }
};

const char *backendName(BackendKind) noexcept;
BackendKind defaultBackend() noexcept;
bool backendAvailable(BackendKind) noexcept;
std::unique_ptr<RenderBackend> createBackend(const RendererOptions &);
} // namespace ovr
