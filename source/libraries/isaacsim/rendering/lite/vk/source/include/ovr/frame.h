// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <memory>
#include <stdexcept>
#include <ovr/scene.h>
#include <ovr/instance_view.h>
#include <ovr/render_effects.h>
#include <ovr/selection_outline.h>
#include <ovr/debug_lines.h>
#include <ovr/mesh_edges.h>
#include <ovr/filterable_area_shadows.h>
#include <ovr/gi_visibility_reuse.h>
#include <utility>
#include <vector>

namespace ovr {
template<class T> class RetainedRecords;
struct Frame {
  uint64_t serial;
  uint32_t slot;
  // This submission used a temporary pipeline while the requested pipeline
  // compiled. Completion of that job cannot upgrade an already rendered frame.
  bool provisional{};
  // Scene-probe GI still holds invalidated work after this submission: its
  // bounce light mixes the previous lighting until later frames finish it.
  bool converging{};
};
// Previous minus current position in top-down output pixels. Previous public
// forward depth is in [0,1]. valid=0 means no reliable geometric correspondence; this
// is not a visibility, material or lighting-history acceptance test.
struct MotionVector {
  float x{}, y{}, previousDepth{}, valid{};
};
struct FrameView {
  // Zero when the selected queue does not support timestamp queries.
  double gpuMilliseconds;
  std::span<const uint8_t> rgba;
  std::span<const float> depth;
  std::span<const MotionVector> motion;
};
struct FrameResult {
  // Zero when the selected queue does not support timestamp queries.
  double gpuMilliseconds;
  std::vector<uint8_t> rgba;
  // Forward NDC depth in [0,1], top-down; clear pixels are exactly 1.
  // Backends may use reverse-Z internally and convert on host readback.
  std::vector<float> depth;
  std::vector<MotionVector> motion;
};

// No API handles in shared code. Backends may additionally implement typed
// interop interfaces (for example interop/opaque_fd.h) on their storage object.
class ColorStorage {
public:
  virtual ~ColorStorage() = default;
  // Output production is independent of submission and slot lifetime. Zero
  // polls; UINT64_MAX waits indefinitely. False means retryable timeout;
  // failures throw. Existing synchronous storage is already complete.
  virtual bool wait(uint64_t timeoutNs) const { (void)timeoutNs; return true; }
  // Synchronous packed RGBA8 readback through the owning backend. The span
  // must match the captured image size. Finish native consumer work before
  // reading. Serialize with backend submissions, unless the storage also
  // implements DmaBufColor (interop/dma_buf.h), which allows any thread.
  virtual void copyToHost(std::span<uint8_t> destination) const = 0;
};

// Immutable retained output. The storage implementation keeps its device alive.
// External reads/imports must end before the last copy is released. There is no
// assumption about a platform handle or host address in this common type.
class ColorBuffer {
public:
  ColorBuffer() = default;
  explicit ColorBuffer(std::shared_ptr<ColorStorage> storage)
      : storage_(std::move(storage)) {}
  explicit operator bool() const noexcept { return bool(storage_); }
  bool wait(uint64_t timeoutNs) const {
    if (!storage_) throw std::invalid_argument("Empty retained color buffer");
    return storage_->wait(timeoutNs);
  }
  void copyToHost(std::span<uint8_t> destination) const {
    if (!storage_)
      throw std::invalid_argument("Empty retained color buffer");
    storage_->copyToHost(destination);
  }
  template <class Interface> Interface *interface() const noexcept {
    return dynamic_cast<Interface *>(storage_.get());
  }

private:
  std::shared_ptr<ColorStorage> storage_;
};

// Experimental directional-depth environment visibility. World-space bounds
// define the numerical origin and bias scale; disabled by default while qualified.
struct EnvironmentVisibility {
  std::array<float, 3> minimum{}, maximum{};
  bool enabled{};
};
struct FrameRequest {
  std::array<float, 16> viewProjection{1, 0, 0, 0, 0, 1, 0, 0,
                                       0, 0, 1, 0, 0, 0, 0, 1};
  std::span<const Instance> instances{};
  std::span<const Draw> draws{};
  Lighting lighting{};
  bool colorReadback{}, depthReadback{}, gpuCapture{};
  // Linux local-presentation request. When gpuCapture is true, retain a
  // dedicated DMA-BUF allocation with a linear packed RGBA8 layout instead
  // of the default OPAQUE_FD allocation. Unsupported devices reject the
  // request; ordinary GPU capture and CUDA interop remain unchanged.
  bool dmaBufCapture{};
  // Render only opaque/cutout depth, with the same culling and MSAA resolve as
  // a color frame. Blended surfaces do not write depth. No lighting or color
  // output is produced; colorReadback and gpuCapture must both be false.
  bool depthOnly{};
  EnvironmentVisibility environmentVisibility{};
  // Optional stable keys, one per input instance (one for the implicit
  // identity instance). Zero, missing or duplicate keys disable correspondence.
  // Keys identify objects, never positions in a compacted instance array.
  std::span<const uint64_t> instanceKeys{};
  // Discard temporal correspondence without changing spatial capture fits.
  bool resetHistory{}, motionReadback{};
  // Start a new scene incarnation, including spatial capture fits. Implies
  // resetHistory, even when lighting is disabled for this submission. Ordinary
  // camera/object motion and material edits do not require a scene reset.
  bool resetScene{};
  // Prepare alpha/cutout pipeline variants before a pending material update
  // starts using them. This affects pipeline preparation only, not coverage.
  bool prepareOpacityPipelines{};
  // Interactive providers can show a compact diffuse approximation while
  // the first full Lit surface pipeline compiles. Direct callers retain a
  // complete first frame unless they explicitly request this behavior.
  bool allowProvisionalPipeline{};
  // Applies to this submission without changing resident scene/material data.
  RenderEffects effects{};
  SelectionOutlines selection{};
  // Maximum fresh probe updates for this submission when probe GI is enabled.
  // Zero uses the configured default. Changing the budget preserves history;
  // it changes convergence latency, not the converged lighting estimator.
  uint32_t indirectUpdateBudget{};
  // Fresh finite-emitter proposals; zero uses configured defaults. Only the
  // retained experimental mode consumes this. Changing it preserves history.
  uint32_t areaShadowUpdateBudget{};
  // -1 inherits the renderer setting; zero requests strict reconstruction.
  float areaShadowVisibilityUncertainty{-1};
  FilterableAreaShadowEvaluation filterableAreaShadows{};
  GiVisibilityReuseEvaluation giVisibilityReuse{};
  // Consumed during submit; lines composite after scene shading, before outlines.
  std::span<const DebugLine> debugLines{};
  Wireframe wireframe{};
  // Retained local edge records; GPU transforms use this frame's instances.
  MeshEdges meshEdges{};
  // Optional renderer-owned source of the exact instances span, consumed before
  // submit returns. Backends may use its bounded change history; snapshot-only
  // callers retain full comparison. This does not assert stage change coverage.
  const RetainedRecords<Instance>* retainedInstances{};
  // Optional authoritative contiguous matrices; when supplied, matrix fields
  // in instances are ignored. Materials and transforms retain independent
  // histories. Both streams are consumed before submit returns.
  std::span<const InstanceTransform> instanceTransforms{};
  const RetainedRecords<InstanceTransform>* retainedInstanceTransforms{};
  // Alternative authoritative parent/local source. CPU consumers resolve worlds
  // lazily; backends may compose admitted factors on the GPU. Mutually exclusive
  // with the contiguous transform stream. Consumed before submit returns.
  const InstanceTransformSource* instanceTransformSource{};
  // Opt into the geometry-relative position-error limit for GPU-composed
  // Vulkan transforms. Relaxed default retains structural, finite/range and
  // winding checks. CPU world queries and Metal transforms are unchanged.
  bool strictTransformPrecision{};
  // Optional immutable identity of the draws contents. A caller that keeps a
  // draw list unchanged across frames passes the same owner each frame and a
  // new one whenever any draw changes. Equal identities let the backend skip
  // per-draw validation and comparison (millions of draws in large scenes).
  std::shared_ptr<const void> drawsIdentity{};
  InstanceView instanceView() const {
    return {instances, retainedInstances, instanceTransforms, retainedInstanceTransforms,
            instanceTransformSource};
  }
};
} // namespace ovr
