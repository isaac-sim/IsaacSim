// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>

namespace ovr::detail {
// Renderer-owned, validated SPIR-V for one material class. No SDK handles.
struct MaterialProgramCode {
  std::span<const uint32_t> vertex, fragment;
  // Optional authoring coverage pass, supplied together. Color-only clients
  // need not prepare it.
  std::span<const uint32_t> selectionVertex, selectionFragment;
  // Optional depth-only cutout pass for public multi-view capture.
  std::span<const uint32_t> depthVertex, depthFragment;
  // Optional class-specialized visible-surface material preparation module.
  // Empty for legacy/baked classes in a mixed scene.
  std::span<const uint32_t> rasterCaptureFragment;
  // Optional shared raster Lit visibility path. The ID pass applies the same
  // material opacity as forward shading; the resolve evaluates only winners.
  // All four modules must be supplied together. GPU-camera draws additionally
  // require the matching ID vertex and a compatible camera/material layout.
  std::span<const uint32_t> surfaceIdVertex, surfaceIdFragment;
  std::span<const uint32_t> surfaceResolveVertex, surfaceResolveFragment;
  std::span<const uint32_t> surfaceIdGpuVertex;
  // Shadow map coverage uses the same material opacity and instance record as
  // camera depth. The capture pair preserves GPU-generated shadow work.
  std::span<const uint32_t> shadowVertex;
  std::span<const uint32_t> shadowCaptureVertex, shadowCaptureFragment;
  // Optional compact material pass for separated diffuse lighting.
  std::span<const uint32_t> diffusePrepareFragment;
  // Set only by the renderer's standard mesh program compiler. Custom vertex
  // programs remain on their original geometry path.
  bool standardMeshVertex{};
  // Optional grouped 4x visible-surface resolve. Uses surfaceResolveVertex,
  // shades each distinct winning primitive once, and writes its sample mask.
  // Kept separate from the 1x module and appended for aggregate compatibility.
  std::span<const uint32_t> surfaceResolveMsaaFragment;
  // Optional grouped 4x companion which reads cached multisample shadow
  // receivers. The uncached module must not statically reference those images:
  // shadow-off frames do not allocate or bind them.
  std::span<const uint32_t> surfaceResolveMsaaCachedFragment;
  // The deferred diffuse module supports specialization constant 0=false to
  // omit opacity evaluation/discard while retaining identical opaque output.
  // Opacity must have no side effects required by the remaining evaluation.
  // Set by the standard compiler; arbitrary custom modules default to false.
  // Selection additionally requires a retained per-batch constant-one proof.
  bool diffusePrepareCanSkipOpacity{};
  // Optional deferred-only standard vertex module. Reads the submitted frame's
  // mat4 transform prefix at set 0 / OVR_DIFFUSE_INSTANCE_TRANSFORMS_BINDING,
  // indexed by gl_InstanceIndex (including firstInstance). All other inputs,
  // varyings and position arithmetic match vertex. The backend retains vertex
  // as the fallback when this optional storage binding/range is unavailable.
  // Empty for custom/older modules; requires diffusePrepareFragment and the
  // standardMeshVertex contract. Appended for aggregate compatibility.
  std::span<const uint32_t> diffusePrepareVertex;
  // Optional companion to diffusePrepareVertex which additionally reads the
  // resident float vertex words at set 0 / OVR_DIFFUSE_GEOMETRY_BINDING. Position
  // remains an ordinary vertex attribute; color/normal/UV use gl_VertexIndex,
  // including baseVertex. Push words 68/72 hold total vertex count/split layout.
  // Values, arithmetic and varyings match the matrix-only companion. Requires
  // both existing diffuse modules and standardMeshVertex; the backend falls
  // back when this optional descriptor or the full geometry range is unavailable.
  std::span<const uint32_t> diffusePrepareGeometryVertex;
  // Optional AO geometry pair. Evaluates the same material opacity/UV bindings
  // as color and writes the world normal to RGBA16F. Ordinary AO uses aoVertex;
  // standard regional geometry substitutes its compatible immutable vertex.
  // Missing companions leave AO disabled for generated-material frames.
  std::span<const uint32_t> aoVertex, aoFragment;
};
struct MaterialRecordInput {
  std::span<const std::byte> arguments, resources;
  std::span<const uint32_t> argumentWords, shaderClasses;
  // One byte per frame instance. Nonzero means the program can blend; a
  // positive Instance::opacityThreshold still selects cutout coverage.
  std::span<const uint8_t> blending;
  // Optional affine map from the resident vertex UV to the program's authored
  // coordinates: uv * xy + zw. Empty means identity. Keeps late material
  // preparation independent of the geometry's existing texture convention.
  std::span<const std::array<float,4>> uvTransforms;
  // Optional publication-time coverage certificate, one byte per instance.
  // Zero proves the program's opacity is identically one; nonzero or an empty
  // span leaves custom-program coverage unknown. Fixed common records derive
  // coverage from their validated schema. This is independent of blending: a binary
  // procedural cutout does not blend but cannot act as a solid occluder.
  // Legacy Instance opacity factors still apply. Custom programs may omit it;
  // the backend never interprets their arbitrary argument layouts.
  std::span<const uint8_t> needsCoverage;
};
// Optional renderer capability. The provider can submit one shared material
// table without depending on Vulkan handles or backend implementation types.
// The module representation is portable SPIR-V; a Metal implementation will
// need to translate it before creating pipelines.
class MaterialProgramBackend {
public:
  virtual ~MaterialProgramBackend() = default;
  // Replace the live library without cancelling an unpublished background
  // candidate (for example, when adding provisional selection/depth variants).
  // Scene-generation changes must explicitly discard their pending candidate.
  virtual void prepareMaterialPrograms(std::span<const MaterialProgramCode>) = 0;
  // Copy the modules and prepare an unpublished forward library in the
  // background. A replacement request discards the previous candidate. The
  // old published library remains usable until publishPreparedMaterialPrograms
  // succeeds; poll never waits for driver pipeline compilation.
  virtual void beginMaterialProgramPreparation(
      std::span<const MaterialProgramCode>,
      std::span<const uint8_t> blendingClasses = {}) = 0;
  virtual bool materialProgramPreparationReady() const noexcept = 0;
  virtual bool publishPreparedMaterialPrograms() = 0;
  virtual void discardPreparedMaterialPrograms() = 0;
  // One multi-class Lit fragment dispatch shares a forward pipeline while
  // shaderClasses in the material records retain their original class IDs.
  // The caller owns the SPIR-V only until this call returns.
  virtual void prepareRasterLitForwardProgram(uint32_t classCount,
      const MaterialProgramCode &combined) = 0;
  // Query construction-time Vulkan features before collecting a scene for the
  // base Lit path (no shadows, GI or reflections). No scene state is changed.
  virtual bool supportsRasterLitSimple() const noexcept = 0;
  // Request compact material modules for the current diffuse workload.
  virtual bool wantsDeferredDiffusePrograms() const noexcept { return false; }
  // Camera visibility may consume coverage-only geometry before color shading.
  virtual bool wantsCameraDepthPrograms() const noexcept { return false; }
  // Prepare the grouped visibility companion only when this backend uses 4x
  // surface shading; ordinary 1x material preparation need not compile it.
  virtual bool wantsMultisampleSurfacePrograms() const noexcept { return false; }
  // A backend may prepare the blended forward variant while provisional MDL
  // materials are displayed. Keep those materials until the variant is ready
  // so publishing a newly blended surface cannot stall an interactive frame.
  virtual bool deferredOpacityPipelineReady() const noexcept { return true; }
  // For Lit frames with FrameRequest::allowProvisionalPipeline, data can publish
  // independently of full color-pipeline compilation. Frames stay provisional
  // while the renderer shades transparent surfaces through its preview path.
  virtual bool supportsProvisionalMaterialShading() const noexcept { return false; }
  virtual void setMaterialRecords(const MaterialRecordInput &) = 0;
  virtual void clearMaterialRecords() = 0;
  // The same argument/resource/instance ownership with a fixed evaluator.
  // shaderClasses carries OVR_MATERIAL_INSTANCE_* kinds, not shader IDs.
  // Publication requires no compiled program library. Unsupported backends
  // keep their existing material preparation policy.
  virtual bool supportsCommonMaterialRecords() const noexcept { return false; }
  virtual void setCommonMaterialRecords(const MaterialRecordInput &) {
    throw std::logic_error("Common material records are not supported");
  }
};
} // namespace ovr::detail
