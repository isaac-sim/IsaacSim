// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../material_programs.h"
#include <string>
#include <string_view>
#include <vector>
namespace ovr::detail {
// Shader classes own their modules independently of translator/SDK lifetime.
// Views are borrowed until this object is moved, changed or destroyed.
struct CompiledMaterialPrograms {
  std::vector<uint32_t> vertex;
  std::vector<std::vector<uint32_t>> fragments;
  std::vector<uint32_t> selectionVertex;
  std::vector<std::vector<uint32_t>> selectionFragments;
  std::vector<uint32_t> depthVertex;
  std::vector<std::vector<uint32_t>> depthFragments;
  std::vector<std::vector<uint32_t>> rasterCaptureFragments;
  std::vector<std::vector<uint32_t>> diffusePrepareFragments;
  std::vector<uint32_t> diffusePrepareVertex;
  std::vector<uint32_t> diffusePrepareGeometryVertex;
  std::vector<uint32_t> aoVertex;
  std::vector<std::vector<uint32_t>> aoFragments;
  std::vector<MaterialProgramCode> views() const;
};
// Compile already-deduplicated diffuse classes against embedded renderer pass
// sources and native record bindings. No files, processes, SDK calls or GPU
// work. Does not retain source views or publish partial results on failure.
// The vertex module is shared by all classes; parameter edits do not call this.
// Color and opacity entry points evaluate independently: skipping opacity must
// not remove side effects needed by color. Standard MDL assembly satisfies this.
CompiledMaterialPrograms compileForwardMaterialPrograms(
    std::span<const std::string> classes, bool includeSelection = false,
    bool includeDepth = false,
    std::span<const uint8_t> rasterCaptureClasses = {},
    bool includeDiffusePrepare = false, bool includeAo = false);
// AO-only upgrades preserve already compiled color/depth modules. One vertex
// serves every class; parameter-only changes do not compile any modules.
struct CompiledMaterialAoPrograms {
  std::vector<uint32_t> vertex;
  std::vector<std::vector<uint32_t>> fragments;
};
CompiledMaterialAoPrograms compileMaterialAoPrograms(
    std::span<const std::string> classes, bool rasterDispatch = false);
// Compile a compact, multi-class raster MDL dispatch into the visibility
// buffer's Lit surface resolve. Feature names correspond to the renderer's
// existing shader variants. HDR/GI and reflection guides must be paired;
// probe and reconstructed-visibility variants can be selected independently.
// More specialized paths still require their own binding/image checks.
// Multisample final color groups four identity samples; single-pixel visibility
// and reflection caches are excluded. The generated expressions consume the
// pass's explicit triangle-local material footprints. cachedVisibility selects
// the separate module that reads prepared multisample shadow receivers; the
// ordinary grouped module has no dependency on those optional descriptors.
// The result is owned SPIR-V and does not retain source views.
std::vector<uint32_t> compileRasterLitResolveProgram(
    std::string_view dispatchSource,
    std::span<const std::string_view> featureDefines = {}, bool multisample = false,
    bool cachedVisibility = false);
// The same records and expressions in the ordinary forward Lit pass, needed
// for blended surfaces and devices without visibility-buffer support.
std::vector<uint32_t> compileRasterLitForwardProgram(
    std::string_view dispatchSource,
    std::span<const std::string_view> featureDefines = {});
// Surface identity/coverage uses the same per-instance material records as
// Lit resolve, so alpha-tested material programs reject pixels before an ID
// is written. Blended surfaces are handled by forward Lit shading instead.
struct CompiledRasterLitCoverage {
  std::vector<uint32_t> directVertex, gpuVertex, fragment,
      selectionFragment;
};
CompiledRasterLitCoverage compileRasterLitCoverageProgram(
    std::string_view dispatchSource);
struct CompiledRasterLitDepth {
  std::vector<uint32_t> vertex, fragment, shadowVertex,
      shadowCaptureVertex, shadowCaptureFragment;
};
CompiledRasterLitDepth compileRasterLitDepthProgram(
    std::string_view dispatchSource, bool includeShadowCapture = false);
std::vector<uint32_t> compileRasterLitForwardVertex();
std::vector<uint32_t> compileRasterLitResolveVertex();
struct CompiledRasterLitPrograms {
  std::vector<uint32_t> forwardVertex,forwardFragment,resolveVertex,resolveFragment;
  std::vector<uint32_t> resolveMsaaFragment,resolveMsaaCachedFragment;
  CompiledRasterLitCoverage coverage;
  CompiledRasterLitDepth depth;
  std::vector<uint32_t> aoVertex, aoFragment;
  MaterialProgramCode view() const {
    MaterialProgramCode result{forwardVertex,forwardFragment,coverage.directVertex,
            coverage.selectionFragment,depth.vertex,depth.fragment,{},
            coverage.directVertex,coverage.fragment,resolveVertex,
            resolveFragment,coverage.gpuVertex,depth.shadowVertex,
            depth.shadowCaptureVertex,depth.shadowCaptureFragment};
    result.standardMeshVertex = true;
    result.surfaceResolveMsaaFragment = resolveMsaaFragment;
    result.surfaceResolveMsaaCachedFragment = resolveMsaaCachedFragment;
    result.aoVertex = aoVertex;
    result.aoFragment = aoFragment;
    return result;
  }
};
// Base Lit profile, including authoring and depth coverage. Multisample resolve
// is compiled only when requested. The caller owns source and modules
// independently; this function has no SDK or GPU work.
CompiledRasterLitPrograms compileRasterLitSimplePrograms(
    std::string_view dispatchSource, bool shadows = false, bool multisample = false,
    bool includeAo = false);
} // namespace ovr::detail
