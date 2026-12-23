// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "geometry/regional_scene.h"
#include "frame_recording.h"
#include "environment_capture_bounds.h"
#include "camera_occlusion_policy.h"
#include "renderer_state.h"
#include <bit>
#include <fstream>
#include <ovr/detail/factor_precision_samples.h>
#include <ovr/detail/surface_identity_layout.h>

namespace ovr {

Frame VulkanBackend::submit(const FrameRequest &input) {
  if (impl->photometry && !input.depthOnly && impl->coverageRequested)
    throw std::invalid_argument("Photometric lights are not supported with aggregate coverage");
  auto request = input;
  request.resetHistory |= request.resetScene;
  if (request.resetScene)
    for (auto& [identity, view] : impl->savedViews) view->motion.clear();
  request.viewProjection = detail::reverseCameraDepth(input.viewProjection);
  detail::validateFilterableAreaShadowEvaluation(request.filterableAreaShadows);
  detail::validateGiVisibilityReuse(request.giVisibilityReuse);
  if (request.dmaBufCapture && (!request.gpuCapture || !impl->dmaBufMemory))
    throw std::invalid_argument(
        "DMA-BUF capture requires supported Vulkan GPU capture");
  if (request.resetHistory && impl->diffuseVisibility)
    impl->diffuseVisibility->invalidate();
  detail::WallProfile wall("vulkan-submit", impl->serial + 1);
  // Nested preparation phases preserve the outer submission timing contract.
  std::unique_ptr<detail::WallProfile> preparation;
  if (wall.enabled())
    preparation = std::make_unique<detail::WallProfile>("vulkan-prepare",
                                                        impl->serial + 1);
  auto markPreparation = [&](const char *phase) {
    if (preparation)
      preparation->mark(phase);
  };
  if (impl->diffuseIrradianceOptions &&
      request.indirectUpdateBudget > impl->diffuseIrradianceOptions->axis *
                                         impl->diffuseIrradianceOptions->axis *
                                         impl->diffuseIrradianceOptions->axis)
    throw std::invalid_argument(
        "Diffuse update budget exceeds the configured probe capacity");
  if (request.environmentVisibility.enabled &&
      detail::environmentVisibilityEnabled(request.effects))
    for (unsigned c = 0; c < 3; ++c)
      if (!std::isfinite(request.environmentVisibility.minimum[c]) ||
          !std::isfinite(request.environmentVisibility.maximum[c]) ||
          !(request.environmentVisibility.maximum[c] >
            request.environmentVisibility.minimum[c]))
        throw std::invalid_argument("Invalid environment visibility bounds");
  const bool depthOnly = request.depthOnly;
  if (depthOnly && (request.colorReadback || request.gpuCapture))
    throw std::invalid_argument("Depth-only frames cannot capture color");
  const auto &matrix = request.viewProjection;
  const bool capture = request.colorReadback,
             captureDepth = request.depthReadback,
             captureGpu = request.gpuCapture;
  auto instances = request.instanceView();
  auto draws = request.draws;
  const bool lit = detail::lit(request.effects);
  const bool renderShadows =
      request.effects.shading == ShadingMode::Lit && request.effects.shadows;
  auto &p = *impl;
  p.publishTransparentPreviewWarmup(false);
  p.publishTransparentWarmup(false);
  p.publishSurfaceWarmup(false);
  const auto snapshot = p.materialSnapshot;
  auto &scenePipelines = p.materialPipelines(
      snapshot, !depthOnly && request.effects.shading != ShadingMode::Lit);
  const auto materials = snapshot && !snapshot->common ? snapshot : nullptr;
  const bool commonMaterials = snapshot && snapshot->common;
  const bool prepareDiffuse = p.diffuseIrradiance && !depthOnly &&
                              request.effects.shading == ShadingMode::Lit &&
                              request.effects.globalIllumination &&
                              p.indexCount;
  bool provisionalDiffuse = false;
  if (prepareDiffuse) {
    // Start both independent jobs even if the first is not ready. Workers own
    // only pipeline handles; publication and scene interpretation stay here.
    const bool fieldReady = p.diffuseIrradiance->prepareMaterials(
        commonMaterials, request.allowProvisionalPipeline);
    const bool visibilityReady =
        !p.diffuseVisibility ||
        p.diffuseVisibility->prepareMaterials(
            commonMaterials, request.allowProvisionalPipeline);
    provisionalDiffuse = !fieldReady || !visibilityReady;
  }
  // Never sample an unprepared field or evaluate the wrong material family.
  // Use existing GI-off shading and explicitly report provisional completion.
  if (provisionalDiffuse)
    request.effects.globalIllumination = false;
  const auto lighting =
      detail::applyRenderEffects(request.lighting, request.effects);
  const bool rasterLit = materials && materials->programs->rasterLit;
  const bool deferredDiffuse =
      materials && !rasterLit && p.preferDeferredDiffuse() &&
      p.samples == VK_SAMPLE_COUNT_1_BIT &&
      (request.effects.shading == ShadingMode::Diffuse ||
       request.effects.shading == ShadingMode::FlatDiffuse) &&
      std::all_of(materials->programs->classes.begin(),
                  materials->programs->classes.end(),
                  [](const MaterialClass &program) {
                    return !program.diffusePrepareFragment.empty();
                  });
  const bool rasterSurface =
      rasterLit &&
      !(p.samples == VK_SAMPLE_COUNT_4_BIT
            ? materials->programs->classes[0].surfaceResolveMsaaFragment
            : materials->programs->classes[0].surfaceResolveFragment).empty();
  if (rasterLit && p.surfaceResolveRequested && p.samples == VK_SAMPLE_COUNT_4_BIT &&
      !rasterSurface && std::getenv("OVR_SURFACE_RESOLVE"))
    throw std::invalid_argument("Explicit 4x surface resolve requires an MSAA material program");
  if (commonMaterials && p.rayScene && !p.rayScene->giTraversal())
    throw std::runtime_error(
        "Common materials require portable source visibility");
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  if (request.motionReadback && (!p.surfaceMotion || depthOnly))
    throw std::invalid_argument(
        "Motion readback requires a color frame and OVR_SURFACE_MOTION=1");
  detail::validateEnvironmentLighting(lighting, p.textureCount);
  if (lighting.environmentControl[3] != 0 &&
      lighting.environmentDiffuseControl[0] >= 0)
    for (unsigned i = 0; i < 2; ++i) {
      const auto &size =
          p.textureDimensions[size_t(lighting.environmentDiffuseControl[i])];
      detail::validateIrradianceTexture(size[0], size[1]);
    }
  const Instance identity;
  if (instances.empty())
    instances = InstanceView(std::span(&identity, 1));
  const size_t resolvedWorldsBefore = instances.transformSource()
      ? instances.transformSource()->resolvedWorlds() : 0;
  if (materials && (depthOnly || (request.motionReadback && !rasterSurface) ||
                    (request.effects.shading == ShadingMode::Lit) != rasterLit))
    throw std::runtime_error(
        "Material program does not support this frame shading or output mode");
  if (rasterLit &&
      (p.hdrSceneColor || p.diffuseIrradiance || p.screenReflections ||
       p.adaptiveShading || p.directLighting || p.surfaceMaterialPrepared ||
       (detail::environmentVisibilityEnabled(request.effects) &&
        request.environmentVisibility.enabled &&
        lighting.environmentControl[3] > 0)))
    throw std::runtime_error("Combined raster Lit program requires its "
                             "visibility, HDR or prepared-material variant");
  if (rasterLit && renderShadows) {
    const auto &program = materials->programs->classes[0];
    if (!program.shadow || !program.reverseShadow ||
        (p.shadowWork && !program.shadowWork))
      throw std::runtime_error(
          "Combined raster Lit shadow capture programs are not prepared");
  }
  if (snapshot && p.indexCount && snapshot->classes.size() != instances.size())
    throw std::invalid_argument(
        "Material mapping differs from frame instance array");
  if (instances.size() > UINT32_MAX)
    throw std::invalid_argument("Too many instances");
  if (p.surfaceResolveRequested && instances.size() > OVR_SURFACE_MAX_INSTANCE_COUNT)
    throw std::invalid_argument("Surface identity instance index exceeds its 31-bit range");
  const bool wireframeActive =
      p.validateWireframe(request.wireframe, instances.size(), depthOnly);
  const bool meshEdgesActive =
      p.validateMeshEdges(request.meshEdges, instances.size(), depthOnly);
  const bool debugLinesActive =
      p.validateDebugLines(request.debugLines, depthOnly);
  const bool outlinesActive =
      p.validateOutlines(request.selection, instances.size(), depthOnly) &&
      (capture || captureGpu);
  if (p.surfaceMotion && !depthOnly && !request.instanceKeys.empty() &&
      request.instanceKeys.size() != instances.size())
    throw std::invalid_argument("Motion identity count must match instances");
  Draw defaultDraw{0, p.indexCount, 0, uint32_t(instances.size())};
  if (draws.empty() && p.indexCount)
    draws = std::span(&defaultDraw, 1);
  // An unchanged draws identity was already validated against the same
  // geometry and instance counts.
  const bool drawsValidated = request.drawsIdentity &&
      request.drawsIdentity == p.validatedDraws.identity &&
      p.validatedDraws.indexCount == p.indexCount &&
      p.validatedDraws.instances == instances.size() &&
      p.validatedDraws.count == draws.size();
  if (!drawsValidated) {
    p.validatedDraws = {};
    for (auto draw : draws) {
      if (draw.firstIndex > p.indexCount ||
          draw.indexCount > p.indexCount - draw.firstIndex ||
          draw.indexCount % 3 || draw.firstInstance > instances.size() ||
          draw.instanceCount > instances.size() - draw.firstInstance)
        throw std::invalid_argument(
            "Draw range exceeds uploaded geometry or supplied instances");
    }
    p.validatedDraws = {request.drawsIdentity, p.indexCount, instances.size(), draws.size()};
  }
  const bool instanceOpacity = p.instanceValidation.prepare(
      instances, p.textureCount, snapshot, [&](uint32_t index) {
        return instanceNeedsOpacity(instances.material(index), snapshot, index);
      });
  auto needsOpacity = [&](uint32_t index) {
    return p.instanceValidation.needsOpacity(index);
  };
  const bool hasOpacity = bool(materials) || request.prepareOpacityPipelines ||
                          instanceOpacity;
  const bool areaLights = !depthOnly && lit && p.lights.rectangles > 0;
  const bool shadowLights =
      !depthOnly && renderShadows &&
      std::any_of(p.lights.records.begin(), p.lights.records.end(),
                  [](const auto &l) { return l.axisU[3] < 0; });
  markPreparation("validate");
  const bool gpuCamera = p.cameraWork && !depthOnly;
  const bool environmentVisibility =
      !depthOnly && detail::environmentVisibilityEnabled(request.effects) &&
      request.environmentVisibility.enabled &&
      lighting.environmentControl[3] > 0 &&
      (!p.diffuseIrradiance || request.effects.reflections);
  // Keep capture fitting independent of full versus selective scheduling.
  // Both paths must sample the same retained volume; otherwise changing the
  // update strategy also changes probe placement and visibility estimates.
  const bool softwareDepthEligible =
      environmentVisibility && p.softwareDepthCaptureRequested &&
      p.softwareScene && !materials && !p.rayScene &&
      (!hasOpacity || p.softwareDepthCaptureForced);
  const bool orderEnvironment =
      environmentVisibility && p.environmentFrontToBack;
  // Keep instanced batches intact for GPU visibility. Per-instance depth
  // sorting fragments render-state runs and multiplies padded camera work.
  // Source order replaces global depth order; exact depth-tie winners may change.
  const bool orderOpaque =
      !gpuCamera && ((shadowLights && areaLights) || orderEnvironment);
  const Frustum cameraFrustum(matrix), shadowFrustum(lighting.shadowMatrix);
  detail::DrawPlanState::Inputs planInputs{
      depthOnly,
      gpuCamera,
      p.cullCollapsed,
      hasOpacity,
      !depthOnly && lighting.shadowParams[2] > .5f,
      orderOpaque,
      cameraFrustum.finite && shadowFrustum.finite,
      input.viewProjection,
      lighting.shadowMatrix};
  const RetainedRecords<uint8_t>* transformClasses = nullptr;
  bool factorFrameEligible = false;
  // Lit material evaluation uses the same camera world buffer as diffuse.
  // Captures, scene-probe GI and optional direct-light ray queries still
  // require CPU scene authority. Unoccluded environment lighting and SSAO
  // consume textures/current camera geometry instead of world-space captures.
  const bool cameraOnlyGeometry = detail::cameraOnlyRenderEffects(request.effects) &&
      !prepareDiffuse &&
      !(request.effects.shading == ShadingMode::Lit && p.directLightRays);
  const bool packedFrameEligible =
      !request.strictTransformPrecision && cameraOnlyGeometry &&
      gpuCamera && p.cameraWork->supportsGpuTransformClasses() &&
      // Ordinary/common forward shaders consume the same GPU instance buffer
      // as visibility-buffer shading, independently of camera sample count.
      (!materials || std::all_of(materials->programs->classes.begin(),
                                materials->programs->classes.end(),
                                [](const auto& program) { return program.standardMeshVertex; })) &&
      !planInputs.keyShadow && !planInputs.orderOpaque && !renderShadows &&
      !environmentVisibility && !outlinesActive &&
      !wireframeActive && !meshEdgesActive && !p.profileCull &&
      p.packedInstancesEligible(instances);
  planInputs.gpuTransformClassification = packedFrameEligible;
  if (!packedFrameEligible && instances.transformSource() && instances.transformSource()->factors()) {
    // Raw matrix changes remain authoritative for geometry consumers. Draw
    // classification needs only winding/collapse semantics, whose proofs can
    // survive a parent edit without expanding every placement on the CPU.
    detail::TransformClassState::PrecisionPolicy precision;
    if (!p.factorArithmeticChecked) {
      if (detail::InstanceTransforms::supported(p.physical, detail::FactorArithmetic::StrictRte))
        p.factorArithmetic = detail::FactorArithmetic::StrictRte;
      p.factorArithmeticChecked = true;
    }
    precision.arithmetic = p.factorArithmetic;
    // CPU clipping, ordering and captures must use the same matrix as
    // rasterization. Their current consumers require exact CPU worlds. Camera
    // material shading is qualified independently of its diffuse/Lit model;
    // per-instance transparent candidates remain CPU-owned independently.
    factorFrameEligible =
        precision.arithmetic == detail::FactorArithmetic::StrictRte &&
        (instances.transformSource()->factors()->localStorage()!=InstanceFactors::LocalStorage::Poses ||
         std::endian::native==std::endian::little) &&
        cameraOnlyGeometry && gpuCamera &&
        (!materials || std::all_of(materials->programs->classes.begin(),
                                  materials->programs->classes.end(),
                                  [](const auto& program) { return program.standardMeshVertex; })) &&
        !planInputs.keyShadow && !planInputs.orderOpaque && !renderShadows &&
        !environmentVisibility && !outlinesActive &&
        !p.profileCull;
    precision.diagnosticsOnly = !factorFrameEligible;
    precision.strictPositionPrecision = request.strictTransformPrecision;
    // Bound additional composition error before the final FP32 matrix
    // quantization, relative to a conservative transformed geometry extent.
    precision.relativePositionError = 1e-5;
    auto precisionDraws = draws;
    if (meshEdgesActive) {
      p.factorPrecisionDraws.assign(draws.begin(), draws.end());
      for (const auto& edge : request.meshEdges.draws)
        if (edge.instanceCount && !edge.topology->records().empty())
          // These are qualification metadata, never submitted index ranges.
          // Missing edge bounds deliberately force affected ranges back to CPU.
          p.factorPrecisionDraws.push_back(
              {0, 1, edge.firstInstance, edge.instanceCount,
               edge.boundsMin, edge.boundsMax});
      precisionDraws = p.factorPrecisionDraws;
    }
    p.transformClassState.prepare(instances, precisionDraws, precision);
    transformClasses = &p.transformClassState.classes();
    if (!p.factorSamplesWritten && !p.factorSamplePath.empty()) {
      const auto current = instances.transformSource()->version();
      auto& initial = p.factorSampleInitialVersion;
      // Startup commonly publishes identity parents. Wait for an actual factor
      // edit within the same binding before taking the single moving sample.
      if (!initial || current.owner != initial->owner ||
          current.mapping != initial->mapping ||
          current.factors.owner != initial->factors.owner)
        initial = current;
      else if (current.factors != initial->factors) {
        std::ofstream output(p.factorSamplePath);
        output.exceptions(std::ios::badbit | std::ios::failbit);
        const auto count = detail::writeFactorPrecisionSamples(
            output, *instances.transformSource(), precisionDraws);
        output.close();
        p.factorSamplesWritten = true;
        std::fprintf(stderr, "OVRFACTORSAMPLES records=%zu path=%s\n", count, p.factorSamplePath.c_str());
      }
    }
    if (preparation) {
      const auto stats = p.transformClassState.stats();
      std::fprintf(stderr,
          "OVRTRANSFORMCLASS parents=%zu locals=%zu leaves=%zu classified=%zu "
          "resolved=%zu changed=%zu certified=%zu gpu=%zu storage=%zu error=%.9g strict=%u eligible=%u strict_precision=%u\n",
          stats.parentsAnalyzed, stats.localsAnalyzed, stats.leafRebuilds,
          stats.cpuClassifications, stats.worldsResolved, stats.flagsChanged,
          stats.certifiedInstances, stats.gpuInstances, stats.storageBytes,
          stats.maximumPositionError, unsigned(precision.arithmetic==detail::FactorArithmetic::StrictRte),
          unsigned(factorFrameEligible), unsigned(precision.strictPositionPrecision));
      if (stats.localsAnalyzed)
        for (const auto& certificate : p.transformClassState.certificates())
          std::fprintf(stderr,
              "OVRFACTORPRECISION first=%u count=%u parent=%u error=%.9g allowed=%.9g "
              "extent=%.9g coordinates=%.9g orientation=%u budget_checked=%u\n",
              certificate.first, certificate.count, certificate.parent,
              certificate.positionError, certificate.allowedError,
              certificate.localExtent, certificate.localCoordinateSum,
              unsigned(certificate.arithmetic.orientationSafe),
              unsigned(certificate.positionPrecisionChecked));
    }
  }
  auto classifyInstance = [&](size_t i) {
    // Empty geometry may carry a material snapshot without mappings for the
    // unused instance records. Coverage validation follows the same boundary.
    const bool blending = snapshot && i < snapshot->blending.size() && snapshot->blending[i];
    if (packedFrameEligible)
      return detail::drawInstanceClass(instances.material(i), uint8_t(0),
                                       blending, needsOpacity(uint32_t(i)));
    if (transformClasses)
      return detail::drawInstanceClass(instances.material(i), (*transformClasses)[i],
                                       blending, needsOpacity(uint32_t(i)));
    return detail::drawInstanceClass(instances, i, blending, needsOpacity(uint32_t(i)));
  };
  const bool drawPlanReused =
      p.drawPlanState.reuse(draws, instances, snapshot, planInputs,
                            classifyInstance, transformClasses, request.drawsIdentity);
  uint64_t collapsedCount = p.plannedCollapsedCount,
           collapsedIndices = p.plannedCollapsedIndices;
  std::span<const Draw> opaqueDraws, shadowDraws;
  if (!drawPlanReused) {
    collapsedCount = collapsedIndices = 0;
    p.transparentCandidates.clear();
    const bool hasBounds = std::any_of(draws.begin(), draws.end(), bounded);
    const bool hasCulling =
        std::any_of(draws.begin(), draws.end(),
                    [](const Draw &draw) { return draw.cullBackFaces; });
    if (hasOpacity || hasBounds || hasCulling) {
      p.opaqueDraws.clear();
      p.shadowDraws.clear();
      auto append = [&](std::vector<Draw> &out, Draw draw, uint32_t instance) {
        if (!draw.indexCount)
          return;
        if (!out.empty() && out.back().firstIndex == draw.firstIndex &&
            out.back().indexCount == draw.indexCount &&
            out.back().boundsMin == draw.boundsMin &&
            out.back().boundsMax == draw.boundsMax &&
            out.back().cullBackFaces == draw.cullBackFaces &&
            out.back().frontFaceClockwise == draw.frontFaceClockwise &&
            (!materials || rasterLit ||
             materials->classes[out.back().firstInstance] ==
                 materials->classes[instance]) &&
            needsOpacity(out.back().firstInstance) == needsOpacity(instance) &&
            uint64_t(out.back().firstInstance) + out.back().instanceCount ==
                instance)
          ++out.back().instanceCount;
        else {
          draw.firstInstance = instance;
          draw.instanceCount = 1;
          out.push_back(draw);
        }
      };
      for (auto draw : draws) {
        const bool discardPoints = p.cullCollapsed && bounded(draw) &&
                                   cameraFrustum.finite && shadowFrustum.finite;
        for (uint32_t j = 0; j < draw.instanceCount; ++j) {
          const uint32_t index = draw.firstInstance + j;
          const auto classes = p.drawPlanState.classifications();
          const auto classification = classes.empty() ? classifyInstance(index) : classes[index];
          if (classification & detail::DrawInstanceHidden)
            continue;
          if (discardPoints && (classification & detail::DrawInstanceCollapsed)) {
            ++collapsedCount;
            collapsedIndices += draw.indexCount;
            continue;
          }
          Draw oriented = draw;
          if (draw.cullBackFaces)
            oriented.frontFaceClockwise ^=
                bool(classification & detail::DrawInstanceReversed);
          if (classification & detail::DrawInstanceBlended) {
            if (!depthOnly) {
              Draw single = oriented;
              single.firstInstance = index;
              single.instanceCount = 1;
              p.transparentCandidates.push_back(single);
            }
            continue; // Blended surfaces never write camera or shadow depth.
          }
          const bool keyCaster = !depthOnly && lighting.shadowParams[2] > .5f;
          if (keyCaster || !gpuCamera) {
            const WorldBounds bounds(draw, instances.transform(index));
            if (keyCaster && !shadowFrustum.outside(bounds))
              append(p.shadowDraws, oriented, index);
            if (!gpuCamera && cameraFrustum.outside(bounds))
              continue;
          }
          append(p.opaqueDraws, oriented, index);
        }
      }
    } else {
      p.opaqueDraws.assign(draws.begin(), draws.end());
      p.shadowDraws.assign(draws.begin(), draws.end());
    }
    opaqueDraws = p.opaqueDraws;
    shadowDraws = p.shadowDraws;
    // The CPU visibility path retains front-to-back ordering. GPU visibility
    // consumes the original instance batches without this expansion and sort.
    if (orderOpaque && opaqueDraws.size() > 1) {
      auto &ordered = p.orderedOpaqueDraws;
      ordered.clear();
      // Sort instances independently of the batches produced by culling. Using
      // a batch's nearest center makes an offscreen member change the ordering
      // of its visible peers, including the winner of equal-depth surfaces.
      for (const auto &draw : opaqueDraws)
        for (uint32_t j = 0; j < draw.instanceCount; ++j) {
          Draw single = draw;
          single.firstInstance += j;
          single.instanceCount = 1;
          ordered.emplace_back(detail::opaqueInstanceDepth(
                                   single, instances, single.firstInstance,
                                   input.viewProjection),
                               single);
        }
      std::stable_sort(
          ordered.begin(), ordered.end(),
          [](const auto &a, const auto &b) { return a.first < b.first; });
      p.opaqueDraws.clear();
      for (const auto &item : ordered) {
        const auto &draw = item.second;
        if (!p.opaqueDraws.empty()) {
          auto &last = p.opaqueDraws.back();
          if (last.firstIndex == draw.firstIndex &&
              last.indexCount == draw.indexCount &&
              last.boundsMin == draw.boundsMin &&
              last.boundsMax == draw.boundsMax &&
              last.cullBackFaces == draw.cullBackFaces &&
              last.frontFaceClockwise == draw.frontFaceClockwise &&
              uint64_t(last.firstInstance) + last.instanceCount ==
                  draw.firstInstance &&
              (!materials || rasterLit ||
               materials->classes[last.firstInstance] ==
                   materials->classes[draw.firstInstance]) &&
              needsOpacity(last.firstInstance) ==
                  needsOpacity(draw.firstInstance)) {
            ++last.instanceCount;
            continue;
          }
        }
        p.opaqueDraws.push_back(draw);
      }
      opaqueDraws = p.opaqueDraws;
    }
    p.plannedCollapsedCount = collapsedCount;
    p.plannedCollapsedIndices = collapsedIndices;
    p.drawPlanState.commit(draws, instances, snapshot, planInputs, transformClasses,
                           request.drawsIdentity);
  }
  opaqueDraws = p.opaqueDraws;
  shadowDraws = p.shadowDraws;
  // Classification survives camera movement. Reevaluate only transparent
  // candidates, including previously offscreen ones, against the current view.
  p.transparentDraws.clear();
  for (const auto &draw : p.transparentCandidates) {
    const auto &instance = instances.material(draw.firstInstance);
    // CPU-owned transparent holes require only this row's exact finite world;
    // raw storage validates it lazily without scanning unrelated source rows.
    const auto &transform = instances.transform(draw.firstInstance);
    if (cameraFrustum.outside(WorldBounds(draw, transform)))
      continue;
    float world[4]{};
    for (int c = 0; c < 4; ++c) {
      world[c] = transform[12 + c];
      for (int k = 0; k < 3; ++k)
        world[c] += transform[4 * k + c] * instance.sortCenter[k];
    }
    float z = 0, w = 0;
    for (int k = 0; k < 4; ++k) {
      z += input.viewProjection[4 * k + 2] * world[k];
      w += input.viewProjection[4 * k + 3] * world[k];
    }
    const float depth = w != 0 ? z / w : 0;
    auto oriented = draw;
    if (packedFrameEligible && oriented.cullBackFaces)
      oriented.frontFaceClockwise ^= bool(detail::drawInstanceClass(
          instance, transform, false, false) & detail::DrawInstanceReversed);
    p.transparentDraws.push_back({oriented, depth, w != 0 && std::isfinite(depth)});
  }
  std::stable_sort(p.transparentDraws.begin(), p.transparentDraws.end(),
                   [](const auto &a, const auto &b) {
                     if (a.finite != b.finite)
                       return a.finite;
                     return a.finite && a.depth > b.depth;
                   });
  if (preparation)
    std::fprintf(stderr,
                 "OVRDRAWPLAN reused=%u opaque=%zu transparent=%zu "
                 "candidates=%zu shadow=%zu dependency_checked=%zu\n",
                 unsigned(drawPlanReused), opaqueDraws.size(),
                 p.transparentDraws.size(), p.transparentCandidates.size(),
                 shadowDraws.size(), p.drawPlanState.checkedInstances());
  markPreparation("draw-planning");
  const uint32_t requestedRectangles = uint32_t(
      std::count_if(p.lights.records.begin(), p.lights.records.end(), [](const auto &light) {
        return light.intensityType[3] > 2.5f && light.axisU[3] < 0;
      }));
  // Bound both the storage-buffer descriptor and shared retained allocation.
  // Budget against requested rectangles so omitted atlas views cannot cause a
  // later light edit to overrun the allocation. The original shader is exact
  // fallback behavior; transparent surfaces always use that shader.
  const uint64_t visibilityPixels =
      uint64_t(p.width) * p.height * uint32_t(p.samples);
  // A specular plane follows each one (OVR_AREA_SHADOW_SPECULAR).
  const auto visibilityStorageFor = [&](uint32_t count) -> uint64_t {
    return uint64_t(p.width) * p.height * count * (p.samples == VK_SAMPLE_COUNT_4_BIT ? 2 : 1) *
               sizeof(float) +
           sizeof(detail::LightingTables) +
           (p.boundedVisibility ? uint64_t(count) * OVR_VISIBILITY_WORK_WORDS * sizeof(uint32_t)
                                : 0);
  };
  const auto planesFit = [&](uint32_t planes) {
    const uint64_t storage = visibilityStorageFor((p.specularAreaShadows() ? 2 * planes : planes) +
                                                  (p.environmentRayPlane() ? 1 : 0));
    return storage <= p.visibilityBufferBudget &&
           storage + visibilityPixels * p.visibilityReceiverBytes <= p.visibilityResourceBudget;
  };
  // Combined area shadows keep plane 1 for the broad traced rectangles (reserved even when there
  // are none) and one plane each for the small ones (sharesCombinedPlane), slots 2 and up, as many
  // as the visibility budgets hold (dedicatedRectangles): further small rectangles share plane 1
  // too, so many small lights cost sharpness, never the whole pass. Traced sphere, spot and distant
  // lights (OVR_AREA_SHADOW_SPHERES / _SUN) take planes after them while those fit, at most
  // areaShadowPointPlanes (pointSelection); the others, and all past the budgets, keep their shadow
  // maps. A ray per pixel each, their cost no longer grows with the light count.
  uint32_t dedicatedRectangles = 0, pointLights = 0;
  std::vector<uint8_t> pointSelection(p.lights.records.size(), 0);
  if (p.combinedAreaShadows()) {
    std::vector<std::pair<float, uint32_t>> ranked;
    for (uint32_t i = 0; i < p.lights.records.size(); ++i) {
      const auto &light = p.lights.records[i];
      if (light.axisU[3] >= 0) continue;
      dedicatedRectangles += light.intensityType[3] > 2.5f && !p.sharesCombinedPlane(light);
      if (!p.pointTraced(light)) continue;
      // Distant lights first; then luminous intensity over the squared eye distance (at least the
      // radius), so the lights that dominate what the camera sees trace. Last frame's keep theirs
      // unless outranked by half.
      const float luminance = .2126f * light.intensityType[0] + .7152f * light.intensityType[1] +
                              .0722f * light.intensityType[2];
      if (!(luminance > 0)) continue;
      float importance = std::numeric_limits<float>::max();
      if (light.intensityType[3] >= .5f) {
        float d2 = 0;
        for (unsigned c = 0; c < 3; ++c)
          d2 += (light.positionRange[c] - lighting.eye[c]) *
                (light.positionRange[c] - lighting.eye[c]);
        importance = luminance / std::max({d2, light.params[1] * light.params[1], 1e-12f});
        if (i < p.pointSelection.size() && p.pointSelection[i]) importance *= 1.5f;
      }
      ranked.push_back({importance, i});
    }
    const size_t kept = std::min<size_t>(ranked.size(), p.areaShadowPointPlanes);
    std::partial_sort(ranked.begin(), ranked.begin() + kept, ranked.end(),
                      [](const auto &a, const auto &b) {
                        return a.first > b.first || (a.first == b.first && a.second < b.second);
                      });
    for (size_t k = 0; k < kept; ++k) pointSelection[ranked[k].second] = 1;
    pointLights = uint32_t(kept);
  }
  p.pointSelection = pointSelection;
  while (dedicatedRectangles > 0 && !planesFit(1 + dedicatedRectangles)) --dedicatedRectangles;
  const bool traceSpheres =
      p.tracePointLights() && pointLights > 0 && planesFit(1 + dedicatedRectangles + pointLights);
  const uint32_t dedicatedPlanes = dedicatedRectangles + (traceSpheres ? pointLights : 0);
  const uint32_t tracedPlanes = !p.combinedAreaShadows()                 ? requestedRectangles
                                : requestedRectangles || dedicatedPlanes ? 1u + dedicatedPlanes
                                                                         : 0u;
  // The environment plane (environmentRayPlane) follows the lights' planes, as the last one.
  const bool environmentPlane = p.environmentRayPlane() && tracedPlanes > 0;
  const uint32_t visibilityCount =
      (p.specularAreaShadows() ? 2 * tracedPlanes : tracedPlanes) + (environmentPlane ? 1u : 0u);
  const uint64_t visibilityStorage = visibilityStorageFor(visibilityCount);
  if (p.profileCull) {
    uint64_t input = 0, cameraCount = 0, shadowCount = 0, cameraIndices = 0,
             shadowIndices = 0;
    for (const auto &draw : draws)
      input += draw.instanceCount;
    for (const auto &draw : opaqueDraws) {
      cameraCount += draw.instanceCount;
      cameraIndices += uint64_t(draw.indexCount) * draw.instanceCount;
    }
    for (const auto &item : p.transparentDraws) {
      cameraCount += item.draw.instanceCount;
      cameraIndices += uint64_t(item.draw.indexCount) * item.draw.instanceCount;
    }
    if (lighting.shadowParams[2] > .5f)
      for (const auto &draw : shadowDraws) {
        shadowCount += draw.instanceCount;
        shadowIndices += uint64_t(draw.indexCount) * draw.instanceCount;
      }
    uint64_t cameraSequence = 14695981039346656037ull;
    const Frustum profileFrustum(matrix);
    for (const auto &draw : opaqueDraws)
      for (uint32_t j = 0; j < draw.instanceCount; ++j) {
        const uint32_t instance = draw.firstInstance + j;
        if (profileFrustum.outside(WorldBounds(draw, instances.transform(instance))))
          continue;
        for (uint32_t value : {draw.firstIndex, draw.indexCount, instance})
          cameraSequence = (cameraSequence ^ value) * 1099511628211ull;
      }
    std::fprintf(stderr, "OVRCAMERAORDER sequence=%llu\n",
                 (unsigned long long)cameraSequence);
    std::fprintf(
        stderr,
        "OVRCULL input=%llu camera=%llu shadow=%llu camera-indices=%llu "
        "shadow-indices=%llu collapsed=%llu collapsed-indices=%llu\n",
        (unsigned long long)input, (unsigned long long)cameraCount,
        (unsigned long long)shadowCount, (unsigned long long)cameraIndices,
        (unsigned long long)shadowIndices, (unsigned long long)collapsedCount,
        (unsigned long long)collapsedIndices);
  }
  for (float value : lighting.ssao)
    if (!std::isfinite(value))
      throw std::invalid_argument("Non-finite AO parameter");
  if (lighting.ssao[0] < 0 || lighting.ssao[1] < 0 || lighting.ssao[1] > 1 ||
      lighting.ssao[2] < 0 || lighting.ssao[3] < 0 || lighting.ssao[3] > 1)
    throw std::invalid_argument("Invalid AO parameters");
  const bool aoRequested = !depthOnly && lighting.ssao[0] > 0 && lighting.ssao[3] > 0;
  const bool aoSupported = !materials || materials->programs->aoSupported;
  if (aoRequested && !aoSupported && !materials->programs->aoUnsupportedReported) {
    std::fprintf(stderr, "OVR AO disabled: generated material library has no AO coverage companions\n");
    materials->programs->aoUnsupportedReported = true;
  }
  const bool aoEnabled = aoRequested && aoSupported;
  FrameLighting frameLighting{lighting, matrix, {}};
  if (!aoEnabled)
    frameLighting.lighting.ssao[0] = 0;
  detail::ClusterParams clusters{};
  detail::ShadowMatrix forwardCameraInverse{};
  if (!depthOnly && lit && !p.lights.records.empty()) {
    frameLighting.inverseViewProjection = inverse(matrix);
    // Cluster slicing measures increasing linear camera distance. Its matrix
    // remains forward even though camera raster depth is reversed.
    forwardCameraInverse = inverse(input.viewProjection);
    clusters = detail::prepareClusters(input.viewProjection,
                                       forwardCameraInverse, p.width,
                                       p.height, p.lights, p.clusterLightsPerCell);
  }
  // With camera-visible emitters the dome is drawn under the image too
  // (dome_background.frag), not by the Lit resolve (mesh.frag: w == 1 only).
  if (p.lights.cameraEmitters && frameLighting.lighting.environmentDiffuseRadiance[3] > .5f)
    frameLighting.lighting.environmentDiffuseRadiance[3] = 2;
  // The camera-visible dome and emitters reconstruct view rays from this inverse.
  if (!depthOnly && (lighting.environmentDiffuseRadiance[3] > .5f || p.lights.cameraEmitters) &&
      frameLighting.inverseViewProjection == std::array<float, 16>{})
    frameLighting.inverseViewProjection = inverse(matrix);
  detail::ShadowPlan shadows;
  const bool authoredShadows =
      !depthOnly && renderShadows &&
      std::any_of(p.lights.records.begin(), p.lights.records.end(),
                  [](const auto &l) { return l.axisU[3] < 0; });
  const auto priorCasterRevision = p.shadowScene.revision;
  if (authoredShadows || environmentVisibility)
    p.shadowScene.update(instances, draws,
                         snapshot ? std::span<const uint8_t>(snapshot->blending)
                                  : std::span<const uint8_t>{});
  // Use automatic GPU work for incremental caster edits, and for every caster change of a large
  // scene, whose CPU path draws each caster into each capture view (Moore Lane's first environment
  // field: 64 s against 1.2 s). A small scene's initial upload and topology replacement keep the
  // CPU path; camera-only updates do not create capture pipelines or incur their dispatch overhead.
  const bool gpuEnvironmentCapture =
      p.gpuCaptureExplicit || (p.shadowScene.revision != priorCasterRevision &&
                               (!p.shadowScene.allChanged ||
                                p.shadowScene.casters.size() >= detail::shadowSmallCasterScene));
  if (authoredShadows) {
    // Cascade fitting unprojects near=0 and far=1 using the forward cluster
    // distances. The internal reversed-depth inverse swaps those endpoints.
    // Views alternating frame by frame share one sun fit (shadow_atlas.h).
    const bool sharedSunFit = p.sharedSunFitEnabled() && p.savedViews.size() > 2 &&
                              p.serial - p.viewSwitchSerial <= 2;
    shadows = detail::prepareShadows(
        p.lights, p.shadowScene, clusters, forwardCameraInverse, p.areaMultiview,
        p.shadowSubpixelGuard, &p.shadowCascades,
        p.visibleDepthEnabled() && !sharedSunFit ? p.visibleFarDepth : -1.0, sharedSunFit,
        p.areaRaysTraced, p.areaRaysTraced && traceSpheres && p.areaShadowSpheres,
        p.areaRaysTraced && traceSpheres && p.areaShadowSun, &pointSelection);
  }
  if (!depthOnly)
    p.shadowViews.update(p.shadowScene, shadows);
  Impl::FieldParameters fieldParameters;
  bool refreshEnvironment = false;
  if (environmentVisibility) {
    auto &parameters = fieldParameters;
    const auto &bounds = request.environmentVisibility;
    detail::ShadowBounds currentBounds = p.shadowScene.bounds;
    if (!currentBounds.valid())
      for (unsigned c = 0; c < 3; ++c) {
        currentBounds.lo[c] = bounds.minimum[c];
        currentBounds.hi[c] = bounds.maximum[c];
      }
    const auto captureBounds =
        softwareDepthEligible ? detail::environmentCaptureBounds(currentBounds)
                              : currentBounds;
    detail::ShadowBounds visibilityBounds;
    for (unsigned c = 0; c < 3; ++c) {
      visibilityBounds.lo[c] = bounds.minimum[c];
      visibilityBounds.hi[c] = bounds.maximum[c];
    }
    if (softwareDepthEligible)
      visibilityBounds = detail::environmentCaptureBounds(visibilityBounds);
    for (unsigned c = 0; c < 3; ++c) {
      parameters.origin[c] =
          float((visibilityBounds.lo[c] + visibilityBounds.hi[c]) * .5);
      parameters.spacing[c] =
          float((visibilityBounds.hi[c] - visibilityBounds.lo[c]) * .5);
    }
    if (p.environmentProbes)
      parameters.probeCounts =
          p.environmentProbes->countsFor(parameters.spacing);
    for (unsigned c = 0; c < 3; ++c) {
      parameters.captureMinimum[c] =
          float(captureBounds.lo[c] - parameters.origin[c]);
      parameters.captureMaximum[c] =
          float(captureBounds.hi[c] - parameters.origin[c]);
    }
    constexpr unsigned angular = 4, resolution = 256;
    parameters.clips = {
        float(angular), float(6 * angular * angular), float(resolution),
        p.rayVisibilityRequested ? float(p.rayDiffuseSamples) : 0};
    using V = detail::ShadowVector;
    const auto dot = detail::shadowDot;
    const auto cross = detail::shadowCross;
    const auto unit = detail::shadowUnit;
    const auto area = [](double x, double y) {
      return std::atan2(x * y, std::sqrt(1 + x * x + y * y));
    };
    for (unsigned face = 0; face < 6; ++face)
      for (unsigned y = 0; y < angular; ++y)
        for (unsigned x = 0; x < angular; ++x) {
          V forward{};
          forward[face / 2] = face % 2 ? -1 : 1;
          const V right = unit(
                      cross(std::abs(forward[1]) < .9 ? V{0, 1, 0} : V{0, 0, 1},
                            forward)),
                  up = cross(forward, right);
          V direction{};
          for (unsigned c = 0; c < 3; ++c)
            direction[c] = forward[c] +
                           (2 * (x + .5) / angular - 1) * right[c] +
                           (1 - 2 * (y + .5) / angular) * up[c];
          direction = unit(direction);
          V z{-direction[0], -direction[1], -direction[2]};
          const V vx = unit(
                      cross(std::abs(z[1]) < .9 ? V{0, 1, 0} : V{0, 0, 1}, z)),
                  vy = cross(z, vx);
          V lo{INFINITY, INFINITY, INFINITY},
              hi{-INFINITY, -INFINITY, -INFINITY};
          for (unsigned corner = 0; corner < 8; ++corner) {
            V point = captureBounds.corner(corner);
            for (unsigned c = 0; c < 3; ++c)
              point[c] -= parameters.origin[c];
            V q{dot(vx, point), dot(vy, point), dot(z, point)};
            for (unsigned c = 0; c < 3; ++c) {
              lo[c] = std::min(lo[c], q[c]);
              hi[c] = std::max(hi[c], q[c]);
            }
          }
          for (unsigned c = 0; c < 3; ++c) {
            const double pad = std::max(hi[c] - lo[c], .001) * .02;
            lo[c] -= pad;
            hi[c] += pad;
          }
          const unsigned index = face * angular * angular + y * angular + x;
          auto &m = parameters.matrices[index];
          m[15] = 1;
          for (unsigned c = 0; c < 3; ++c) {
            m[4 * c] = float(2 * vx[c] / (hi[0] - lo[0]));
            m[4 * c + 1] = float(2 * vy[c] / (hi[1] - lo[1]));
            m[4 * c + 2] = float(z[c] / (hi[2] - lo[2]));
          }
          m[12] = float(-(hi[0] + lo[0]) / (hi[0] - lo[0]));
          m[13] = float(-(hi[1] + lo[1]) / (hi[1] - lo[1]));
          m[14] = float(-lo[2] / (hi[2] - lo[2]));
          const double ax = 2. * x / angular - 1, ay = 2. * y / angular - 1,
                       bx = 2. * (x + 1) / angular - 1,
                       by = 2. * (y + 1) / angular - 1;
          parameters.directions[index] = {
              float(direction[0]), float(direction[1]), float(direction[2]),
              float(area(bx, by) - area(ax, by) - area(bx, ay) + area(ax, ay))};
        }
    refreshEnvironment =
        !p.environmentField.initialized ||
        p.environmentField.revision != p.shadowScene.revision ||
        std::memcmp(&parameters, &p.environmentField.prepared,
                    sizeof(parameters));
    if (refreshEnvironment && !p.rayVisibilityRequested)
      p.prepareEnvironmentField(resolution,
                                uint32_t(parameters.matrices.size()));
    p.prepareEnvironmentSampling(lighting, parameters, refreshEnvironment,
                                 instances, draws);
  }
  const bool refreshEnvironmentProbes =
      environmentVisibility && p.environmentProbes &&
      (refreshEnvironment || p.environmentField.sourceRebuild ||
       !p.environmentProbes->compatible(lighting) || request.resetHistory);
  const bool fullEnvironmentProbes =
      refreshEnvironmentProbes &&
      (!p.environmentProbes->compatible(lighting) || request.resetHistory ||
       fieldParameters.origin != p.environmentField.prepared.origin ||
       fieldParameters.spacing != p.environmentField.prepared.spacing ||
       fieldParameters.probeCounts != p.environmentField.prepared.probeCounts);
  std::array<VkRect2D, 96> environmentRegions{};
  uint64_t environmentDirtyPixels = 0;
  const bool environmentAffine =
      environmentVisibility && refreshEnvironment &&
      p.environmentField.selective &&
      [&] {
        for (size_t i = 0; i < instances.size(); ++i) {
          const auto &m = instances.transform(i);
          if (m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1)
            return false;
        }
        return true;
      }();
  bool selectiveEnvironment =
      environmentVisibility && refreshEnvironment &&
      p.environmentField.selective && p.environmentField.initialized &&
      p.environmentField.captureAffine && environmentAffine &&
      p.environmentField.depth.ready && !p.rayVisibilityRequested &&
      !p.shadowScene.allChanged &&
      p.shadowScene.changesFromRevision == p.environmentField.revision &&
      std::memcmp(&fieldParameters, &p.environmentField.prepared,
                  sizeof(fieldParameters)) == 0;
  if (selectiveEnvironment) {
    // The union is conservative for every old/new caster footprint. Project
    // it once per view instead of projecting hundreds of changed bounds on
    // the CPU. A widely scattered edit can cover most views; that is cheaper
    // as an ordinary full capture than as many seeded partial render scopes.
    detail::ShadowBounds changedUnion;
    for (const auto &box : p.shadowScene.changedBounds) {
      if (!box.valid()) {
        changedUnion = {};
        break;
      }
      changedUnion.add(box.lo);
      changedUnion.add(box.hi);
    }
    const auto changed =
        p.shadowScene.changedBounds.empty()
            ? std::span<const detail::ShadowBounds>{}
            : std::span<const detail::ShadowBounds>(&changedUnion, 1);
    for (unsigned view = 0; view < environmentRegions.size(); ++view)
      environmentRegions[view] = detail::environmentCaptureRegion(
          fieldParameters.matrices[view], changed, fieldParameters.origin,
          p.environmentField.depth.width, p.shadowSubpixelGuard);
    for (const auto &region : environmentRegions)
      environmentDirtyPixels +=
          uint64_t(region.extent.width) * region.extent.height;
    const uint64_t fullPixels = uint64_t(environmentRegions.size()) *
                                p.environmentField.depth.width *
                                p.environmentField.depth.height;
    if (environmentDirtyPixels * 2 >= fullPixels)
      selectiveEnvironment = false;
  }
  const bool softwareDepthActive =
      selectiveEnvironment && softwareDepthEligible && p.indexCount &&
      environmentDirtyPixels > 0 &&
      environmentDirtyPixels <= p.softwareDepthPixelLimit;
  if (softwareDepthActive && !p.softwareDepthCapture) {
    p.softwareDepthCapture = std::make_unique<detail::SoftwareDepthCapture>(
        p.device, p.softwareScene->layout(), p.textureLayout,
        p.pipelineCache->handle());
    p.pipelineCache->markDirty();
  }
  // The GPU camera matrices are used only by AO. CPU cluster/shadow planning
  // above retains the original world-space inverse.
  if (aoEnabled || deferredDiffuse) {
    frameLighting.viewProjection =
        detail::aoRelativeProjection(matrix, lighting.eye);
    frameLighting.inverseViewProjection = inverse(frameLighting.viewProjection);
  }
  const Frustum visibilityFrustum(matrix);
  const uint32_t activeRectangles = uint32_t(std::count_if(
      shadows.lights.begin(), shadows.lights.end(), [&](const auto &light) {
        return light.intensityType[3] > 2.5f && light.axisU[3] > 0 &&
               (light.params[2] > 0 || light.params[3] > 0) &&
               !visibilityFrustum.outside(WorldBounds(light.positionRange));
      }));
  // Traced sphere, spot and distant lights (OVR_AREA_SHADOW_SPHERES / _SUN) need the visibility
  // pass too: without them a scene lit only by sphere lights or a sun never started it and kept
  // their shadow maps.
  const uint32_t activeTraced =
      activeRectangles +
      (traceSpheres ? uint32_t(std::count_if(
                          shadows.lights.begin(), shadows.lights.end(),
                          [&](const auto &light) {
                            const size_t i = size_t(&light - shadows.lights.data());
                            return i < pointSelection.size() && pointSelection[i] &&
                                   light.axisU[3] > 0 &&
                                   (light.intensityType[0] > 0 || light.intensityType[1] > 0 ||
                                    light.intensityType[2] > 0) &&
                                   (light.intensityType[3] < .5f ||
                                    !visibilityFrustum.outside(WorldBounds(light.positionRange)));
                          }))
                    : 0u);
  bool visibilityPass =
      !depthOnly && renderShadows && !p.directSamples() && p.visibilityRequested &&
      p.width <= p.visibilityMaxExtent.width && p.height <= p.visibilityMaxExtent.height &&
      p.preferVisibility(p.visibilityMode == Impl::VisibilityMode::Forced ? visibilityCount
                                                                          : activeTraced) &&
      p.indexCount && !opaqueDraws.empty() && visibilityStorage <= p.visibilityBufferBudget &&
      visibilityStorage + visibilityPixels * p.visibilityReceiverBytes <=
          p.visibilityResourceBudget;
  // Once the ray visibility pass runs, later frames plan no shadow views for rectangles
  // (prepareShadows).
  p.areaRaysTraced = p.areaShadowRaySamples && !p.areaShadowSoftware && visibilityPass;
  // Area-shadow rays trace only in the visibility pass. When its extent or
  // memory budget excludes this frame (5 rectangles at 3840x2160 exceed the
  // 128 MB buffer), shading silently used inline PCSS instead: say so once.
  if (p.areaShadowRaySamples && !visibilityPass && !p.areaRayFallbackReported && !depthOnly &&
      renderShadows && activeTraced) {
    p.areaRayFallbackReported = true;
    std::fprintf(
        stderr,
        "OVR warning: OVR_AREA_SHADOW_RAY_SAMPLES traces in the visibility pass, which this %ux%u "
        "frame "
        "with %u shadowed rectangle lights exceeds (%llu of %llu buffer bytes, extent %ux%u); "
        "rectangle shadows use raster PCSS\n",
        p.width, p.height, visibilityCount, (unsigned long long)visibilityStorage,
        (unsigned long long)p.visibilityBufferBudget, p.visibilityMaxExtent.width,
        p.visibilityMaxExtent.height);
  }
  const bool environmentImportance =
      environmentVisibility && p.environmentField.samplingActive;
  // A camera-visible dome is drawn by this resolve, so a scene with no
  // geometry at all (luxtest lights/dome) still shows black: the resolve
  // binds the geometry storage, which an empty scene does not have.
  const bool surfaceResolve = (!materials || rasterSurface) &&
                              p.surfaceResolveRequested && p.surfaceBuffer && !depthOnly && p.indexCount &&
                              !opaqueDraws.empty();
  // Camera-reprojected, caster-aware sky integration is bounded by the
  // receiver's fresh ray budget rather than a scene-size cutoff. Large moving
  // scenes use the same continuous dome model as small scenes.
  const bool skyActive = p.skyVisibility && surfaceResolve && !materials &&
                         environmentVisibility &&
                         request.effects.shading == ShadingMode::Lit &&
                         lighting.environmentLobes[0] > 0 &&
                         lighting.environmentDiffuseRadiance[2] > .5f;
  if (skyActive && !p.softwareScene) {
    p.softwareScene = std::make_unique<detail::SoftwareScene>(
        p.physical, p.device, frameCount, true, false,
        p.pipelineCache->handle());
    p.pipelineCache->markDirty();
  }
  if (outlinesActive && std::getenv("OVR_PROFILE_SELECTION_INPUT"))
    std::fprintf(stderr,
                 "OVRSELECTIONINPUT surface=%u transparent=%zu opaque=%zu "
                 "samples=%u scale=%u\n",
                 unsigned(surfaceResolve), p.transparentDraws.size(),
                 opaqueDraws.size(), unsigned(p.samples), p.scalePercent);
  const bool areaVisibilityActive = p.areaVisibility && surfaceResolve &&
                                    renderShadows && areaLights &&
                                    request.effects.shading == ShadingMode::Lit;
  // Cache hits must bypass evaluation, not merely filter its result afterward.
  // Missing patches use inline raster PCF rather than a full receiver pass.
  if (areaVisibilityActive)
    visibilityPass = false;
  // An explicitly selected connection generator must execute even when the
  // ordinary adaptive preset prefers inline raster shadows.
  if (p.adaptiveShading && p.adaptiveInlineShadows && surfaceResolve &&
      !p.areaShadowRaySamples)
    visibilityPass = false;
  markPreparation("lighting-planning");
  // The first diffuse/unlit frame has no AO or shadow work. Build shared
  // programs when a frame first needs them, including after a runtime mode
  // change. The base color pipeline remains independent of these passes.
  p.ensureSharedPipelines(
      scenePipelines, aoEnabled,
      !depthOnly && lit && clusters.counts[0] > clusters.counts[1],
      !rasterLit && !depthOnly &&
          (authoredShadows || lighting.shadowParams[2] > .5f),
      hasOpacity && !depthOnly);
  markPreparation("shared-pipelines");
  auto &cachedColor =
      environmentVisibility
          ? scenePipelines.environmentCachedPipelines[environmentImportance]
          : scenePipelines.cachedPipelines;
  if (visibilityPass) {
    try {
      p.prepareVisibility(visibilityCount);
      if ((!surfaceResolve && !cachedColor.opaque) ||
          !scenePipelines.visibilityPrepass || !p.visibilityPipeline)
        p.createPipelines(scenePipelines, false, areaLights, shadowLights, true,
                          {}, environmentVisibility, environmentImportance,
                          false, 0, !surfaceResolve);
      if (hasOpacity && ((!surfaceResolve && !cachedColor.opacity) ||
                         !scenePipelines.visibilityOpacityPrepass))
        p.createPipelines(scenePipelines, true, areaLights, shadowLights, true,
                          {}, environmentVisibility, environmentImportance,
                          false, 0, !surfaceResolve);
    } catch (const VulkanError &error) {
      if (p.visibilityMode != Impl::VisibilityMode::Automatic ||
          (error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
           error.result != VK_ERROR_OUT_OF_HOST_MEMORY))
        throw;
      p.disableVisibility();
      visibilityPass = false;
    }
  }
  markPreparation("visibility-resources");
  auto &variant =
      environmentVisibility
          ? scenePipelines
                .environmentPipelines[unsigned(areaLights) |
                                      (unsigned(shadowLights) << 1) |
                                      (unsigned(environmentImportance) << 2)]
          : scenePipelines.shadowedPipelines[areaLights];
  auto &scenePipeline =
      depthOnly
          ? scenePipelines.depthPipelines[p.samples == VK_SAMPLE_COUNT_4_BIT]
                .opaque
      : visibilityPass ? cachedColor.opaque
      : (shadowLights || environmentVisibility)
          ? variant.opaque
          : (areaLights ? scenePipelines.areaPipeline
                        : scenePipelines.pipeline);
  auto &sceneOpacityPipeline =
      depthOnly
          ? scenePipelines.depthPipelines[p.samples == VK_SAMPLE_COUNT_4_BIT]
                .opacity
      : visibilityPass ? cachedColor.opacity
      : (shadowLights || environmentVisibility)
          ? variant.opacity
          : (areaLights ? scenePipelines.areaOpacityPipeline
                        : scenePipelines.opacityPipeline);
  auto &sceneTransparentPipeline =
      (shadowLights || environmentVisibility)
          ? variant.transparent
          : (areaLights ? scenePipelines.areaTransparentPipeline
                        : scenePipelines.transparentPipeline);
  if (!materials && !surfaceResolve && !scenePipeline &&
      (depthOnly || !opaqueDraws.empty()))
    p.createPipelines(scenePipelines, false, areaLights, shadowLights,
                      visibilityPass,
                      depthOnly ? p.samples : VkSampleCountFlagBits{},
                      environmentVisibility, environmentImportance);
  if (!materials && !surfaceResolve && hasOpacity && !sceneOpacityPipeline &&
      (depthOnly || !opaqueDraws.empty()))
    p.createPipelines(scenePipelines, true, areaLights, shadowLights,
                      visibilityPass,
                      depthOnly ? p.samples : VkSampleCountFlagBits{},
                      environmentVisibility, environmentImportance);
  const bool allowTransparentPreview = !materials && !depthOnly &&
      request.allowProvisionalPipeline && p.hdrSceneColor &&
      request.effects.shading == ShadingMode::Lit &&
      !p.transparentWarmupFailed && !p.transparentPreviewWarmupFailed;
  if (!materials && !p.transparentDraws.empty() &&
      p.transparentWarmupTarget == &sceneTransparentPipeline)
    p.publishTransparentWarmup(!allowTransparentPreview);
  const bool previewTransparent = allowTransparentPreview &&
      !p.transparentDraws.empty() && !sceneTransparentPipeline;
  if(previewTransparent && p.transparentPreviewWarmupTarget ==
                             &scenePipelines.transparentPreviewPipeline)
    p.publishTransparentPreviewWarmup(true);
  if(previewTransparent && !scenePipelines.transparentPreviewPipeline)
    p.createPipelines(scenePipelines, true, false, false, false, {}, false,
                      false, false, 0, false, nullptr, 0, false, false,
                      &scenePipelines.transparentPreviewPipeline, false, nullptr,
                      true, false, true);
  if (!materials && !depthOnly && !p.transparentDraws.empty() &&
      !sceneTransparentPipeline && !previewTransparent)
    p.createPipelines(scenePipelines, true, areaLights, shadowLights, false, {},
                      environmentVisibility, environmentImportance, false, 0,
                      !surfaceResolve);
  const unsigned materialVariant =
      unsigned(areaLights) | (unsigned(shadowLights) << 1);
  if (materials) {
    if (deferredDiffuse)
      for (auto &program : materials->programs->classes)
        if (!program.diffusePrepare)
          p.createDiffusePreparePipeline(program, true);
    for (auto &program : materials->programs->classes)
      if (!deferredDiffuse && !program.variants[materialVariant].opaque)
        p.createPipelines(scenePipelines, true, areaLights, shadowLights, false,
                          {}, false, false, false, 0, true, &program, 0, false,
                          false, nullptr, false, nullptr,
                          /*forwardTransparent=*/false);
    for (const auto &item : p.transparentDraws) {
      auto &program =
          materials->programs->classes
              [rasterLit ? 0 : materials->classes[item.draw.firstInstance]];
      if (!program.variants[materialVariant].transparent)
        p.createPipelines(scenePipelines, true, areaLights, shadowLights, false,
                          {}, false, false, false, 0,
                          /*forwardOpaque=*/false, &program);
    }
  }
  markPreparation("scene-pipelines");
  // Even an unused branch can increase resolve cost. Match the three
  // minimum counts in dense/prepare.comp using conservative CPU bounds.
  // The GPU checks actual coverage and shadow assignments.
  const auto localCount = p.lights.records.size() - p.lights.directional;
  const bool denseAdmitted =
      lit && request.effects.shading == ShadingMode::Lit &&
      (p.lights.rectangles >= 64 ||
       (p.denseLights && localCount >= (areaLights ? 96u : 256u)));
  const bool denseResolve = surfaceResolve && !materials && !skyActive &&
                            p.panelLayout &&
                            (p.denseLights ? denseAdmitted : areaLights);
  const auto resolveMode = denseResolve ? SceneMaterialPipelines::denseResolveMode : 2u;
  auto &surfaces = skyActive      ? scenePipelines.surfaceSkyPipelines
                   : denseResolve ? scenePipelines.denseResolvePipelines
                                  : scenePipelines.surfaceResolvePipelines;
  unsigned surfaceVariant =
      unsigned(areaLights) | unsigned(shadowLights) << 1 |
      unsigned(visibilityPass) << 2 | unsigned(environmentVisibility) << 3 |
      unsigned(environmentImportance) << 4;
  // Hiding the last rectangle or shadowed light selects a variant that may
  // not be compiled yet; an interactive frame would then show the flat
  // preview surface for a frame. A compiled variant with the area-light or
  // shadow path enabled shades the smaller light set exactly (its loops see
  // no such lights), so serve that while the exact variant compiles.
  if (surfaceResolve && !materials && request.allowProvisionalPipeline &&
      !p.adaptiveShading) {
    const auto ready = [&](unsigned variant) {
      return surfaces[variant] &&
             (!scenePipelines.surfaceResolveRegionalPipelines[surfaceVariant] ||
              scenePipelines.surfaceResolveRegionalPipelines[variant]) &&
             (!p.directLighting || scenePipelines.directCapturePipelines[variant]);
    };
    if (!surfaces[surfaceVariant])
      for (unsigned extra : {1u, 2u, 3u})
        if (ready(surfaceVariant | extra)) {
          surfaceVariant |= extra;
          break;
        }
  }
  auto &fullSurfacePipeline = surfaces[surfaceVariant];
  bool previewSurface = false;
  if (surfaceResolve) {
    auto *surfaceProgram =
        rasterSurface ? &materials->programs->classes[0] : nullptr;
    if (surfaceProgram) {
      const auto &surfaceId = p.cameraWork ? surfaceProgram->surfaceIdGpu
                                           : surfaceProgram->surfaceId;
      if (!surfaceId)
        p.createPipelines(scenePipelines, true, false, false, false, {}, false,
                          false, false, 1, true, surfaceProgram);
      if (!surfaceProgram->surfaceResolve[surfaceVariant])
        p.createPipelines(scenePipelines, true, areaLights, shadowLights,
                          visibilityPass, {}, environmentVisibility,
                          environmentImportance, false, 2, true,
                          surfaceProgram);
    } else {
      if (!scenePipelines.surfaceIdPipelines[0])
        p.createPipelines(scenePipelines, false, false, false, false, {}, false,
                          false, false, 1);
      if (hasOpacity && !scenePipelines.surfaceIdPipelines[1])
        p.createPipelines(scenePipelines, true, false, false, false, {}, false,
                          false, false, 1);
      if (!fullSurfacePipeline) {
        if (request.allowProvisionalPipeline && p.hdrSceneColor &&
            request.effects.shading == ShadingMode::Lit &&
            !p.surfaceWarmupFailed) {
          if (!scenePipelines.surfacePreviewPipeline)
            p.createPipelines(scenePipelines, true, areaLights, shadowLights,
                              visibilityPass, {}, environmentVisibility,
                              environmentImportance, false, 2, true, nullptr, 0,
                              false, skyActive, nullptr, true);
          previewSurface = true;
        } else {
          if (p.surfaceWarmupTarget == &fullSurfacePipeline)
            p.publishSurfaceWarmup(true);
          if (!fullSurfacePipeline)
            p.createPipelines(scenePipelines, true, areaLights, shadowLights,
                              visibilityPass, {}, environmentVisibility,
                              environmentImportance, false, resolveMode, true,
                              nullptr, 0, false, skyActive);
        }
      }
    }
  }
  markPreparation("surface-pipelines");
  if (surfaceResolve && p.directLighting) {
    p.directLighting->prepare(p.width, p.height);
    if (request.effects.shading == ShadingMode::Lit &&
        !scenePipelines.directCapturePipelines[surfaceVariant])
      p.createPipelines(scenePipelines, true, areaLights, shadowLights, false,
                        {}, environmentVisibility, environmentImportance, false,
                        6);
  }
  const bool separatedVisibility =
      surfaceResolve && environmentVisibility && p.surfaceVisibility;
  if (separatedVisibility &&
      !scenePipelines.surfaceVisibilityPipelines[environmentImportance])
    p.createPipelines(scenePipelines, false, false, false, false, {}, true,
                      environmentImportance, false, 3);
  const bool queuedVisibility =
      separatedVisibility && p.surfaceVisibilityQueued;
  if (queuedVisibility) {
    if (!scenePipelines.surfaceClassifyPipelines[environmentImportance])
      p.createPipelines(scenePipelines, false, false, false, false, {}, true,
                        environmentImportance, false, 4);
    p.createVisibilityWorkPipelines(scenePipelines, environmentImportance);
    if (p.surfaceMaterialPrepared && !scenePipelines.surfaceMaterialPipeline)
      p.createPipelines(scenePipelines, true, false, false, false, {}, false,
                        false, false, 5);
  }
  const bool colorDepthPrepass =
      !materials && !surfaceResolve && !depthOnly && p.indexCount &&
      (p.colorDepthMode == Impl::ColorDepthMode::Forced ||
       (p.colorDepthMode == Impl::ColorDepthMode::Automatic &&
        environmentVisibility));
  if (colorDepthPrepass) {
    const auto &depthPipelines =
        scenePipelines.depthPipelines[p.samples == VK_SAMPLE_COUNT_4_BIT];
    if (!depthPipelines.opaque)
      p.createPipelines(scenePipelines, false, false, false, false, p.samples);
    if (hasOpacity && !depthPipelines.opacity)
      p.createPipelines(scenePipelines, true, false, false, false, p.samples);
  }
  markPreparation("auxiliary-pipelines");
  if (p.serial == UINT64_MAX)
    throw std::overflow_error("Frame serial exhausted");
  uint32_t slot = uint32_t(p.serial % frameCount);
  auto &s = p.slots[slot];
  preparation.reset();
  wall.mark("prepare");
  check(vkWaitForFences(p.device, 1, &s.fence, VK_TRUE, UINT64_MAX));
  p.bindViewTargets(slot);
  s.panelConsumer = denseResolve && !previewSurface &&
                    scenePipelines.panelResolve[surfaceVariant];
  s.panelActive = s.panelAudit = false;
  if (s.panelConsumer) {
    p.preparePanels(s, denseAdmitted,
                    clusters.grid[0] * clusters.grid[1] * clusters.grid[2]);
    if (s.panelActive && !scenePipelines.surfaceMaterialPipeline)
      p.createPipelines(scenePipelines, true, true, false, false, {}, false,
                        false, false, 5);
  }
  p.observeClusterTotal(s);
  // The readback may shrink capacity. Publish the same capacity that
  // prepareLightBuffers will allocate before checking the slot's cache.
  if (clusters.grid[0]) {
    const uint32_t cells = clusters.grid[0] * clusters.grid[1] * clusters.grid[2];
    p.clusterLightsPerCell = std::min(p.clusterLightsPerCell, (64u << 20) / cells);
    clusters.grid[3] = p.clusterLightsPerCell;
  }
  p.observeVisibleDepth(s);
  // The most recent frame's visible depth when it has already completed
  // (always under synchronous stepping): the GI focus and sun cascades then
  // follow the camera with one frame of lag instead of the frames in flight
  // (occlusion_reveal's revealed objects fell outside a stale grid, H53).
  if (frameCount > 1 && p.serial > 0) {
    auto &previous = p.slots[uint32_t((p.serial - 1) % frameCount)];
    if (&previous != &s && previous.visibleDepthPending &&
        vkGetFenceStatus(p.device, previous.fence) == VK_SUCCESS)
      p.observeVisibleDepth(previous);
  }
  p.retireCoverage(slot);
  // Withdraw readiness before preparation can change any retained work buffer.
  // Exceptions leave this slot invalid; only successful submission republishes
  // a dependency record. Other in-flight slots keep their own records.
  const auto previousCameraVisibility = std::exchange(s.cameraVisibility, {});
  if (p.packedInstanceUploads)
    p.packedInstanceUploads->retireUploadSources(slot);
  if (p.instanceFactorUploads && p.instanceFactorUploads->failure(slot))
    throw std::runtime_error("Certified GPU instance composition failed");
  p.observePackedCompletion(s);
  s.packedCompletion={};
  s.packedDiagnosticsReported=false;
  // No factor revision becomes submitted merely because command recording
  // began. Drop any unsubmitted command buffer before rolling back ownership.
  struct FactorSubmission {
    Impl& renderer;
    Impl::Slot& frame;
    unsigned slot;
    bool submitted{};
    ~FactorSubmission() {
      if (!submitted && (frame.factorPrepared || frame.packedPrepared)) {
        vkResetCommandBuffer(frame.cmd, 0);
        if (frame.factorPrepared) renderer.instanceFactorUploads->abort(slot);
        if (frame.packedPrepared) renderer.packedInstanceUploads->abort(slot);
      }
      frame.factorPrepared = false;
      frame.packedPrepared = false;
    }
  } factorSubmission{p, s, slot};
  wall.mark("slot-wait");
  if (p.timestampsPerFrame == Impl::profileTimestampCount || p.rasterQueries)
    p.readGpuTimings(slot);
  std::unique_ptr<detail::WallProfile> submission;
  if (wall.enabled())
    submission = std::make_unique<detail::WallProfile>("vulkan-record",
                                                       p.serial + 1);
  auto markSubmission = [&](const char *phase) {
    if (submission)
      submission->mark(phase);
  };
  if (aoEnabled) {
    if (materials)
      for (auto &program : materials->programs->classes)
        p.ensureMaterialAoPipeline(program, false);
    p.ensureAoTargets(s);
  }
  markSubmission("ao-targets");
  if (s.materials && !s.materials->storage->uploadPending())
    s.materials->storage->retireUpload();
  s.materials = snapshot;
  s.textures = p.textureResources;
  const bool linearColorActive =
      !materials && bool(p.hdrSceneColor) && !depthOnly;
  if (linearColorActive)
    p.hdrSceneColor->prepare(slot, p.width, p.height);
  markSubmission("hdr-targets");
  const bool hdrDisplayActive =
      bool(p.hdrDisplay) && surfaceResolve && !previewSurface;
  const bool reflectionsActive =
      hdrDisplayActive && !previewSurface && bool(p.screenReflections) && lit &&
      request.effects.reflections && request.effects.screenSpaceReflections;
  std::array<float, 16> hdrInverseCamera{};
  if (hdrDisplayActive) {
    hdrInverseCamera = inverse(matrix);
  }
  s.adaptiveShadingActive = bool(p.adaptiveShading) && surfaceResolve &&
                            !depthOnly &&
                            request.effects.shading == ShadingMode::Lit;
  if (s.adaptiveShadingActive)
    p.adaptiveShading->prepare(
        slot, p.width, p.height, s.color.view, surfaceVariant,
        linearColorActive ? p.hdrSceneColor->view(slot) : VK_NULL_HANDLE,
        commonMaterials);
  markSubmission("adaptive-targets");
  s.shadowReuseRecorded = false;
  s.shadowReuseReasons = 0;
  s.environmentOcclusionCount = 0;
  const bool localLights = clusters.counts[0] > clusters.counts[1];
  size_t clusterCount = localLights ? size_t(clusters.grid[0]) *
                                          clusters.grid[1] * clusters.grid[2]
                                    : 1;
  const VkBuffer clusterIndicesBefore = s.clusterIndices.handle;
  p.prepareLightBuffers(s, clusterCount, authoredShadows);
  // Resizing the light list (observeClusterTotal) reallocates this slot's
  // count and index buffers even when its cluster parameters are unchanged;
  // their cached lists are then gone.
  // Ranges this slot measures first (recordShadowRanges) narrow its lights' cells: assign them
  // again, or a static view would keep the assignment made before its lights' maps were measured.
  const bool rebuildClusters =
      localLights &&
      (s.clusterRevision != p.lightRevision || s.clusterIndices.handle != clusterIndicesBefore ||
       std::memcmp(&s.assignedClusters, &clusters, sizeof(clusters)) != 0 ||
       !s.shadowRangeViews.empty());
  markSubmission("light-buffers");
  // Visibility slots of traced sphere, spot and sun planes: the denoiser keeps no history for them
  // (area_shadow_temporal.comp), since a moving sun or caster then lagged and a short history
  // flickered more.
  uint64_t freshAreaPlanes = 0;
  if (visibilityPass) {
    uint32_t index = 0, dedicated = 0;
    for (auto &light : shadows.lights)
      if (traceSpheres && size_t(&light - shadows.lights.data()) < pointSelection.size() &&
          pointSelection[size_t(&light - shadows.lights.data())] && light.axisU[3] > 0 &&
          (uint32_t(light.axisV[3]) & OVR_SHADOW_VIEW_MASK) == 0) {
        // A traced sphere, spot or sun (no shadow views): its own plane, its slot negated in
        // shapingCone.w, whose positive values flag rectangle cones (cluster.h: 1 on every light by
        // default).
        const uint32_t plane = index = std::max(index, 1u) + 1;
        light.shapingCone[3] =
            -(p.specularAreaShadows() ? float(2 * plane - 1) + .5f : float(plane));
        const uint32_t slot = p.specularAreaShadows() ? 2 * plane - 2 : plane - 1;
        for (uint32_t s = slot; s <= slot + uint32_t(p.specularAreaShadows()) && s < 64; ++s)
          freshAreaPlanes |= uint64_t(1) << s;
      } else if (light.intensityType[3] > 2.5f && light.axisU[3] > 0) {
        const uint32_t plane = !p.combinedAreaShadows() ? ++index
                               : p.sharesCombinedPlane(light) || dedicated >= dedicatedRectangles
                                   ? 1
                                   : (++dedicated, index = std::max(index, 1u) + 1);
        // With specular planes, plane k's slot is 2k - 1 (its specular plane follows) and + 0.5
        // marks it.
        light.directionOuter[3] =
            p.specularAreaShadows() ? float(2 * plane - 1) + .5f : float(plane);
      }
    // A slot whose lights changed since last frame (moved, resized, reshaped, dimmed; any record
    // field) starts afresh for a frame like the point planes: its history estimated the old lights,
    // and the sequence lagged an animated light (usd-render-harness luxtest rect, whose light
    // changes every frame). The combined plane restarts when any of its lights changes.
    std::array<uint64_t, 64> slotLights{};
    for (const auto &light : shadows.lights) {
      const bool point =
          light.intensityType[3] < 2.5f && light.axisU[3] > 0 && light.shapingCone[3] <= -1;
      if (!point && !(light.intensityType[3] > 2.5f && light.axisU[3] > 0)) continue;
      const uint32_t slot = uint32_t(point ? -light.shapingCone[3] : light.directionOuter[3]) - 1;
      if (slot >= 64) continue;
      uint64_t hash = 1469598103934665603ull;
      const auto *bytes = reinterpret_cast<const unsigned char *>(&light);
      for (size_t b = 0; b < sizeof(light); ++b) hash = (hash ^ bytes[b]) * 1099511628211ull;
      slotLights[slot] = (slotLights[slot] ^ hash) * 1099511628211ull + 1;
    }
    for (uint32_t slot = 0; slot < 64; ++slot)
      if (slotLights[slot] != p.areaPlaneLights[slot] && slotLights[slot] != 0)
        for (uint32_t s = slot; s <= slot + uint32_t(p.specularAreaShadows()) && s < 64; ++s)
          freshAreaPlanes |= uint64_t(1) << s;
    p.areaPlaneLights = slotLights;
  }
  // Reuse the latest submitted result across slots. The shadow-scene revision
  // covers geometry, draw topology, alpha coverage and texture edits; camera
  // and eye cover rasterization and geometric-normal orientation. Resize
  // invalidates reuse.
  const bool sceneChanged = p.visibilitySceneRevision != p.shadowScene.revision;
  const bool receiverSceneChanged =
      sceneChanged &&
      (!p.selectiveShadowViews || p.areaShadowRaySamples ||
       p.shadowScene.allChanged ||
       p.visibilitySceneRevision != p.shadowScene.changesFromRevision ||
       detail::ShadowViewState::intersects(matrix,
                                           p.shadowScene.changedBounds));
  const bool rebuildReceivers =
      visibilityPass &&
      (!p.reuseVisibility || receiverSceneChanged ||
       std::memcmp(p.visibilityCamera.data(), matrix.data(), sizeof(matrix)) !=
           0 ||
       std::memcmp(p.visibilityEye.data(), lighting.eye.data(),
                   sizeof(lighting.eye)) != 0);
  // Compare planned records, including atlas view and visibility-slot indices.
  // Reordering, resizing or repacking lights must never reuse a different
  // emitter's visibility. All receivers remain valid for light-only edits.
  std::vector<std::array<uint32_t, 2>> visibilityRanges;
  if (visibilityPass) {
    if (rebuildReceivers || p.profileShadowReuse) {
      visibilityRanges.push_back({0, uint32_t(shadows.lights.size())});
    } else {
      for (uint32_t i = 0; i < shadows.lights.size(); ++i) {
        const auto &light = shadows.lights[i];
        if (light.intensityType[3] <= 2.5f || light.axisU[3] <= 0 ||
            light.directionOuter[3] < 1)
          continue;
        const uint32_t firstView = uint32_t(light.axisU[3]) - 1;
        const uint32_t viewCount =
            uint32_t(light.axisV[3]) & OVR_SHADOW_VIEW_MASK;
        if (i < p.visibilityLights.size() &&
            std::memcmp(&light, &p.visibilityLights[i], sizeof(light)) == 0 &&
            !p.shadowViews.rangeChanged(p.visibilityShadowEpochs, firstView,
                                        viewCount))
          continue;
        if (!visibilityRanges.empty() && visibilityRanges.back()[1] == i)
          visibilityRanges.back()[1] = i + 1;
        else
          visibilityRanges.push_back({i, i + 1});
      }
    }
  }
  if (visibilityPass && p.areaShadowMoments &&
      p.visibilityFilterableEvaluation != request.filterableAreaShadows)
    visibilityRanges = {{0, uint32_t(shadows.lights.size())}};
  // Traced rectangles have no shadow views whose changes would mark them stale: moving casters
  // change their visibility at a still receiver, and temporal accumulation draws new rays every
  // frame. Trace them every frame.
  if (visibilityPass && p.areaShadowRaySamples)
    visibilityRanges = {{0, uint32_t(shadows.lights.size())}};
  const bool rebuildVisibility = !visibilityRanges.empty();
  const uint32_t shadowReuseBase =
      uint32_t(OVR_LIGHTING_TABLE_FLOATS +
               uint64_t(p.width) * p.height * visibilityCount +
               (p.boundedVisibility
                    ? uint64_t(visibilityCount) * OVR_VISIBILITY_WORK_WORDS
                    : 0));
  const uint32_t shadowTileCount = ((p.width + 7) / 8) * ((p.height + 7) / 8);
  const uint32_t shadowTileSatBase = shadowReuseBase +
                                     OVR_SHADOW_REUSE_RECEIVER_OFFSET +
                                     p.width * p.height * p.shadowReceiverWords;
  const uint32_t shadowTileDependencyBase =
      shadowTileSatBase + OVR_SHADOW_TILE_SAT_WORDS;
  const uint32_t shadowTileQueueBase =
      shadowTileDependencyBase +
      visibilityCount * shadowTileCount * OVR_SHADOW_TILE_RECORD_WORDS;
  const uint32_t shadowTileReceiverBase =
      shadowTileQueueBase +
      visibilityCount * (OVR_SHADOW_TILE_QUEUE_HEADER_WORDS + shadowTileCount);
  const bool diffuseActive = bool(p.diffuseIrradiance) && !depthOnly &&
                             request.effects.shading == ShadingMode::Lit &&
                             request.effects.globalIllumination && p.indexCount;
  if (diffuseActive) {
    auto &schedule = p.diffuseIrradiance->schedule();
    schedule.topology(draws);
    {
      // Fit the probe grid to what the cameras see (focus()). Scene bounds
      // only refine the hysteresis; the GPU placement clips to the real ones.
      const auto &bounds = p.shadowScene.bounds;
      std::array<float, 3> lo{-1e30f, -1e30f, -1e30f}, hi{1e30f, 1e30f, 1e30f};
      if (bounds.valid())
        for (int c = 0; c < 3; ++c) {
          lo[c] = float(bounds.lo[c]);
          hi[c] = float(bounds.hi[c]);
        }
      // Several saved views alternating (multi-view) share one volume.
      schedule.focus({lighting.eye[0], lighting.eye[1], lighting.eye[2]},
                     p.visibleDepthEnabled() ? p.visibleFarDepth : -1.0, lo, hi,
                     p.savedViews.size() > 2);
    }
    p.diffuseLights.trackChanges(schedule, p.lights.records);
    uint64_t objects = 0;
    for (const auto &draw : draws)
      objects += draw.instanceCount;
    if (objects > UINT32_MAX)
      throw std::runtime_error("Diffuse dependency object count overflow");
    p.diffuseIrradiance->prepare(slot, s.lightingSet, uint32_t(objects));
    if (p.diffuseVisibility)
      p.diffuseVisibility->prepare(slot, s.lightingSet, p.width, p.height);
    // Owned input revisions prove unchanged geometry without another CPU
    // snapshot or comparison scan. Borrowed inputs retain their CPU snapshot.
    // If inactive frames overwrite the owner slot, conservatively refresh.
    const auto &previous = p.slots[p.diffuseRecordSlot];
    if (!p.diffuseRecordSerial || previous.serial != p.diffuseRecordSerial ||
        previous.instanceUpdates.size() != instances.size()) {
      p.diffuseIrradiance->invalidate();
      p.diffuseIrradiance->invalidateGeometry();
    } else if (!previous.instanceUpdates.matches(instances, previous.gpuTransformRanges))
      p.diffuseIrradiance->invalidateGeometry();
  }
  if (diffuseActive)
    p.diffuseLights.relight(p.diffuseIrradiance->schedule(), p.lights.records, p.lightRevision,
                            lighting);
  markSubmission("diffuse-resources");
  const bool areaRayWork = p.areaShadowRaySamples && rebuildVisibility;
  // Beside scene-probe GI, area-shadow rays trace only the hardware ray
  // scene: they must not rebuild the software scene GI reads (565 of a 600 ms
  // 1080p frame in the warehouse) nor advance its revision.
  const bool softwareSceneWork =
      (environmentVisibility && p.rayVisibilityRequested) ||
      (areaRayWork && !p.areaRaysBesideGi()) ||
      (p.directLightRays && !depthOnly && request.effects.shading == ShadingMode::Lit) ||
      (diffuseActive && p.diffuseIrradiance->needsScene()) || areaVisibilityActive ||
      softwareDepthActive;
  const bool sceneWork = (p.rayScene || p.softwareScene) && (softwareSceneWork || areaRayWork);
  // GI's camera gather and connectivity read this slot's software scene every
  // frame, not only when the field updates. Each frame-in-flight slot keeps
  // its own scene: once the field settled, later frames used slots last built
  // during the first, unsettled frames (fast GI's fresh renders converging in
  // one frame drew from them; guide H21). Rebuild a stale slot once.
  const bool sceneStale = diffuseActive && p.softwareScene &&
                          s.softwareSceneRevision != p.softwareSceneRevision;
  const bool rayActive = sceneWork || sceneStale;
  // Whether this frame rebuilds the software scene (always, unless only
  // beside-GI area rays made the frame ray-active). Ray-active passes bind
  // the slot's software scene, so a slot never built is built now.
  const bool softwareSceneActive =
      p.softwareScene && (!p.areaRaysBesideGi() || softwareSceneWork || sceneStale || skyActive ||
                          !p.softwareScene->descriptors(slot));
  if (p.softwareScene && (rayActive || skyActive) && softwareSceneActive) {
    if ((p.areaRaysBesideGi() ? softwareSceneWork : sceneWork) || skyActive)
      ++p.softwareSceneRevision;
    s.softwareSceneRevision = p.softwareSceneRevision;
  }
  if (diffuseActive && p.diffuseReceivers &&
      (!p.diffuseLights.ready() ||
       p.diffuseLights.lighting().renderControl[3] != lighting.renderControl[3]))
    p.diffuseReceivers->invalidate();
  // Ray scenes store positions relative to this origin, for precision. Near the eye it is snapped
  // to a 16-unit grid, so it changes rarely as the camera moves and unchanged instances keep their
  // ray-scene records (ray_scene.cpp); shaders take the eye itself from rayEye.
  const auto snapOrigin = [](float v) { return std::floor(v / 16.f) * 16.f; };
  const std::array<float, 4> rayOrigin =
      environmentVisibility && (p.rayVisibilityRequested || softwareDepthActive)
          ? fieldParameters.origin
          : std::array<float, 4>{snapOrigin(lighting.eye[0]), snapOrigin(lighting.eye[1]),
                                 snapOrigin(lighting.eye[2]), 0};
  // w: the environment plane's index + 1, or 0 (renderer_state.h environmentRayPlane;
  // visibility.comp).
  const std::array<float, 4> rayEye{lighting.eye[0], lighting.eye[1], lighting.eye[2],
                                    environmentPlane ? float(visibilityCount) : 0.f};
  s.shadowWorkSlots.clear();
  if (p.profileShadowWork && p.boundedVisibility && rebuildVisibility) {
    const size_t bytes =
        size_t(visibilityCount) * OVR_VISIBILITY_WORK_WORDS * sizeof(uint32_t);
    if (s.shadowWorkCapacity < bytes) {
      Buffer next;
      p.buffer(next, bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, true);
      p.destroy(s.shadowWorkReadback);
      s.shadowWorkReadback = next;
      s.shadowWorkCapacity = bytes;
    }
    for (const auto &range : visibilityRanges)
      for (uint32_t i = range[0]; i < range[1]; ++i) {
        const auto &light = shadows.lights[i];
        if (light.intensityType[3] > 2.5f && light.axisU[3] > 0 &&
            light.directionOuter[3] >= 1)
          s.shadowWorkSlots.push_back(uint32_t(light.directionOuter[3]) - 1);
      }
  }
  std::memcpy(s.clusterParams.mapped, &clusters, sizeof(clusters));
  if (authoredShadows && !shadows.lights.empty()) {
    std::memcpy(s.lights.mapped, shadows.lights.data(),
                shadows.lights.size() * sizeof(detail::LightRecord));
    // Remember atlas indices so disabling shadows restores raw light records.
  }
  s.lightRecordsShadowed = authoredShadows && !shadows.lights.empty();
  std::memcpy(s.shadowParameters.mapped, shadows.matrices.data(),
              sizeof(shadows.matrices));
  const uint32_t atlasSize = shadows.count ? detail::shadowAtlasSize : 1;
  if (!s.lightAtlas.handle || s.lightAtlasSize < atlasSize) {
    Image grown;
    try {
      p.image(grown, VK_FORMAT_D32_SFLOAT,
              VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                  VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
              VK_IMAGE_ASPECT_DEPTH_BIT, atlasSize, atlasSize);
    } catch (...) {
      p.destroy(grown);
      throw;
    }
    p.destroy(s.lightAtlas);
    s.lightAtlas = grown;
    s.lightAtlasSize = atlasSize;
    s.lightAtlasInitialized = false;
    VkDescriptorImageInfo info{p.shadowSampler, s.lightAtlas.view,
                               VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = s.lightingSet;
    write.dstBinding = 14;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = &info;
    vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
    info.sampler = p.depthSampler;
    write.dstBinding = 15;
    vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
  }
  if ((p.profileShadowReuse || p.reuseShadowTiles) && visibilityPass) {
    // The prior atlas must be the latest successfully submitted cached frame,
    // not the old contents of the current three-frame slot. A fallback gap
    // makes every old certificate ineligible, even when its fence completed.
    const auto &previous = p.slots[p.shadowReuseSlot];
    if (!p.shadowReuseSerial || p.shadowReuseSerial != p.serial ||
        p.shadowReuseSlot == slot)
      s.shadowReuseReasons |= 1;
    if (!p.visibilityTablesInitialized)
      s.shadowReuseReasons |= 2;
    if (std::memcmp(p.visibilityCamera.data(), matrix.data(), sizeof(matrix)) ||
        std::memcmp(p.visibilityEye.data(), lighting.eye.data(),
                    sizeof(lighting.eye)))
      s.shadowReuseReasons |= 4;
    if (p.visibilityLights.size() != shadows.lights.size() ||
        (!shadows.lights.empty() &&
         std::memcmp(p.visibilityLights.data(), shadows.lights.data(),
                     shadows.lights.size() * sizeof(detail::LightRecord))))
      s.shadowReuseReasons |= 8;
    if (previous.shadowViewCount != shadows.count ||
        previous.lightAtlasTileSize != shadows.tileSize ||
        std::memcmp(previous.shadowMatrices.data(), shadows.matrices.data(),
                    sizeof(shadows.matrices)) ||
        std::memcmp(previous.shadowDepth.data(), shadows.depth.data(),
                    sizeof(shadows.depth)))
      s.shadowReuseReasons |= 16;
    if (!previous.lightAtlasInitialized ||
        previous.lightAtlasSize != s.lightAtlasSize)
      s.shadowReuseReasons |= 32;
    // Changed camera/light/layout metadata uses ordinary dense computation.
    // Stable metadata with a missing certificate gets one traced seed frame.
    // Otherwise a missing serial would permanently prevent recovery to reuse.
    if (rebuildVisibility &&
        (p.profileShadowReuse || (s.shadowReuseReasons & ~1u) == 0)) {
      if (!s.shadowReuseParameters.handle)
        p.buffer(s.shadowReuseParameters, OVR_SHADOW_REUSE_PARAMETER_BYTES,
                 VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
      if ((p.profileShadowReuse || p.profileShadowTiles) &&
          !s.shadowReuseReadback.handle)
        p.buffer(s.shadowReuseReadback,
                 OVR_SHADOW_REUSE_HEADER_WORDS * sizeof(uint32_t),
                 VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, true);
      std::array<std::array<uint32_t, 4>, 6> parameters{
          {{shadowReuseBase, p.width, p.height, visibilityCount},
           {s.shadowReuseReasons == 0 ? 1u : 0u,
            (p.profileShadowReuse || p.profileShadowTiles) ? 1u : 0u, 0, 0},
           {shadows.tileSize, shadows.count, p.shadowReceiverWords, 0},
           {shadowTileSatBase, shadowTileDependencyBase, shadowTileQueueBase,
            p.reuseShadowTiles ? shadowTileReceiverBase : 0},
           {UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX},
           {UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX}}};
      if (p.selectiveShadowViews && s.shadowReuseReasons == 0)
        for (uint32_t view = 0; view < shadows.count; ++view)
          if (p.shadowViews.epochs[view] == previous.shadowEpochs[view])
            parameters[4 + (view >> 7)][(view >> 5) & 3] &=
                ~(1u << (view & 31));
      static_assert(sizeof(parameters) == OVR_SHADOW_REUSE_PARAMETER_BYTES);
      std::memcpy(s.shadowReuseParameters.mapped, parameters.data(),
                  sizeof(parameters));
      // Invalid frames bind the current atlas as a harmless initialized source;
      // the shader does not sample a previous atlas until the gate is valid.
      p.shadowReuseAudit->update(
          slot,
          {p.depthSampler,
           s.shadowReuseReasons ? s.lightAtlas.view : previous.lightAtlas.view,
           VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
          {s.shadowReuseParameters.handle, 0, sizeof(parameters)});
      s.shadowReuseRecorded = true;
    }
  }
  if (p.reuseShadowTiles && s.shadowReuseRecorded)
    visibilityRanges = {{0, uint32_t(shadows.lights.size())}};
  std::vector<uint32_t> dirtyShadowViews;
  for (uint32_t i = 0; i < shadows.count; ++i)
    if (!s.lightAtlasInitialized || s.lightAtlasTileSize != shadows.tileSize ||
        (p.selectiveShadowViews
             ? s.shadowEpochs[i] != p.shadowViews.epochs[i]
             : s.shadowSceneRevision != p.shadowScene.revision) ||
        i >= s.shadowViewCount || s.shadowMatrices[i] != shadows.matrices[i] ||
        s.shadowDepth[i] != shadows.depth[i])
      dirtyShadowViews.push_back(i);
  // OVR_PROFILE_SHADOW_VIEWS=1: why shadow views re-render this frame.
  static const bool profileShadowViews = [] {
    const char *value = std::getenv("OVR_PROFILE_SHADOW_VIEWS");
    return value && std::strcmp(value, "1") == 0;
  }();
  if (profileShadowViews) {
    unsigned moved = 0, content = 0, slotState = 0;
    for (const auto i : dirtyShadowViews) {
      if (!s.lightAtlasInitialized || s.lightAtlasTileSize != shadows.tileSize ||
          i >= s.shadowViewCount)
        ++slotState;
      else if (s.shadowMatrices[i] != shadows.matrices[i] || s.shadowDepth[i] != shadows.depth[i])
        ++moved;
      else
        ++content;
    }
    std::fprintf(stderr,
                 "OVRSHADOWVIEWS serial=%llu views=%u dirty=%zu matrix=%u content=%u slot=%u "
                 "lights=%zu tile=%u\n",
                 static_cast<unsigned long long>(p.serial + 1), shadows.count,
                 dirtyShadowViews.size(), moved, content, slotState,
                 shadows.lights.size(), unsigned(shadows.tileSize));
  }
  std::vector<uint32_t> dirtyStaticViews;
  for (uint32_t i = 0; i < shadows.count; ++i)
    if (!p.staticShadowInitialized || p.staticShadowDeferred[i] ||
        p.staticShadowTileSize != shadows.tileSize ||
        (p.selectiveShadowViews
             ? p.staticShadowEpochs[i] != p.shadowViews.staticEpochs[i]
             : p.staticShadowRevision != p.shadowScene.staticRevision) ||
        i >= p.staticShadowViewCount ||
        p.staticShadowMatrices[i] != shadows.matrices[i] ||
        p.staticShadowDepth[i] != shadows.depth[i])
      dirtyStaticViews.push_back(i);
  if (p.areaShadowMoments && !depthOnly) {
    if (!p.areaMoments)
      p.areaMoments = std::make_unique<detail::FilterableAreaShadows>(
          p.physical, p.device, p.filterableShadowOptions.exponent);
    {
      // Atlas replacement can drain the device, including retained readbacks.
      std::lock_guard lock(p.queueMutex);
      p.areaMoments->prepare(slot, shadows, s.lightAtlas.view,
                             request.filterableAreaShadows);
    }
    const auto info = p.areaMoments->sampled();
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = s.lightingSet;
    write.dstBinding = 38;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = &info;
    vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
    const auto parameters = p.areaMoments->evaluation(slot);
    write.dstBinding = 39;
    write.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    write.pImageInfo = nullptr;
    write.pBufferInfo = &parameters;
    vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
  }
  if (shadows.count && !p.staticShadowAtlas.handle) {
    Image next;
    try {
      p.image(next, VK_FORMAT_D32_SFLOAT,
              VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                  VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
              VK_IMAGE_ASPECT_DEPTH_BIT, detail::shadowAtlasSize,
              detail::shadowAtlasSize);
    } catch (...) {
      p.destroy(next);
      throw;
    }
    p.staticShadowAtlas = next;
  }
  const bool shadowEnabled = !depthOnly && lighting.shadowParams[2] > .5f;
  const uint32_t shadowSize = shadowEnabled ? 2048 : 1;
  if (!s.shadow.handle || s.shadowSize < shadowSize) {
    Image grown;
    try {
      p.image(grown, VK_FORMAT_D32_SFLOAT,
              VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                  VK_IMAGE_USAGE_SAMPLED_BIT,
              VK_IMAGE_ASPECT_DEPTH_BIT, shadowSize, shadowSize);
    } catch (...) {
      p.destroy(grown);
      throw;
    }
    p.destroy(s.shadow);
    s.shadow = grown;
    s.shadowSize = shadowSize;
    s.shadowInitialized = false;
    VkDescriptorImageInfo info{p.shadowSampler, s.shadow.view,
                               VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = s.lightingSet;
    write.dstBinding = 1;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = &info;
    vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
  }
  markSubmission("shadow-resources");
  if (p.spatialResolve &&
      (capture || captureGpu || captureDepth || request.motionReadback))
    p.spatialResolve->validate(p.outputWidth, p.outputHeight,
                               request.motionReadback);
  const auto outputHandleType =
      request.dmaBufCapture ? VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT
      : p.externalMemory    ? VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT
                            : VkExternalMemoryHandleTypeFlagBits{};
  if (captureGpu && s.gpuColor.handle &&
      s.gpuColor.externalType != outputHandleType)
    p.destroy(s.gpuColor);
  if (captureGpu && !s.gpuColor.handle) {
    std::lock_guard lock(p.outputPoolMutex);
    const auto pooled =
        std::find_if(p.outputPool.begin(), p.outputPool.end(),
                     [&p, outputHandleType](const Impl::PooledOutput &entry) {
                       return entry.width == p.outputWidth && entry.height == p.outputHeight &&
                           entry.buffer.externalType == outputHandleType;
                     });
    if (pooled != p.outputPool.end()) {
      s.gpuColor = pooled->buffer;
      p.outputPoolBytes -= s.gpuColor.allocationBytes +
          (s.gpuColor.dmaBufImage ? s.gpuColor.dmaBufImage->allocationBytes : 0);
      *pooled = p.outputPool.back();
      p.outputPool.pop_back();
      s.externalOwner = s.gpuColor.externalBuffer();
    } else {
      p.buffer(s.gpuColor, VkDeviceSize(p.outputWidth) * p.outputHeight * 4,
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                   VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                   VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
               false, false, outputHandleType != 0, 0,
               outputHandleType ==
                       VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT
                   ? outputHandleType
                   : VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT);
      s.externalOwner = false;
    }
    if (request.dmaBufCapture && p.drmModifierImages && !s.gpuColor.dmaBufImage)
      s.gpuColor.dmaBufImage = p.createDmaBufImage(p.outputWidth, p.outputHeight);
  }
  if (capture && !s.readback.handle)
    p.buffer(s.readback, VkDeviceSize(p.outputWidth) * p.outputHeight * 4,
             VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
             true, true);
  if (captureDepth && !s.depthReadback.handle)
    p.buffer(s.depthReadback,
             VkDeviceSize(p.outputWidth) * p.outputHeight * sizeof(float),
             VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                 (p.spatialResolve ? VK_BUFFER_USAGE_STORAGE_BUFFER_BIT : 0),
             true, true);
  // From here the slot's staging/ownership can describe an unsubmitted frame.
  // A later failure must not pair those new revisions with an old GI serial.
  s.serial = 0;
  p.reserveInstances(s, instances.size());
  const VkDeviceSize motionBytes =
      VkDeviceSize(p.width) * p.height * sizeof(MotionVector);
  const VkDeviceSize transformBytes =
      80 + instances.size() * sizeof(detail::MotionTransform);
  if (p.surfaceMotion && !depthOnly) {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(p.physical, &properties);
    if (motionBytes > properties.limits.maxStorageBufferRange ||
        transformBytes > properties.limits.maxStorageBufferRange)
      throw std::runtime_error("Surface motion exceeds storage buffer range");
    if (instances.size() > s.motionInstanceCapacity || !s.motionTransforms.handle) {
      Buffer next;
      p.buffer(next, transformBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
      p.destroy(s.motionTransforms);
      s.motionTransforms = next;
      s.motionInstanceCapacity = instances.size();
    }
    if (!s.motionOutput.handle)
      p.buffer(s.motionOutput, motionBytes,
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                   VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                   VK_BUFFER_USAGE_TRANSFER_DST_BIT,
               false);
    if (request.motionReadback && !s.motionReadback.handle)
      p.buffer(s.motionReadback,
               VkDeviceSize(p.outputWidth) * p.outputHeight *
                   sizeof(MotionVector),
               VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                   (p.spatialResolve ? VK_BUFFER_USAGE_STORAGE_BUFFER_BIT : 0),
               true, true);
    p.motionPreparation->prepare(
        slot, p.motionState, request.instanceKeys, matrix,
        {p.width, p.height, uint32_t(p.vertexCount), uint32_t(p.splitVertices)},
        uint32_t(instances.size()), request.resetHistory,
        {s.instances.handle, 0, VkDeviceSize(instances.size()) * detail::instanceTransformStride},
        {s.motionTransforms.handle, 0, transformBytes});
  }
  static_assert(sizeof(Instance) == 208 && offsetof(Instance, pbr) == 192);
  if (surfaceResolve)
    p.surfaceBuffer->prepare(
        slot, p.width, p.height,
        {p.vertices.handle, p.indices.handle, s.instances.handle},
        {p.vertexCount * sizeof(Vertex),
         VkDeviceSize(p.indexCapacity) * sizeof(uint32_t), (instances.size() * sizeof(Instance))},
        {s.motionTransforms.handle, s.motionOutput.handle},
        {transformBytes, motionBytes});
  if (surfaceResolve && p.surfaceGroupProfile)
    p.surfaceGroupProfile->prepare(slot, p.serial + 1,
        p.surfaceBuffer->rasterView(slot), {p.width, p.height});
  markSubmission("surface-targets");
  if (deferredDiffuse) {
    if (!p.deferredDiffuse) {
      if (p.deferredDiffuseWarmup.valid())
        p.deferredDiffuse = p.deferredDiffuseWarmup.get();
      else
        p.deferredDiffuse = std::make_unique<detail::DeferredDiffuse>(
            p.physical, p.device, p.pipelineSetLayouts[0],
            p.pipelineCache->handle(), p.compactLightingSupported);
      p.pipelineCache->markDirty();
    }
    p.deferredDiffuse->prepare(slot, p.width, p.height, s.depth.view,
                               uint32_t(p.lights.records.size()) -
                                   p.lights.directional);
  }
  if (skyActive) {
    // History replacement can drain the device while a consumer reads color.
    std::lock_guard lock(p.queueMutex);
    p.skyVisibility->prepare(slot, p.width, p.height);
  }
  if (p.diffuseReceiverResolve)
    p.diffuseReceiverResolve->prepare(
        slot, s.lightingSet, p.width, p.height, matrix, uint32_t(p.vertexCount),
        p.splitVertices, diffuseActive && surfaceResolve);
  if (hdrDisplayActive) {
    VkDescriptorBufferInfo guides{};
    if (p.screenReflections) {
      p.screenReflections->prepare(
          slot, p.width, p.height, p.hdrSceneColor->view(slot), s.depth.view,
          p.surfaceBuffer->view(slot), matrix, hdrInverseCamera, lighting.eye,
          lighting.environmentLobes[1]);
      guides = p.screenReflections->guides(slot);
      VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      write.dstSet = s.lightingSet;
      write.dstBinding = 20;
      write.descriptorCount = 1;
      write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      write.pBufferInfo = &guides;
      vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
    }
    p.hdrDisplay->prepare(
        slot, p.hdrSceneColor->view(slot), p.surfaceBuffer->view(slot),
        s.depth.view, {s.instances.handle, 0, (instances.size() * sizeof(Instance))}, guides);
  }
  struct RegionalFrameGuard {
    detail::RegionalScene *scene;
    unsigned slot;
    ~RegionalFrameGuard() { if (scene) scene->abort(slot); }
  } regionalGuard{p.regionalScene.get(), slot};
  struct CoverageFrameGuard {
    Impl::Slot& frame;
    unsigned slot;
    bool submitted{};
    ~CoverageFrameGuard() {
      if(!submitted && frame.coverage) {
        vkResetCommandBuffer(frame.cmd,0);
        frame.coverage->abort(slot);
      }
    }
  } coverageGuard{s,slot};
  detail::DrawMetadataOwners drawMetadata{p.drawPlanState.identity(), snapshot, {}};
  s.regionalActive = false;
  s.cameraWorkActive = gpuCamera;
  // Establish GPU world/flag ownership before any geometry work binds inputs.
  // Later pass selection must not introduce a CPU world consumer unnoticed.
  const bool composeFactorWorlds = !authoredShadows &&
      !environmentVisibility && !diffuseActive && !rayActive && !skyActive &&
      !areaVisibilityActive && !softwareDepthActive;
  if (packedFrameEligible && !composeFactorWorlds)
    throw std::logic_error("Packed instance frame acquired an unqualified world consumer");
  p.prepareFactorInstances(slot, instances,
      packedFrameEligible ? instances.transformSource()->parentRanges()
      : transformClasses && factorFrameEligible && composeFactorWorlds
          ? p.transformClassState.gpuRanges()
          : std::span<const InstanceTransformSource::ParentRange>{},
      p.transparentCandidates);
  detail::CameraWork::GpuTransformClasses gpuClasses{};
  if (packedFrameEligible)
    gpuClasses = {s.packedPrepared ? p.packedInstanceUploads->flags(slot)
                                  : VkDescriptorBufferInfo{s.instances.handle, 0,
                                      VkDeviceSize(instances.size()) * sizeof(uint32_t)},
                  uint32_t(s.packedPrepared ? instances.transformSource()->firstFactoredSlot()
                                           : instances.size()),
                  p.cullCollapsed && cameraFrustum.finite && shadowFrustum.finite};
  if (p.regionalScene) {
    // Every consumer in this frame must decode the same published cut. Keep
    // histories and auxiliary scene visibility on source geometry until those
    // consumers have equivalent packed-geometry inputs.
    bool supported = gpuCamera && !rasterSurface &&
        !depthOnly && !colorDepthPrepass && !wireframeActive && !meshEdgesActive &&
        !outlinesActive && !p.diffuseReceivers &&
        !environmentVisibility && !diffuseActive && !rayActive && !skyActive &&
        !areaVisibilityActive && !softwareDepthActive && !visibilityPass &&
        !reflectionsActive && !s.adaptiveShadingActive && !p.surfaceMaterialPrepared &&
        !p.surfaceHistoryRequested && !p.surfaceResultReuseRequested &&
        p.indexCapacity < 0x80000000ull &&
        // Packed decoding uses the complete resident source/instance tables.
        // Keep ordinary attributes when a device cannot address that range.
        p.vertexCount <= p.diffuseInstanceTransformRange / sizeof(Vertex) &&
        p.indexCapacity <= p.diffuseInstanceTransformRange / sizeof(uint32_t) &&
        instances.size() <= p.diffuseInstanceTransformRange / sizeof(Instance);
    if (supported && surfaceResolve)
      supported = commonMaterials && !previewSurface && !shadowLights &&
          p.ensureRegionalSurfacePipelines(scenePipelines, areaLights);
    else if (supported)
      supported = materials &&
          std::all_of(materials->programs->classes.begin(), materials->programs->classes.end(),
              [&](auto &program) {
                // Surface cuts retain ordinary material coverage. Aggregate
                // admission remains restricted to certified opaque instances.
                return p.ensureRegionalMaterialPipeline(
                    program, deferredDiffuse, areaLights, shadowLights, true);
              });
    if (supported && aoEnabled)
      supported = materials
          ? std::all_of(materials->programs->classes.begin(), materials->programs->classes.end(),
                        [&](auto &program) { return p.ensureMaterialAoPipeline(program, true); })
          : p.ensureRegionalAoPipelines(scenePipelines);
    s.regionalActive = p.regionalScene->prepare(
        slot, opaqueDraws, instances,
        {s.instances.handle, 0, (instances.size() * sizeof(Instance))},
        materials && !rasterLit ? std::span<const uint32_t>(materials->classes)
                                : std::span<const uint32_t>{},
        snapshot ? std::span<const uint8_t>(snapshot->coverage)
                 : std::span<const uint8_t>{}, supported, drawMetadata, gpuClasses);
  }
  // Only the ordinary single-sample pipelines have identical coverage,
  // draw order and normal inputs for both passes.
  const bool identityAo = surfaceResolve && aoEnabled && !materials &&
                          !scenePipelines.commonRecords && !s.regionalActive &&
                          p.samples == VK_SAMPLE_COUNT_1_BIT;
  if (identityAo)
    for (unsigned opacity = 0; opacity <= unsigned(hasOpacity); ++opacity)
      if (!scenePipelines.surfaceIdAoPipelines[opacity])
        p.createPipelines(scenePipelines, opacity, false, false, false, {},
                          false, false, false, SceneMaterialPipelines::surfaceIdAoMode);
  if (s.regionalActive) {
    p.regionalScene->preparePrototypeProfile(slot, p.serial + 1, instances.size());
    drawMetadata.conditions = p.regionalScene->identity();
    // This slot is retired. Refresh only its geometry descriptors; an ID
    // target, when required, was prepared above for other resource consumers.
    p.surfaceBuffer->prepareGeometry(slot,
        {{{p.vertices.handle, 0, p.vertexCount * sizeof(Vertex)},
          {p.indices.handle, 0, VkDeviceSize(p.indexCapacity) * sizeof(uint32_t)},
          {s.instances.handle, 0, instances.size() * sizeof(Instance)}}},
        {{{s.motionTransforms.handle, 0, transformBytes},
          {s.motionOutput.handle, 0, motionBytes}}},
        p.regionalScene->geometryBindings(slot));
    if (p.samples == VK_SAMPLE_COUNT_1_BIT) {
      p.regionalScene->prepareTriangleProfile(slot,
          {p.vertices.handle, 0, p.vertexCount * sizeof(Vertex)},
          uint32_t(p.vertexCount), p.splitVertices ? 3u : 11u);
      p.regionalScene->prepareTinyRaster(slot,
          {p.vertices.handle, 0, p.vertexCount * sizeof(Vertex)},
          uint32_t(p.vertexCount), p.splitVertices ? 3u : 11u, p.width, p.height);
    }
  }
#ifdef OVR_VULKAN_MESH
  p.prepareRegionalMesh(slot,
                        s.regionalActive && surfaceResolve && commonMaterials);
#endif
  const bool coverageSupported=p.coverageRequested && gpuCamera && p.samples==VK_SAMPLE_COUNT_1_BIT &&
      request.effects.shading==ShadingMode::FlatDiffuse &&
      !depthOnly && !captureDepth && !request.motionReadback && !wireframeActive && !meshEdgesActive &&
      !debugLinesActive && !outlinesActive && !colorDepthPrepass && !aoEnabled && !p.surfaceMotion &&
      !environmentVisibility && !diffuseActive && !rayActive && !skyActive && !areaVisibilityActive &&
      !softwareDepthActive && !visibilityPass && !reflectionsActive && !s.adaptiveShadingActive &&
      !p.surfaceMaterialPrepared && !p.surfaceHistoryRequested && !p.surfaceResultReuseRequested &&
      !p.diffuseReceivers && !renderShadows && !shadowLights && !materials;
  if(coverageSupported && p.prepareCoverage(slot,opaqueDraws,instances,snapshot,linearColorActive))
    drawMetadata.conditions=s.coverage->conditionIdentity(slot);
  markSubmission("resources");
  if (s.cameraWorkActive)
    p.cameraWork->prepare(
        slot, opaqueDraws,
        instances, s.instances.handle, VK_NULL_HANDLE, 0, {},
        materials && !rasterLit ? std::span<const uint32_t>(materials->classes)
                                : std::span<const uint32_t>{},
        snapshot ? std::span<const uint8_t>(snapshot->coverage)
                 : std::span<const uint8_t>{},
        !wireframeActive && !meshEdgesActive && !depthOnly,
        s.coverage ? s.coverage->conditions(slot) : s.regionalActive ? p.regionalScene->conditions() : std::span<const uint32_t>{},
        s.coverage ? s.coverage->flags(slot) : s.regionalActive ? p.regionalScene->conditionFlags(slot) : VkDescriptorBufferInfo{},
        drawMetadata, gpuClasses);
  s.surfaceVisibilityActive = separatedVisibility;
  // Admission reads the retained source-work estimate after plan preparation;
  // camera/pose updates do not revisit instance arrays. Keep ordinary forward
  // rendering outside this qualified deferred/visibility path.
  bool cameraOcclusionActive = p.cameraOcclusion && !p.cameraOcclusionDisabled &&
      s.cameraWorkActive && !depthOnly && (deferredDiffuse || surfaceResolve);
  const char* cameraOcclusionDecision = p.cameraOcclusionDisabled ? "allocation"
      : cameraOcclusionActive ? "forced" : "inactive";
  // Prospective regional sources are excluded from seed before selection.
  // Final statuses suppress successful replacements; any later failure may
  // restore an original that never supplied current-frame seed depth.
  if (cameraOcclusionActive && p.automaticCameraOcclusion) {
    const auto decision = detail::cameraOcclusionAdmission(
        p.cameraWork->workEstimate(slot), p.width, p.height, uint32_t(p.samples));
    cameraOcclusionDecision = detail::cameraOcclusionAdmissionName(decision);
    cameraOcclusionActive = decision == detail::CameraOcclusionAdmission::Admit;
  }
  if (cameraOcclusionActive && materials && !materials->programs->cameraDepthSupported) {
    if (!p.automaticCameraOcclusion)
      throw std::runtime_error("Camera occlusion requires material coverage depth programs");
    cameraOcclusionActive = false;
    cameraOcclusionDecision = "material-depth";
  }
  if (cameraOcclusionActive) {
    const auto disableOptionalTargets = [&] {
      // A failed optional allocation must not release images still referenced
      // by an earlier slot. Keep layouts alive for CameraWork's pipelines.
      p.waitViewSlots();
      p.cameraOcclusion->releaseTargets();
      p.cameraOcclusionDisabled = true;
      cameraOcclusionActive = false;
      cameraOcclusionDecision = "allocation";
    };
    try {
      p.cameraOcclusion->prepare(slot,p.width,p.height);
      if (materials) {
        auto& programs = *materials->programs;
        if (!programs.cameraDepthReady) {
          for (auto& program : programs.classes)
            if (!program.depth)
              p.createPipelines(true,false,false,false,p.samples,false,false,false,0,true,&program);
          programs.cameraDepthReady = true;
        }
      } else {
        const auto& depthPipelines =
            scenePipelines.depthPipelines[p.samples == VK_SAMPLE_COUNT_4_BIT];
        if (!depthPipelines.opaque)
          p.createPipelines(scenePipelines, false, false, false, false, p.samples);
        if (hasOpacity && !depthPipelines.opacity)
          p.createPipelines(scenePipelines, true, false, false, false, p.samples);
      }
    } catch (const detail::CameraOcclusion::Unavailable&) {
      if (!p.automaticCameraOcclusion) throw;
      disableOptionalTargets();
    } catch (const VulkanError& error) {
      if (!p.automaticCameraOcclusion ||
          (error.result != VK_ERROR_OUT_OF_HOST_MEMORY &&
           error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
           error.result != VK_ERROR_FORMAT_NOT_SUPPORTED))
        throw;
      disableOptionalTargets();
    } catch (const std::bad_alloc&) {
      if (!p.automaticCameraOcclusion) throw;
      disableOptionalTargets();
    }
  }
  if (cameraOcclusionActive && s.regionalActive)
    p.regionalScene->prepareOcclusion(slot, p.cameraOcclusion->layout());
  markSubmission("camera-work");
  if (separatedVisibility)
    p.surfaceVisibility->prepare(slot, p.width, p.height);
  p.stageInstances(s, instances);
  markSubmission("instance-upload");
  // changedRanges describes only this slot's most recent upload. A capture
  // skipped on a prior visit must refresh its retained winding/coverage data.
  s.gpuEnvironmentCaptureActive = gpuEnvironmentCapture;
  if (p.captureWork && !(environmentVisibility && refreshEnvironment &&
                         !p.rayVisibilityRequested && gpuEnvironmentCapture))
    p.captureWork->invalidate(slot);
  bool gpuShadowWork = false;
  // Estimate the actual frustum tests in each dirty partition. Scanning static
  // flags for a tiny mover is cheaper than dispatching the full resident set.
  // Admit GPU compaction for substantial cold/opacity or moving work, while
  // keeping small updates and unused Diffuse resources cheap. Generated
  // material programs retain their prepared capture path; automatic creation
  // here only serves the ordinary instance-material pipeline.
  constexpr uint64_t minimumShadowWork = 8192;
  const uint64_t movingCasters = p.shadowScene.dynamicCasterCount;
  const uint64_t staticCasters = p.shadowScene.casters.size() - movingCasters;
  const uint64_t shadowWork = staticCasters * dirtyStaticViews.size() +
                              movingCasters * dirtyShadowViews.size();
  const bool admitted =
      !p.automaticShadowWork || (!materials && shadowWork >= minimumShadowWork);
  // A frame below the admission threshold (cached sun maps: nothing or only a
  // slot copy to redo) still prepares an existing GPU slot, to keep it
  // current with this frame's instance changes, then draws on the ordinary
  // path as before. Invalidating it made the next admitted frame rescan
  // every instance (4 ms of CPU on Moore Lane after H42; H48).
  const bool keepCurrent = p.shadowWork && p.automaticShadowWork && !materials &&
                           !admitted;
  const bool useGpuShadowWork = p.gpuShadowRequested && (admitted || keepCurrent);
  if (useGpuShadowWork && !p.shadowWork && !depthOnly && shadows.count) {
    try {
      if (p.pipelineCache)
        p.pipelineCache->markDirty();
      p.shadowWork = std::make_unique<detail::CaptureWork>(
          p.physical, p.device, p.textureLayout, p.splitVertices,
          detail::CaptureWork::Mode::ShadowAtlas, false,
          p.pipelineCache ? p.pipelineCache->handle() : VK_NULL_HANDLE);
    } catch (const std::bad_alloc &) {
      // Optional resources must not turn a renderable scene into an error or
      // retry a failing allocation every frame. Ordinary atlas work remains.
      p.gpuShadowRequested = false;
    }
  }
  if (p.shadowWork) {
    if (useGpuShadowWork && !depthOnly && shadows.count) {
      // Encode conservative dirty-view masks. GPU culling uses the ordinary
      // instance table and retained Draw bounds; no visibility readback.
      std::array<VkRect2D, detail::shadowViewLimit> masks{};
      for (auto view : dirtyStaticViews)
        masks[view].extent.width = 1;
      for (auto view : dirtyShadowViews)
        masks[view].extent.height = 1;
      try {
        // Casters narrower than detail::shadowMinimumCasterTexels() texels of a view's tile are
        // skipped (capture_cull.comp).
        const auto minimumCasterTexels = float(detail::shadowMinimumCasterTexels());
        const std::array<float, 4> shadowOrigin{
            0, 0, 0, minimumCasterTexels / float(std::max<uint32_t>(shadows.tileSize, 1))};
        // The substituted default draw follows geometry counts, not an owner.
        p.shadowWork->hintInputs(request.draws.empty() ? nullptr : request.drawsIdentity,
                                 p.shadowScene.revision);
        gpuShadowWork = p.shadowWork->prepare(
            slot, draws, instances, s.instanceUpdates.changedRanges(),
            p.shadowScene.dynamicInstances, s.instances.handle,
            std::span(shadows.matrices.data(), shadows.count), shadowOrigin,
            std::span(masks.data(), shadows.count), 0,
            snapshot ? std::span<const uint8_t>(snapshot->blending)
                     : std::span<const uint8_t>{}, commonMaterials);
        if (keepCurrent)
          gpuShadowWork = false; // Current; this frame draws as before.
        if (gpuShadowWork && p.gpuShadowDependenciesRequested) {
          std::array<uint8_t, detail::shadowViewLimit> force{};
          for (uint32_t view = 0; view < shadows.count; ++view)
            force[view] = !s.lightAtlasInitialized ||
                          s.lightAtlasTileSize != shadows.tileSize ||
                          view >= s.shadowViewCount ||
                          s.shadowMatrices[view] != shadows.matrices[view] ||
                          s.shadowDepth[view] != shadows.depth[view] ||
                          s.shadowWorkStaticEpochs[view] !=
                              p.shadowViews.staticEpochs[view];
          p.shadowWork->prepareDependencies(
              slot, std::span(force.data(), shadows.count),
              p.staticShadowAtlas.view, p.depthSampler);
        }
      } catch (const std::bad_alloc &) {
        // Temporary work storage is optional; retain the ordinary atlas path.
        gpuShadowWork = false;
        p.shadowWork->invalidate(slot);
      }
    } else
      p.shadowWork->invalidate(slot);
  }
  markSubmission("shadow-work");
  // A static image replaced on consecutive frames (e.g. cascades whose depth
  // range follows moving scene bounds) is overwritten before another frame
  // can reuse it. Compose such a view in this slot from cleared depth with
  // every caster: the same depth min/max as refreshing the static tile,
  // copying it, and adding dynamic casters, minus the static refresh and the
  // full-tile copy. The shared static image is deferred until a static pass
  // redraws it. The CPU caster path only; GPU work keeps its own partitions.
  std::vector<uint32_t> composedShadowViews;
  if (!depthOnly && !gpuShadowWork && p.staticShadowInitialized &&
      !dirtyStaticViews.empty() && !dirtyShadowViews.empty()) {
    std::array<bool, detail::shadowViewLimit> slotDirty{};
    for (auto view : dirtyShadowViews)
      slotDirty[view] = true;
    size_t kept = 0;
    for (auto view : dirtyStaticViews) {
      if (slotDirty[view] && p.shadowViews.staticStreak[view] >= 2)
        composedShadowViews.push_back(view);
      else
        dirtyStaticViews[kept++] = view;
    }
    dirtyStaticViews.resize(kept);
  }
  // displayControl.y: the frame serial's low bits, seeding per-frame sample patterns (mesh.frag). Only the
  // uploaded block carries it; cached state compares the request's lighting.
  frameLighting.lighting.displayControl[1] = float(uint32_t(p.serial) & 0xffffu);
  // displayControl.z: the environment plane's index + 1 when this frame traces it, for glossy
  // shading (mesh.frag environmentRayVisibility); 0 keeps the environment field.
  frameLighting.lighting.displayControl[2] =
      environmentPlane && p.areaRaysTraced ? float(visibilityCount) : 0.f;
  std::memcpy(s.lighting.mapped, &frameLighting, sizeof(frameLighting));
  if (environmentVisibility) {
    Impl::FieldUpload upload{};
    upload.parameters = fieldParameters;
    for (unsigned view = 0; view < upload.regions.size(); ++view) {
      if (selectiveEnvironment) {
        const auto &r = environmentRegions[view];
        upload.regions[view] = {uint32_t(r.offset.x), uint32_t(r.offset.y),
                                uint32_t(r.offset.x) + r.extent.width,
                                uint32_t(r.offset.y) + r.extent.height};
      } else if (refreshEnvironment)
        upload.regions[view] = {0, 0, uint32_t(fieldParameters.clips[2]),
                                uint32_t(fieldParameters.clips[2])};
    }
    std::memcpy(s.environmentParameters.mapped, &upload, sizeof(upload));
  }
  markSubmission("environment-upload");
  if (rayActive || skyActive) {
    if (p.softwareScene && softwareSceneActive)
      p.softwareScene->prepare(
          slot, p.vertices.handle, p.indices.handle, s.instances.handle,
          p.vertexCount, p.indexCount, p.splitVertices, draws,
          uint32_t(instances.size()), rayOrigin,
          commonMaterials ? std::span<const uint32_t>(snapshot->classes)
                          : std::span<const uint32_t>{},
          commonMaterials ? std::span<const uint8_t>(snapshot->blending)
                          : std::span<const uint8_t>{});
    else if (!p.softwareScene)
      p.rayScene->prepare(slot, p.vertices.handle, p.indices.handle,
                          p.vertexCount, p.indexCount, p.splitVertices, draws,
                          instances, rayOrigin);
    // GI connection rays (OVR_GI_RAY_QUERY): the hardware traversal scene
    // beside the software one, same origin and object flags.
    if (p.softwareScene && p.rayScene && p.rayScene->giTraversal())
      p.rayScene->prepare(slot, p.vertices.handle, p.indices.handle,
                          p.vertexCount, p.indexCount, p.splitVertices, draws,
                          instances, rayOrigin,
                          commonMaterials ? std::span<const uint32_t>(snapshot->classes)
                                          : std::span<const uint32_t>{},
                          commonMaterials ? std::span<const uint8_t>(snapshot->blending)
                                          : std::span<const uint8_t>{},
                          commonMaterials ? std::span<const uint8_t>(snapshot->coverage)
                                          : std::span<const uint8_t>{});
    // Hardware area-shadow rays beside scene-probe GI: the material-table
    // ray scene, as when it is the only scene.
    if (p.softwareScene && p.rayScene && p.areaRaysBesideGi() && areaRayWork)
      p.rayScene->prepare(slot, p.vertices.handle, p.indices.handle, p.vertexCount, p.indexCount,
                          p.splitVertices, draws, instances, rayOrigin);
  }
  markSubmission("ray-scene");
  if (areaVisibilityActive) {
    if (request.resetHistory)
      p.areaVisibility->invalidate();
    p.areaVisibility->prepare(
        slot, p.softwareScene->objectCount(slot), uint32_t(instances.size()),
        uint32_t(shadows.lights.size()),
        p.softwareScene->membershipGeneration(), request.areaShadowUpdateBudget,
        request.areaShadowVisibilityUncertainty);
  }
  if (environmentVisibility)
    p.prepareEnvironmentCaptureChanges(slot);
  else {
    p.environmentCaptureChanges.active[slot] = false;
    p.environmentCaptureChanges.candidate = false;
  }
  const bool temporalVisibility = queuedVisibility && p.surfaceHistoryRequested;
  const bool reuseVisibility =
      queuedVisibility && p.surfaceResultReuseRequested;
  const bool visibilityHistory = temporalVisibility || reuseVisibility;
  // An unmoved receiver can acquire a different shadow when a caster or the
  // field's capture coordinates change. Surface correspondence alone cannot
  // certify that visibility: use fresh full-budget sampling for this frame.
  const bool historyValid =
      !request.resetHistory &&
      p.surfaceHistoryAppearanceRevision == p.shadowScene.appearanceRevision &&
      ((temporalVisibility && !refreshEnvironment &&
        p.surfaceHistory->compatible(lighting)) ||
       (reuseVisibility && p.environmentCaptureChanges.initialized &&
        p.surfaceHistory->stationary(lighting, matrix) &&
        std::memcmp(&fieldParameters, &p.environmentField.prepared,
                    sizeof(fieldParameters)) == 0));
  const unsigned previousHistorySlot =
      historyValid ? unsigned(p.surfaceHistory->previous()) : slot;
  std::array<VkImageView, 4> previousCoarse{};
  if (reuseVisibility)
    for (unsigned i = 0; i < 4; ++i)
      previousCoarse[i] =
          historyValid ? p.surfaceVisibility->view(previousHistorySlot, i)
                       : p.textureResources->images.front()->image.view;
  if (visibilityHistory)
    p.surfaceHistory->prepare(
        slot, previousHistorySlot, p.width, p.height,
        p.surfaceVisibility->resolved(previousHistorySlot),
        p.surfaceVisibility->materials(previousHistorySlot),
        p.surfaceBuffer->view(previousHistorySlot), s.depth.view,
        p.slots[previousHistorySlot].depth.view, historyValid,
        uint32_t(p.serial), p.surfaceHistorySamples, previousCoarse,
        reuseVisibility ? p.environmentCaptureChanges.counts[slot].handle
                        : VK_NULL_HANDLE);
  markSubmission("visibility-history");
  check(vkResetCommandBuffer(s.cmd, 0));
  VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  if (outlinesActive)
    p.prepareOutlines(s, capture, captureGpu);
  const bool fullResolutionLines =
      p.spatialResolve && (capture || captureGpu) &&
      (debugLinesActive || wireframeActive || meshEdgesActive);
  if (fullResolutionLines) {
    if (!p.spatialLineResolve)
      p.spatialLineResolve = std::make_unique<detail::SpatialResolve>(
          p.physical, p.device, frameCount, true);
    if (!s.lineColor.handle) {
      Image target;
      try {
        p.image(target, VK_FORMAT_R8G8B8A8_UNORM,
                VK_IMAGE_USAGE_STORAGE_BIT |
                    VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                    VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                VK_IMAGE_ASPECT_COLOR_BIT, p.outputWidth, p.outputHeight);
      } catch (...) {
        p.destroy(target);
        throw;
      }
      s.lineColor = target;
    }
  }
  if (debugLinesActive)
    p.prepareDebugLines(s, request.debugLines);
  s.wireframeWorkActive =
      wireframeActive && p.cameraWork &&
      p.indexCount <= uint32_t(INT32_MAX) / 6 &&
      std::all_of(draws.begin(), draws.end(),
                  [](const Draw &draw) { return draw.firstIndex % 3 == 0; }) &&
      (!std::getenv("OVR_GPU_WIREFRAME") ||
       std::strcmp(std::getenv("OVR_GPU_WIREFRAME"), "0") != 0);
  if (s.wireframeWorkActive) {
    if (!p.wireframeWork)
      p.wireframeWork = std::make_unique<detail::CameraWork>(
          p.physical, p.device, p.textureLayout, p.profileCull, false,
          detail::CameraWork::Mode::Wireframe);
    s.wireframeWorkActive =
        p.wireframeWork->supportsWireframe(draws, instances.size());
    if (s.wireframeWorkActive)
      p.wireframeWork->prepare(slot, draws, instances, s.instances.handle);
  }
  if (wireframeActive)
    p.prepareWireframe(s, instances.size());
  s.meshEdgeWorkActive = false;
  s.edgeCompactPending = false;
  if (meshEdgesActive)
    p.prepareMeshEdges(s, request.meshEdges, instances, slot);
  const bool gpuShadowDependencies =
      gpuShadowWork && p.gpuShadowDependenciesRequested;
  markSubmission("lighting-and-debug");
  Impl::FrameRecording recording{
      .p = p,
      .s = s,
      .request = request,
      .lighting = lighting,
      .matrix = matrix,
      .hdrInverseCamera = hdrInverseCamera,
      .materials = materials,
      .scenePipelines = scenePipelines,
      .textureSet = commonMaterials ? snapshot->set : p.textureSet,
      .instances = instances,
      .draws = draws,
      .opaqueDraws = opaqueDraws,
      .shadowDraws = shadowDraws,
      .clusters = clusters,
      .shadows = shadows,
      .fieldParameters = fieldParameters,
      .environmentRegions = environmentRegions,
      .dirtyShadowViews = dirtyShadowViews,
      .dirtyStaticViews = dirtyStaticViews,
      .composedShadowViews = composedShadowViews,
      .visibilityRanges = visibilityRanges,
      .rayOrigin = rayOrigin,
      .rayEye = rayEye,
      .freshAreaPlanes = freshAreaPlanes,
      .scenePipeline = scenePipeline,
      .sceneOpacityPipeline = sceneOpacityPipeline,
      .sceneTransparentPipeline =
          previewTransparent ? scenePipelines.transparentPreviewPipeline : sceneTransparentPipeline,
      .fullSurfacePipeline = fullSurfacePipeline,
      .motionBytes = motionBytes,
      .bi = bi,
      .depthOnly = depthOnly,
      .capture = capture,
      .captureDepth = captureDepth,
      .captureGpu = captureGpu,
      .rasterLit = rasterLit,
      .rasterSurface = rasterSurface,
      .deferredDiffuse = deferredDiffuse,
      .cameraOcclusionActive = cameraOcclusionActive,
      .wireframeActive = wireframeActive,
      .meshEdgesActive = meshEdgesActive,
      .debugLinesActive = debugLinesActive,
      .outlinesActive = outlinesActive,
      .hasOpacity = hasOpacity,
      .gpuCamera = gpuCamera,
      .environmentVisibility = environmentVisibility,
      .aoEnabled = aoEnabled,
      .identityAo = identityAo,
      .refreshEnvironment = refreshEnvironment,
      .refreshEnvironmentProbes = refreshEnvironmentProbes,
      .fullEnvironmentProbes = fullEnvironmentProbes,
      .selectiveEnvironment = selectiveEnvironment,
      .softwareDepthActive = softwareDepthActive,
      .visibilityPass = visibilityPass,
      .environmentImportance = environmentImportance,
      .surfaceResolve = surfaceResolve,
      .skyActive = skyActive,
      .areaVisibilityActive = areaVisibilityActive,
      .previewSurface = previewSurface,
      .separatedVisibility = separatedVisibility,
      .queuedVisibility = queuedVisibility,
      .colorDepthPrepass = colorDepthPrepass,
      .linearColorActive = linearColorActive,
      .hdrDisplayActive = hdrDisplayActive,
      .reflectionsActive = reflectionsActive,
      .rebuildClusters = rebuildClusters,
      .rebuildReceivers = rebuildReceivers,
      .rebuildVisibility = rebuildVisibility,
      .diffuseActive = diffuseActive,
      .rayActive = rayActive,
      .softwareSceneActive = softwareSceneActive,
      .areaRayWork = areaRayWork,
      .shadowEnabled = shadowEnabled,
      .gpuShadowWork = gpuShadowWork,
      .temporalVisibility = temporalVisibility,
      .visibilityHistory = visibilityHistory,
      .historyValid = historyValid,
      .fullResolutionLines = fullResolutionLines,
      .gpuShadowDependencies = gpuShadowDependencies,
      .visibilityCount = visibilityCount,
      .activeRectangles = activeRectangles,
      .materialVariant = materialVariant,
      .surfaceVariant = surfaceVariant,
      .slot = slot,
      .shadowReuseBase = shadowReuseBase,
      .shadowTileCount = shadowTileCount,
      .shadowTileQueueBase = shadowTileQueueBase,
      .shadowSize = shadowSize,
      .previousHistorySlot = previousHistorySlot,
      .visibilityPixels = visibilityPixels,
      .visibilityStorage = visibilityStorage,
      .clusterCount = clusterCount,
      .previousCameraVisibility = previousCameraVisibility,
  };
  recording.begin();
  p.recordInstanceUploads(s);
  if (p.regionalScene)
    p.regionalScene->recordUploads(s.cmd, slot);
  if (s.cameraWorkActive)
    p.cameraWork->recordUploads(s.cmd, slot, p.indices.handle);
  recording.stampPass(72);
  markSubmission("begin");
  recording.recordEnvironmentAndClusters();
  markSubmission("environment-and-clusters");
  if(s.coverage) {
    recording.labelPass("Aggregate diffuse preparation and source ownership");
    s.coverage->record(s.cmd,slot,{input.viewProjection,lighting.eye,float(p.width),float(p.height),48},
      p.timestampsPerFrame==Impl::profileTimestampCount?p.queries:VK_NULL_HANDLE,recording.queryBase+59);
  } else for(uint32_t i=59;i<72;++i)recording.stampPass(i);
  recording.recordShadows();
  recording.recordDiffuseUpdate();
  markSubmission("shadows");
  recording.recordCameraVisibility();
  markSubmission("camera-visibility");
  recording.recordReceivers();
  markSubmission("receivers");
  recording.recordAo();
  markSubmission("ao");
  recording.recordColor();
  if (recording.domeUnder()) {
    // Dome under the finished color pass (dome_background.frag): Fast
    // Diffuse and scenes without the Lit surface resolve.
    p.barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    if (p.lights.cameraEmitters)
      p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    p.domeBackground->record(s.cmd, s.lightingSet, recording.textureSet,
                             s.color.view, s.depth.view, p.width, p.height,
                             matrix.data(),
                             p.lights.cameraEmitters ? uint32_t(p.lights.records.size()) : 0u,
                             recording.domeVisible());
  }
  recording.stampPass(74);
  markSubmission("color");
  // Fit the next frames' sun cascades to what the camera sees.
  // GI fits its probe grid to it too (DiffuseIrradianceField::focus).
  if ((authoredShadows || diffuseActive) && p.visibleDepthEnabled() && !s.regionalActive)
    p.recordVisibleDepth(s, forwardCameraInverse, clusters);
  recording.stampPass(75);
  // Edge-aware anti-aliasing of the final colour (edge_aa.cpp, H36).
  if (!depthOnly && p.edgeAaEnabled() && !s.regionalActive)
    p.recordEdgeAa(s);
  recording.stampPass(76);
  recording.recordOutput();
  markSubmission("output");
  if (p.rasterQueries && !p.profileRasterPasses)
    vkCmdEndQuery(s.cmd, p.rasterQueries, slot);
  if (surfaceResolve && p.surfaceGroupProfile)
    p.surfaceGroupProfile->record(s.cmd, slot, p.serial + 1);
  if (s.regionalActive)
    p.regionalScene->recordPrototypeProfile(s.cmd, slot, p.serial + 1);
  if (s.regionalActive && p.samples == VK_SAMPLE_COUNT_1_BIT) {
    // Observe only finalized work, after all rendering and normal GPU queries.
    // Its own GPU interval is separate; native completion still includes this
    // explicitly requested diagnostic. No geometry or selection is modified.
    p.regionalScene->recordTriangleProfile(s.cmd, slot,
        {matrix, float(p.width), float(p.height), 1.f}, p.serial + 1);
    p.regionalScene->recordTinyRaster(s.cmd, slot,
        {matrix, float(p.width), float(p.height), 1.f}, p.serial + 1);
  }
  if (surfaceResolve && s.panelAudit) {
    VkMemoryBarrier2 audit{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    audit.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    audit.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
    audit.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    audit.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
    VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dependency.memoryBarrierCount = 1;
    dependency.pMemoryBarriers = &audit;
    vkCmdPipelineBarrier2(s.cmd, &dependency);
  }
  check(vkEndCommandBuffer(s.cmd));
  check(vkResetFences(p.device, 1, &s.fence));
  VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  si.commandBufferCount = 1;
  si.pCommandBuffers = &s.cmd;
  const uint64_t completedValue = p.serial + 1;
  VkTimelineSemaphoreSubmitInfo timeline{
      VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO};
  if (p.completionTimeline) {
    timeline.signalSemaphoreValueCount = 1;
    timeline.pSignalSemaphoreValues = &completedValue;
    si.pNext = &timeline;
    si.signalSemaphoreCount = 1;
    si.pSignalSemaphores = &p.completionTimeline;
  }
  markSubmission("end");
  VkResult status = p.submitQueue(si, s.fence);
  if (status == VK_SUCCESS) {
    s.instanceUpload.submitted();
    if (s.factorPrepared)
      p.instanceFactorUploads->submitted(slot);
    if (s.packedPrepared)
      p.packedInstanceUploads->submitted(slot);
    if (s.packedPrepared)
      s.packedCompletion=p.packedInstanceUploads->completion(slot);
    factorSubmission.submitted = true;
  }
  markSubmission("queue-submit");
  submission.reset();
  if (status == VK_SUCCESS && deferredDiffuse)
    p.deferredDiffuse->submitted();
  if (status == VK_SUCCESS && snapshot)
    snapshot->storage->submitted();
  if (status == VK_SUCCESS && s.edgeCompactPending)
    s.edgeCompactValid = true;
  wall.mark("record-and-submit");
  if (status == VK_SUCCESS && (rayActive || skyActive)) {
    if (p.softwareScene) {
      if (softwareSceneActive) p.softwareScene->submitted(slot);
    } else
      p.rayScene->submitted(slot);
    if (p.softwareScene && p.rayScene &&
        (p.rayScene->giTraversal() || (p.areaRaysBesideGi() && areaRayWork)))
      p.rayScene->submitted(slot);
  }
  if (status == VK_SUCCESS && areaVisibilityActive)
    p.areaVisibility->submitted();
  if (status == VK_SUCCESS && diffuseActive) {
    if (p.diffuseReceivers)
      p.diffuseReceivers->submitted();
    p.diffuseIrradiance->submitted();
    p.diffuseSceneRevision = p.shadowScene.revision;
    p.diffuseLights.submitted(p.lightRevision, lighting);
    p.diffuseRecordSlot = slot;
    p.diffuseRecordSerial = p.serial + 1;
  }
  if (status == VK_SUCCESS && p.environmentCaptureChanges.candidate)
    p.environmentCaptureChanges.initialized = true;
  if (status == VK_SUCCESS && refreshEnvironment) {
    // Readiness means ordered on our single queue, not synchronously finished.
    p.environmentField.prepared = fieldParameters;
    p.environmentField.revision = p.shadowScene.revision;
    p.environmentField.initialized = true;
    p.environmentField.captureAffine = environmentAffine;
    p.environmentField.depth.ready = true;
    if (p.environmentMoments)
      p.environmentMoments->submitted();
    if (p.environmentField.staticUpdated) {
      p.environmentField.staticDepth.ready = true;
      p.environmentField.staticRevision = p.shadowScene.staticRevision;
      p.environmentField.staticPrepared = fieldParameters;
    }
  }
  if (status == VK_SUCCESS && environmentVisibility &&
      p.environmentField.samplingActive) {
    p.environmentField.samplingReady = true;
    p.environmentField.samplingSources = p.environmentField.requestedSources;
    if (p.environmentField.sourceRebuild) {
      p.environmentField.sourceReady = true;
      p.environmentField.sourceDepth.ready = true;
      p.environmentField.sourceRevision = p.shadowScene.revision;
      p.environmentField.sourceRotation = lighting.environmentRotation;
      if (p.environmentField.sourceStaticUpdated) {
        // Shared cache readiness is ordered on this queue, like sourceDepth.
        p.environmentField.sourceStaticDepth.ready = true;
        p.environmentField.sourceStaticRevision = p.shadowScene.staticRevision;
        p.environmentField.sourceStaticPrepared = fieldParameters;
        p.environmentField.sourceStaticSources =
            p.environmentField.requestedSources;
        p.environmentField.sourceStaticRotation = lighting.environmentRotation;
      }
    }
  }
  if (status != VK_SUCCESS) {
    p.failed = true;
    check(status);
  }
  if (p.cameraWork && s.cameraWorkActive)
    p.cameraWork->submitted(slot);
  if(s.coverage)s.coverage->submitted(slot,completedValue);
  coverageGuard.submitted=true;
  s.cameraVisibility = std::move(recording.cameraVisibility);
  if (p.regionalScene)
    p.regionalScene->submitted(slot);
  regionalGuard.scene = nullptr;
  if (p.areaMoments && !depthOnly)
    p.areaMoments->submitted();
  if (diffuseActive && surfaceResolve && p.diffuseVisibility)
    p.diffuseVisibility->submitted(matrix, request.giVisibilityReuse);
  if (refreshEnvironmentProbes)
    p.environmentProbes->submitted(lighting);
  if (p.environmentProbes &&
      p.timestampsPerFrame == Impl::profileTimestampCount)
    std::fprintf(
        stderr, "OVRPROBEGRID serial=%llu updated=%u cells=%u bytes=%llu\n",
        static_cast<unsigned long long>(p.serial + 1),
        unsigned(refreshEnvironmentProbes),
        fieldParameters.probeCounts[0] * fieldParameters.probeCounts[1] *
            fieldParameters.probeCounts[2],
        static_cast<unsigned long long>(p.environmentProbes->bytes()));
  if (p.profileCull || wall.enabled()) {
    VkDeviceSize transferBytes{};
    for (const auto &copy : s.instanceCopies)
      transferBytes += copy.size;
    const auto instanceVersion=instances.version();
    const size_t resolvedWorlds=instances.transformSource()
        ? instances.transformSource()->resolvedWorlds()-resolvedWorldsBefore : 0;
    size_t gpuWorlds = 0;
    if (s.factorPrepared)
      for (auto range : p.instanceFactorUploads->work(slot)) gpuWorlds += range.count;
    if (s.packedPrepared)
      for (auto range : p.packedInstanceUploads->work(slot)) gpuWorlds += range.count;
    const size_t preparedRows = s.packedPrepared ? p.packedInstanceUploads->preparedRows(slot)
        : s.factorPrepared ? p.instanceFactorUploads->preparedPoses(slot) : 0;
    const auto factorBytes = s.packedPrepared ? p.packedInstanceUploads->uploadedBytes(slot)
        : s.factorPrepared ? p.instanceFactorUploads->uploadedBytes(slot) : 0;
    const auto packedStagedBytes=s.packedPrepared ? p.packedInstanceUploads->stagedBytes(slot) : 0;
    const auto packedDirectBytes=s.packedPrepared ? factorBytes-packedStagedBytes : 0;
    const auto factorStats = transformClasses ? p.transformClassState.stats()
        : detail::TransformClassState::Stats{};
    std::fprintf(stderr,
                 "OVRSCENEUPLOAD instances=%zu changed=%zu bytes=%zu "
                 "ranges=%zu device_local=%u retained_revision=%llu transform_revision=%llu "
                 "validated=%zu coverage_classified=%zu camera_coverage_checked=%zu "
                 "staged=%u transfer_bytes=%llu transfer_ranges=%zu "
                 "factor_revision=%llu factor_mapping=%llu cpu_worlds_resolved=%zu "
                 "gpu_worlds_composed=%zu gpu_locals_prepared=%zu factor_transfer_bytes=%llu "
                 "packed_staged_bytes=%llu packed_direct_bytes=%llu "
                 "parent_linear_analyzed=%zu local_linear_analyzed=%zu "
                 "parent_translation_analyzed=%zu local_translation_analyzed=%zu "
                 "factor_classified=%zu factor_analysis_participants=%u packed_gpu=%u "
                 "draw_plan_classified=%zu camera_metadata_scans=%zu packed_metadata_visits=%zu\n",
                 instances.size(), s.instanceUpdates.changedRecords(),
                 s.instanceUpdates.changedBytes(), s.instanceUpdates.ranges(),
                 unsigned(bool(s.instances.memoryFlags &
                               VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)),
                 static_cast<unsigned long long>(instanceVersion.records.revision),
                 static_cast<unsigned long long>(instanceVersion.sourced
                     ? instanceVersion.source.ordinary.revision : instanceVersion.transforms.revision),
                 p.instanceValidation.checkedRecords(),
                 p.instanceValidation.classifiedRecords(),
                 s.cameraWorkActive ? p.cameraWork->coverageChecks(slot) : 0,
                 unsigned(bool(s.instanceStaging.handle)),
                 static_cast<unsigned long long>(transferBytes),
                 s.instanceCopies.size(),
                 static_cast<unsigned long long>(instanceVersion.source.factors.revision),
                 static_cast<unsigned long long>(instanceVersion.source.mapping),resolvedWorlds,
                 gpuWorlds, preparedRows, static_cast<unsigned long long>(factorBytes),
                 static_cast<unsigned long long>(packedStagedBytes),
                 static_cast<unsigned long long>(packedDirectBytes),
                 factorStats.parentsLinearAnalyzed, factorStats.localsLinearAnalyzed,
                 factorStats.parentsTranslationAnalyzed, factorStats.localsTranslationAnalyzed,
                 factorStats.factorClassifications, factorStats.analysisParticipants,
                 unsigned(s.packedPrepared), p.drawPlanState.checkedInstances(),
                 s.cameraWorkActive ? p.cameraWork->metadataScans(slot) : 0,
                 s.packedPrepared ? p.packedInstanceUploads->metadataVisits(slot) : 0);
  }
  if (p.surfaceHistory) {
    if (visibilityHistory) {
      p.surfaceHistory->submitted(slot, lighting, matrix);
      p.surfaceHistoryAppearanceRevision = p.shadowScene.appearanceRevision;
    } else {
      p.surfaceHistory->invalidate();
      p.surfaceHistoryAppearanceRevision = 0;
    }
  }
  if (p.surfaceMotion) {
    if (depthOnly)
      p.motionState.clear();
    else
      p.motionState = p.motionPreparation->candidate(slot);
    if (!depthOnly && p.timestampsPerFrame == Impl::profileTimestampCount) {
      std::fprintf(stderr,
                   "OVRMOTION serial=%llu instances=%zu gpu_transforms=1 "
                   "reset=%u\n",
                   static_cast<unsigned long long>(p.serial + 1),
                   instances.size(),
                   unsigned(request.resetHistory));
    }
  }
  if (rebuildClusters) {
    s.assignedClusters = clusters;
    s.clusterRevision = p.lightRevision;
  } else if (!localLights) {
    s.assignedClusters = {};
    s.clusterRevision = 0;
  }
  if (!depthOnly) {
    if (!dirtyStaticViews.empty())
      p.staticShadowInitialized = true;
    for (auto view : dirtyStaticViews)
      p.staticShadowDeferred[view] = false;
    for (auto view : composedShadowViews)
      p.staticShadowDeferred[view] = true;
    p.staticShadowMatrices = shadows.matrices;
    p.staticShadowDepth = shadows.depth;
    p.staticShadowViewCount = shadows.count;
    p.staticShadowTileSize = shadows.tileSize;
    p.staticShadowRevision = p.shadowScene.staticRevision;
    p.staticShadowEpochs = p.shadowViews.staticEpochs;
    s.lightAtlasInitialized = true;
    if (visibilityPass) {
      p.visibilityTablesInitialized = true;
      p.visibilitySceneRevision = p.shadowScene.revision;
      p.visibilityShadowEpochs = p.shadowViews.epochs;
      p.visibilityLights = std::move(shadows.lights);
      p.visibilityCamera = matrix;
      p.visibilityEye = lighting.eye;
      p.visibilityFilterableEvaluation = request.filterableAreaShadows;
      if (p.profileShadowReuse || p.reuseShadowTiles) {
        // Whole-frame hits preserve the certificate. Dense or uncached gaps
        // invalidate it, while tracking the latest atlas lets a later stable
        // frame seed new dependencies against the correct metadata.
        p.shadowReuseSerial =
            s.shadowReuseRecorded ||
                    (!rebuildVisibility && s.shadowReuseReasons == 0)
                ? p.serial + 1
                : 0;
        p.shadowReuseSlot = slot;
      }
    }
    s.shadowMatrices = shadows.matrices;
    s.shadowDepth = shadows.depth;
    s.shadowViewCount = shadows.count;
    s.lightAtlasTileSize = shadows.tileSize;
    s.shadowSceneRevision = p.shadowScene.revision;
    s.shadowEpochs = p.shadowViews.epochs;
    if (gpuShadowDependencies)
      s.shadowWorkStaticEpochs = p.shadowViews.staticEpochs;
  }
  s.serial = ++p.serial;
  const char *nativeProfile = std::getenv("OVR_PROFILE_NATIVE_PHASES");
  if (p.timestampsPerFrame == Impl::profileTimestampCount ||
      (nativeProfile && std::strcmp(nativeProfile, "1") == 0))
    std::fprintf(stderr,
                 "OVRRENDEREFFECTS serial=%llu mode=%u samples=%u surface-resolve=%u shadow-views=%u "
                 "environment=%u ao=%u visibility=%u adaptive=%u "
                 "software-depth=%u selective-environment=%u "
                 "dirty-environment-pixels=%llu sky=%u deferred-diffuse=%u "
                 "regional-active=%u regional-source-candidates=%zu regional-request-capacity=%u regional-bytes=%zu "
                 "regional-idle=%u regional-coverage-checked=%zu "
                 "regional-metadata-scans=%zu camera-metadata-scans=%zu camera-occlusion=%u camera-occlusion-admission=%s diffuse-opaque-batches=%u diffuse-matrix-pull-batches=%u diffuse-geometry-pull-batches=%u regional-coverage-batches=%u\n",
                 static_cast<unsigned long long>(s.serial),
                 unsigned(request.effects.shading), unsigned(p.samples), unsigned(surfaceResolve), shadows.count,
                 unsigned(environmentVisibility), unsigned(aoEnabled),
                 unsigned(visibilityPass), unsigned(s.adaptiveShadingActive),
                 unsigned(softwareDepthActive), unsigned(selectiveEnvironment),
                 static_cast<unsigned long long>(environmentDirtyPixels),
                 unsigned(skyActive), unsigned(deferredDiffuse),
                 unsigned(s.regionalActive),
                 p.regionalScene ? p.regionalScene->sourceCount() : 0,
                 s.regionalActive ? p.regionalScene->requestCapacity(slot) : 0,
                 p.regionalScene ? p.regionalScene->residentBytes() : 0,
                 unsigned(!p.regionalScene || p.regionalScene->preparationIdle()),
                 p.regionalScene ? p.regionalScene->coverageChecks() : 0,
                 p.regionalScene ? p.regionalScene->metadataScans() : 0,
                 s.cameraWorkActive ? p.cameraWork->metadataScans(slot) : 0,
                 unsigned(s.cameraWorkActive && cameraOcclusionActive), cameraOcclusionDecision,
                 recording.diffuseOpaqueBatches, recording.diffuseMatrixPullBatches,
                 recording.diffuseGeometryPullBatches, recording.regionalCoverageBatches);
  s.capture = capture;
  s.captureDepth = captureDepth;
  s.captureMotion = request.motionReadback;
  s.linearColorActive = linearColorActive;
  if (surfaceResolve && s.panelActive && p.panelBricks)
    s.panelRevision = p.lightRevision;
  s.reflectionsActive = reflectionsActive;
  s.areaVisibilityActive = areaVisibilityActive;
  s.diffuseIrradianceActive = diffuseActive;
  s.diffuseVisibilityActive =
      diffuseActive && surfaceResolve && bool(p.diffuseVisibility);
  s.diffuseResolveActive =
      diffuseActive && surfaceResolve && bool(p.diffuseReceiverResolve);
  s.captureGpu = captureGpu;
  s.externalOwner |= captureGpu && s.gpuColor.externalType != 0;
  if (previewSurface && !p.surfaceWarmup.valid() && !p.surfaceWarmupFailed) {
    p.surfaceWarmupTarget = &fullSurfacePipeline;
    try {
      p.surfaceWarmupStarted = std::chrono::steady_clock::now();
      p.surfaceWarmup = std::async(
          std::launch::async,
          [backend = &p, pipelineSet = &scenePipelines, areaLights,
           shadowLights, visibilityPass, environmentVisibility,
           environmentImportance, skyActive, resolveMode] {
            VkPipeline pipeline{};
            try {
              backend->createPipelines(
                  *pipelineSet, true, areaLights, shadowLights, visibilityPass,
                  {}, environmentVisibility, environmentImportance, false,
                  resolveMode, true, nullptr, 0, false, skyActive, nullptr, false,
                  &pipeline);
              return pipeline;
            } catch (...) {
              if (pipeline)
                vkDestroyPipeline(backend->device, pipeline, nullptr);
              throw;
            }
          });
      if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr, "OVR full surface pipeline scheduled\n");
    } catch (const std::system_error &) {
      p.surfaceWarmupTarget = nullptr;
      p.surfaceWarmupFailed = true;
    }
  }
  if ((request.prepareOpacityPipelines || previewTransparent) && !materials && !depthOnly &&
      (p.transparentDraws.empty() || previewTransparent) && !sceneTransparentPipeline &&
      !p.transparentWarmup.valid() && !p.transparentWarmupFailed) {
    // Background MDL may reveal a blended surface on a later frame. Compile
    // its forward variant while the first opaque frame is already visible.
    // The worker owns a private result; only submit publishes it, so normal
    // frames never race a pipeline handle being written by another thread.
    p.transparentWarmupTarget = &sceneTransparentPipeline;
    std::shared_ptr<std::promise<VkPipeline>> previewReady;
    if(p.hdrSceneColor && request.effects.shading == ShadingMode::Lit &&
       !scenePipelines.transparentPreviewPipeline &&
       !p.transparentPreviewWarmup.valid() && !p.transparentPreviewWarmupFailed) {
      previewReady=std::make_shared<std::promise<VkPipeline>>();
      p.transparentPreviewWarmup=previewReady->get_future();
      p.transparentPreviewWarmupTarget=&scenePipelines.transparentPreviewPipeline;
    }
    try {
      p.transparentWarmupStarted = std::chrono::steady_clock::now();
      p.transparentWarmup = std::async(
          std::launch::async,
          [backend = &p, pipelineSet = &scenePipelines, areaLights,
           shadowLights, environmentVisibility, environmentImportance, previewReady] {
            // Make the cheap path available before compiling the complete
            // shader. This reuses the worker and avoids a publication-time
            // driver compile when material data becomes ready mid-load.
            if(previewReady) {
              VkPipeline preview{};
              try {
                backend->createPipelines(*pipelineSet, true, false, false,
                    false, {}, false, false, false, 0, false, nullptr, 0,
                    false, false, &preview, false, nullptr, true, false, true);
                previewReady->set_value(preview);
              } catch (...) {
                if(preview)
                  vkDestroyPipeline(backend->device, preview, nullptr);
                previewReady->set_exception(std::current_exception());
              }
            }
            VkPipeline pipeline{};
            try {
              backend->createPipelines(
                  *pipelineSet, true, areaLights, shadowLights, false, {},
                  environmentVisibility, environmentImportance, false, 0, false,
                  nullptr, 0, false, false, &pipeline);
              return pipeline;
            } catch (...) {
              if (pipeline)
                vkDestroyPipeline(backend->device, pipeline, nullptr);
              throw;
            }
          });
      if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr, "OVR transparent prewarm scheduled\n");
    } catch (const std::system_error &) {
      p.transparentWarmupTarget = nullptr;
      p.transparentWarmupFailed = true;
    }
  }
  if (surfaceResolve && s.panelAudit) p.readPanelAudit(s);
  return {s.serial, slot,
          previewSurface || previewTransparent || provisionalDiffuse,
          diffuseActive && p.diffuseIrradiance->converging()};
}

} // namespace ovr
