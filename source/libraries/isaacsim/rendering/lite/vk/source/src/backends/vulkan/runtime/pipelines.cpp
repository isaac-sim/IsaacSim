// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../shader_material_variants.h"
#include "pipeline_shaders.h"
#include "renderer_state.h"
#include "surface_receiver_msaa_frag.h"
#include "regional_immutable_mesh_vert.h"
#include "regional_immutable_id_vert.h"
#include "regional_immutable_id_opaque_vert.h"
#include "regional_immutable_id_frag.h"
#include "regional_immutable_id_provoking_vert.h"
#include "regional_immutable_id_provoking_opaque_vert.h"
#include "regional_immutable_id_provoking_frag.h"
#include "regional_immutable_ao_vert.h"
#include "regional_minimal_resolve_display.h"
#include "regional_minimal_resolve_hdr.h"
#include "regional_general_resolve_display.h"
#include "regional_general_resolve_hdr.h"

namespace ovr {

void VulkanBackend::Impl::createMultisampleSurfaceReceiverPipeline() {
  // The authoritative ID samples already carry opacity and draw-class
  // coverage. Reconstruct each distinct winner once, writing its sample mask
  // into the existing multisample shadow-receiver images.
  const VkPushConstantRange push[]{{graphicsPushStages, 0, 80},
                                   {VK_SHADER_STAGE_COMPUTE_BIT, 80, 32}};
  VkPipelineLayoutCreateInfo layoutInfo{
      VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  layoutInfo.setLayoutCount = 5;
  layoutInfo.pSetLayouts = pipelineSetLayouts.data();
  layoutInfo.pushConstantRangeCount = uint32_t(std::size(push));
  layoutInfo.pPushConstantRanges = push;
  check(vkCreatePipelineLayout(device, &layoutInfo, nullptr,
                               &surfaceReceiverLayout));
  VkShaderModule modules[2]{};
  try {
    const std::span<const uint32_t> code[]{material_resolve_vert_spv,
                                          surface_receiver_msaa_frag_spv};
    VkPipelineShaderStageCreateInfo stages[2]{};
    for (unsigned i = 0; i != 2; ++i) {
      VkShaderModuleCreateInfo module{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      module.codeSize = code[i].size_bytes();
      module.pCode = code[i].data();
      check(vkCreateShaderModule(device, &module, nullptr, &modules[i]));
      stages[i] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage = i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module = modules[i];
      stages[i].pName = "main";
    }
    VkPipelineVertexInputStateCreateInfo vertex{
        VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo assembly{
        VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{
        VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{
        VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo multisample{
        VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    multisample.rasterizationSamples = VK_SAMPLE_COUNT_4_BIT;
    VkPipelineDepthStencilStateCreateInfo depth{
        VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    VkPipelineColorBlendAttachmentState attachments[2]{};
    for (auto &attachment : attachments)
      attachment.colorWriteMask = 0xf;
    VkPipelineColorBlendStateCreateInfo blend{
        VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 2;
    blend.pAttachments = attachments;
    const VkDynamicState dynamicStates[]{VK_DYNAMIC_STATE_VIEWPORT,
                                         VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{
        VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = uint32_t(std::size(dynamicStates));
    dynamic.pDynamicStates = dynamicStates;
    const VkFormat formats[]{VK_FORMAT_R32G32B32A32_SFLOAT,
                              VK_FORMAT_R32G32B32A32_SFLOAT};
    VkPipelineRenderingCreateInfo rendering{
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount = 2;
    rendering.pColorAttachmentFormats = formats;
    VkGraphicsPipelineCreateInfo pipeline{
        VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    pipeline.pNext = &rendering;
    pipeline.stageCount = 2;
    pipeline.pStages = stages;
    pipeline.pVertexInputState = &vertex;
    pipeline.pInputAssemblyState = &assembly;
    pipeline.pViewportState = &viewport;
    pipeline.pRasterizationState = &raster;
    pipeline.pMultisampleState = &multisample;
    pipeline.pDepthStencilState = &depth;
    pipeline.pColorBlendState = &blend;
    pipeline.pDynamicState = &dynamic;
    pipeline.layout = surfaceReceiverLayout;
    if (pipelineStatistics)
      pipeline.flags |= VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
    if (pipelineCache) pipelineCache->markDirty();
    check(vkCreateGraphicsPipelines(device,
        pipelineCache ? pipelineCache->handle() : VK_NULL_HANDLE, 1,
        &pipeline, nullptr, &surfaceReceiverPipeline));
  } catch (...) {
    for (auto module : modules)
      if (module) vkDestroyShaderModule(device, module, nullptr);
    throw;
  }
  for (auto module : modules)
    vkDestroyShaderModule(device, module, nullptr);
  if (pipelineStatistics)
    detail::printPipelineStatistics(device, surfaceReceiverPipeline,
                                    "surface-receiver-msaa", false, false, false);
}

auto VulkanBackend::Impl::createVisibilityWorkPipelines(
    SceneMaterialPipelines &target, bool importance) -> void {
  auto &surfaceEvaluatePipelines = target.surfaceEvaluatePipelines;
  auto create = [&](VkPipeline &pipeline, const uint32_t *code, size_t size,
                    const char *role) {
    if (pipeline)
      return;
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    if (target.commonRecords) {
      const auto common = detail::commonMaterialShader({code, size / 4});
      code = common.data();
      size = common.size_bytes();
    }
    info.codeSize = size;
    info.pCode = code;
    VkShaderModule module{};
    check(vkCreateShaderModule(device, &info, nullptr, &module));
    const uint32_t flags[]{1,
                           uint32_t(importance),
                           profileEnvironmentLobes,
                           uint32_t(profileSurfaceVisibility),
                           surfaceVisibilityStride,
                           uint32_t(target.commonRecords)};
    const VkSpecializationMapEntry entries[]{
        {5, 0, 4}, {6, 4, 4}, {8, 8, 4}, {9, 12, 4}, {10, 16, 4}, {73, 20, 4}};
    const VkSpecializationInfo specialization{6, entries, sizeof(flags), flags};
    VkComputePipelineCreateInfo create{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = layout;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    create.stage.module = module;
    create.stage.pName = "main";
    create.stage.pSpecializationInfo = &specialization;
    if (pipelineStatistics)
      create.flags |= VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
    const auto status = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1,
                                                 &create, nullptr, &pipeline);
    vkDestroyShaderModule(device, module, nullptr);
    check(status);
    if (pipelineStatistics)
      detail::printPipelineStatistics(device, pipeline, role, false, false,
                                      false);
  };
  create(surfaceDispatchPipeline, surface_visibility_dispatch_spv,
         sizeof(surface_visibility_dispatch_spv), "surface-work-dispatch");
  if (profileSurfaceVisibility && surfaceMaterialPrepared &&
      !rayVisibilityRequested) {
    create(surfaceEvaluatePipelines[importance],
           surfaceResultReuseRequested
               ? surface_visibility_evaluate_prepared_reuse_profile_spv
               : surface_visibility_evaluate_prepared_profile_spv,
           surfaceResultReuseRequested
               ? sizeof(surface_visibility_evaluate_prepared_reuse_profile_spv)
               : sizeof(surface_visibility_evaluate_prepared_profile_spv),
           "surface-work-evaluate-profile");
    return;
  }
  if (surfaceResultReuseRequested) {
    create(surfaceEvaluatePipelines[importance],
           surface_visibility_evaluate_prepared_reuse_spv,
           sizeof(surface_visibility_evaluate_prepared_reuse_spv),
           "surface-work-evaluate-reuse");
    return;
  }
  if (surfaceHistoryRequested) {
    create(surfaceHistoryPipeline, surface_history_comp_spv,
           sizeof(surface_history_comp_spv), "surface-history");
    create(surfaceEvaluatePipelines[importance],
           surface_visibility_evaluate_prepared_temporal_ray_spv,
           sizeof(surface_visibility_evaluate_prepared_temporal_ray_spv),
           "surface-work-evaluate");
    return;
  }
  if (surfaceMaterialPrepared) {
    create(surfaceEvaluatePipelines[importance],
           rayVisibilityRequested ? surface_visibility_evaluate_prepared_ray_spv
                                  : surface_visibility_evaluate_prepared_spv,
           rayVisibilityRequested
               ? sizeof(surface_visibility_evaluate_prepared_ray_spv)
               : sizeof(surface_visibility_evaluate_prepared_spv),
           "surface-work-evaluate");
    return;
  }
  create(surfaceEvaluatePipelines[importance],
         rayVisibilityRequested ? surface_visibility_evaluate_ray_spv
                                : surface_visibility_evaluate_spv,
         rayVisibilityRequested ? sizeof(surface_visibility_evaluate_ray_spv)
                                : sizeof(surface_visibility_evaluate_spv),
         "surface-work-evaluate");
}

namespace {
template<class Create>
bool prepareOptionalRegional(bool &disabled, Create create) {
  if (disabled) return false;
  try { create(); return true; }
  catch (const VulkanError &error) {
    if (error.result != VK_ERROR_OUT_OF_HOST_MEMORY &&
        error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
        error.result != VK_ERROR_FORMAT_NOT_SUPPORTED) throw;
  } catch (const std::bad_alloc &) {}
  // Existing ordinary pipelines and already submitted snapshots stay intact.
  disabled = true;
  return false;
}
}

bool VulkanBackend::Impl::supportsRegionalPipelines() {
  if (!regionalGeometry || !surfaceBuffer) return false;
  if (!regionalPipelineCapability) {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical, &properties);
    // The complete material layout counts descriptors even when this shader
    // does not read them: nine regional buffers, environment sampling and the
    // optional ordinary diffuse inputs. The environment UBO is also visible.
    const uint32_t storage = 10u + uint32_t(diffuseInstancePullingSupported) +
                             uint32_t(diffuseGeometryPullingSupported);
    const auto &limits = properties.limits;
    regionalPipelineCapability = limits.maxBoundDescriptorSets >= 5 &&
        limits.maxPerStageDescriptorStorageBuffers >= storage &&
        limits.maxPerStageResources >= storage + 1u;
  }
  return *regionalPipelineCapability;
}

bool VulkanBackend::Impl::ensureRegionalMaterialPipeline(
    MaterialClass &material, bool deferred, bool area, bool shadows, bool opacity) {
  if (material.regionalPipelineDisabled || !supportsRegionalPipelines() || !material.standardMeshVertex ||
      (deferred && (samples != VK_SAMPLE_COUNT_1_BIT || material.diffusePrepareFragment.empty())))
    return false;
  // Unknown coverage uses the original fragment. Never specialize away custom
  // opacity merely because the vertex interface is standard.
  opacity = opacity || (deferred && !material.diffusePrepareCanSkipOpacity);
  const auto pipeline = deferred
      ? (opacity ? material.diffusePrepareRegional : material.diffusePrepareOpaqueRegional)
      : material.regionalVariants[unsigned(area) | (unsigned(shadows) << 1)];
  if (pipeline) return true;
  return prepareOptionalRegional(material.regionalPipelineDisabled, [&] {
    createPipelines(opacity, deferred ? false : area, deferred ? false : shadows,
        false, {}, false, false, false, deferred ? 9u : 0u, true, &material,
        0, false, false, nullptr, false, nullptr, false, false, false,
        DiffuseVertexInput::Preferred, true);
  });
}

bool VulkanBackend::Impl::ensureRegionalSurfacePipelines(
    SceneMaterialPipelines &target, bool area) {
  if (target.regionalPipelineDisabled || !supportsRegionalPipelines() || !target.commonRecords ||
      (samples != VK_SAMPLE_COUNT_1_BIT && samples != VK_SAMPLE_COUNT_4_BIT) ||
      directSamples() || directLighting || screenReflectionsRequested)
    return false;
  if (target.surfaceIdRegionalPipelines[0] && target.surfaceIdRegionalPipelines[1] &&
      target.surfaceResolveRegionalPipelines[unsigned(area)]) return true;
  return prepareOptionalRegional(target.regionalPipelineDisabled, [&] {
    for (bool opacity : {false, true})
      if (!target.surfaceIdRegionalPipelines[opacity])
        createPipelines(target, opacity, false, false, false, {}, false, false,
            false, 1, true, nullptr, 0, false, false, nullptr, false, nullptr,
            false, false, false, DiffuseVertexInput::Preferred, true);
    if (!target.surfaceResolveRegionalPipelines[unsigned(area)])
      // The same resolve also shades original fallback draws. Their authored
      // alpha still matters even though the ID pass already established coverage.
      createPipelines(target, true, area, false, false, {}, false, false, false,
          2, true, nullptr, 0, false, false, nullptr, false, nullptr,
          false, false, false, DiffuseVertexInput::Preferred, true);
  });
}

bool VulkanBackend::Impl::ensureRegionalAoPipelines(SceneMaterialPipelines &target) {
  if (target.regionalAoDisabled || !supportsRegionalPipelines()) return false;
  if (target.aoRegionalPrepass && target.aoRegionalOpacityPrepass) return true;
  return prepareOptionalRegional(target.regionalAoDisabled, [&] {
    for (bool opacity : {false, true})
      createPipelines(target, opacity, false, false, false, {}, false, false,
          false, 0, false, nullptr, sharedAoPipelines, true, false, nullptr,
          false, nullptr, false, false, false, DiffuseVertexInput::Preferred, true);
  });
}

bool VulkanBackend::Impl::ensureMaterialAoPipeline(MaterialClass &material, bool regional) {
  if (material.aoVertex.empty() || material.aoFragment.empty()) return false;
  if (regional && (material.regionalPipelineDisabled || !material.standardMeshVertex ||
                   !supportsRegionalPipelines())) return false;
  if (regional ? material.aoRegionalPrepass : material.aoPrepass) return true;
  const auto prepare = [&] {
    createPipelines(true, false, false, false, {}, false, false, false, 0,
        true, &material, sharedAoPipelines, true, false, nullptr, false,
        nullptr, false, false, false, DiffuseVertexInput::Preferred, regional);
  };
  if (regional) return prepareOptionalRegional(material.regionalPipelineDisabled, prepare);
  prepare();
  return true;
}

void VulkanBackend::Impl::createDiffusePreparePipeline(
    MaterialClass &material, bool opacity, DiffuseVertexInput vertexInput) {
  createPipelines(opacity, false, false, false, {}, false, false, false, 9,
                  true, &material, 0, false, false, nullptr, false, nullptr,
                  true, false, false, vertexInput);
}

auto VulkanBackend::Impl::createPipelines(
    bool opacity, bool area, bool shadows, bool cached,
    VkSampleCountFlagBits depthSamples, bool environmentVisibility,
    bool environmentImportance, bool environmentSourceDepth,
    unsigned surfaceMode, bool forwardOpaque, MaterialClass *material,
    unsigned sharedStages, bool sharedOnly, bool sky,
    VkPipeline *transparentTarget, bool previewSurface,
    VkPipeline *surfaceTarget, bool forwardTransparent, bool publicCaptureDepth,
    bool previewForward, DiffuseVertexInput diffuseVertexInput, bool regionalDraw)
    -> void {
  createPipelines(static_cast<SceneMaterialPipelines &>(*this), opacity, area,
                  shadows, cached, depthSamples, environmentVisibility,
                  environmentImportance, environmentSourceDepth, surfaceMode,
                  forwardOpaque, material, sharedStages, sharedOnly, sky,
                  transparentTarget, previewSurface, surfaceTarget,
                  forwardTransparent, publicCaptureDepth, previewForward,
                  diffuseVertexInput, regionalDraw);
}

auto VulkanBackend::Impl::createPipelines(
    SceneMaterialPipelines &target, bool opacity, bool area, bool shadows,
    bool cached, VkSampleCountFlagBits depthSamples, bool environmentVisibility,
    bool environmentImportance, bool environmentSourceDepth,
    unsigned surfaceMode, bool forwardOpaque, MaterialClass *material,
    unsigned sharedStages, bool sharedOnly, bool sky,
    VkPipeline *transparentTarget, bool previewSurface,
    VkPipeline *surfaceTarget, bool forwardTransparent, bool publicCaptureDepth,
    bool previewForward, DiffuseVertexInput diffuseVertexInput, bool regionalDraw)
    -> void {
  const bool identityAo = surfaceMode == SceneMaterialPipelines::surfaceIdAoMode;
  if (identityAo)
    surfaceMode = 1;
  auto &pipeline = target.pipeline;
  auto &opacityPipeline = target.opacityPipeline;
  auto &transparentPipeline = target.transparentPipeline;
  auto &areaPipeline = target.areaPipeline;
  auto &areaOpacityPipeline = target.areaOpacityPipeline;
  auto &areaTransparentPipeline = target.areaTransparentPipeline;
  auto &shadowedPipelines = target.shadowedPipelines;
  auto &environmentPipelines = target.environmentPipelines;
  auto &environmentCachedPipelines = target.environmentCachedPipelines;
  auto &cachedPipelines = target.cachedPipelines;
  auto &directCapturePipelines = target.directCapturePipelines;
  const bool denseResolve = surfaceMode == SceneMaterialPipelines::denseResolveMode;
  if (denseResolve)
    surfaceMode = 2;
  auto &surfaceResolvePipelines = denseResolve ? target.denseResolvePipelines
                                              : target.surfaceResolvePipelines;
  auto &surfaceSkyPipelines = target.surfaceSkyPipelines;
  auto &surfaceClassifyPipelines = target.surfaceClassifyPipelines;
  auto &surfaceVisibilityPipelines = target.surfaceVisibilityPipelines;
  auto &surfaceMaterialPipeline = target.surfaceMaterialPipeline;
  auto &surfacePreviewPipeline = target.surfacePreviewPipeline;
  auto &shadowPipeline = target.shadowPipeline;
  auto &shadowOpacityPipeline = target.shadowOpacityPipeline;
  auto &reverseShadowPipeline = target.reverseShadowPipeline;
  auto &reverseShadowOpacityPipeline = target.reverseShadowOpacityPipeline;
  auto &aoPrepass = target.aoPrepass;
  auto &aoOpacityPrepass = target.aoOpacityPrepass;
  auto &visibilityPrepass = target.visibilityPrepass;
  auto &visibilityOpacityPrepass = target.visibilityOpacityPrepass;
  auto &surfaceIdPipelines = identityAo ? target.surfaceIdAoPipelines
                                        : target.surfaceIdPipelines;
  auto &depthPipelines = target.depthPipelines;
  auto &selectionIdPipelines = target.selectionIdPipelines;
  auto &captureDepthPipelines = target.captureDepthPipelines;
  auto selectMaterialShader = [&](VkShaderModuleCreateInfo &info,
                                  bool forwardBlend = false) {
    if (target.commonRecords) {
      const auto code =
          detail::commonMaterialShader({info.pCode, info.codeSize / 4}, forwardBlend);
      info.pCode = code.data();
      info.codeSize = code.size_bytes();
    }
  };

  const VkPipelineCache computeCache =
      pipelineCache ? pipelineCache->handle() : VK_NULL_HANDLE;
  // Shared and visibility compute pipelines have the same first-use driver
  // compilation cost as graphics variants. Persist them with the backend's
  // device/driver-qualified cache too.
  if (pipelineCache && (sharedStages || cached || transparentTarget))
    pipelineCache->markDirty();
  if (regionalDraw && (depthSamples || cached || environmentVisibility ||
      environmentSourceDepth || sky || transparentTarget || previewSurface ||
      surfaceTarget || publicCaptureDepth || previewForward ||
      (surfaceMode != 0 && surfaceMode != 1 && surfaceMode != 2 && surfaceMode != 9) ||
      (material && !material->standardMeshVertex)))
    throw std::invalid_argument("Unsupported regional material pipeline");
  const bool depthOnly = depthSamples != 0;
  if (diffuseVertexInput != DiffuseVertexInput::Preferred &&
      (surfaceMode != 9 || !material))
    throw std::invalid_argument("Invalid diffuse vertex fallback pipeline request");
  const bool diffusePull = surfaceMode == 9 && material &&
      diffuseVertexInput != DiffuseVertexInput::Attributes &&
      material->diffusePrepareUsesInstancePulling && !regionalDraw;
  const bool diffuseGeometryPull = diffusePull &&
      diffuseVertexInput == DiffuseVertexInput::Preferred &&
      material->diffusePrepareUsesGeometryPulling;
  if (transparentTarget &&
      (!opacity || depthOnly || cached || surfaceMode || forwardOpaque ||
       material || sharedStages || sharedOnly))
    throw std::invalid_argument(
        "Invalid background transparent pipeline request");
  if ((previewSurface || surfaceTarget) &&
      (surfaceMode != 2 || depthOnly || material || transparentTarget ||
       (previewSurface && surfaceTarget)))
    throw std::invalid_argument("Invalid deferred surface pipeline request");
  const bool identityPass = surfaceMode == 1 || surfaceMode == 7;
  if(previewForward && (!transparentTarget || previewSurface || surfaceTarget ||
                        !hdrSceneColor))
    throw std::invalid_argument("Invalid provisional forward pipeline request");
  auto &environment =
      environmentPipelines[unsigned(area) | (unsigned(shadows) << 1) |
                           (unsigned(environmentImportance) << 2)];
  auto &cachedColor = environmentVisibility
                          ? environmentCachedPipelines[environmentImportance]
                          : cachedPipelines;
  const unsigned materialVariant = unsigned(area) | (unsigned(shadows) << 1);
  auto &colorOpaque = material && regionalDraw ? material->regionalVariants[materialVariant]
                      : material ? material->variants[materialVariant].opaque
                      : cached ? cachedColor.opaque
                      : environmentVisibility ? environment.opaque
                      : shadows               ? shadowedPipelines[area].opaque
                                : (area ? areaPipeline : pipeline);
  auto &colorOpacity = material && regionalDraw ? material->regionalVariants[materialVariant]
                       : material ? material->variants[materialVariant].opaque
                       : cached ? cachedColor.opacity
                       : environmentVisibility ? environment.opacity
                       : shadows
                           ? shadowedPipelines[area].opacity
                           : (area ? areaOpacityPipeline : opacityPipeline);
  auto &colorTransparent =
      transparentTarget       ? *transparentTarget
      : material              ? material->variants[materialVariant].transparent
      : environmentVisibility ? environment.transparent
      : shadows               ? shadowedPipelines[area].transparent
                : (area ? areaTransparentPipeline : transparentPipeline);
  VkShaderModule modules[13]{};
  try {
    VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    sm.codeSize = environmentSourceDepth
                      ? sizeof(environment_source_depth_vert_spv)
                  : depthOnly ? sizeof(depth_vert_spv)
                              : sizeof(vert_spv);
    sm.pCode = environmentSourceDepth ? environment_source_depth_vert_spv
               : depthOnly            ? depth_vert_spv
                                      : vert_spv;
    if (surfaceMode && surfaceMode != 9) {
      sm.codeSize = identityPass ? sizeof(surface_id_vert_spv)
                                 : sizeof(material_resolve_vert_spv);
      sm.pCode = identityPass ? surface_id_vert_spv : material_resolve_vert_spv;
    }
    if (diffuseReceivers && !depthOnly && surfaceMode == 0) {
      sm.codeSize = sizeof(diffuse_receiver_vert_spv);
      sm.pCode = diffuse_receiver_vert_spv;
    }
    if (surfaceMode == 1 && cameraWork) {
      sm.codeSize = sizeof(surface_id_gpu_vert_spv);
      sm.pCode = surface_id_gpu_vert_spv;
    }
    if (identityPass && !opacity) {
      sm.codeSize = surfaceMode == 1 && cameraWork
                        ? sizeof(surface_id_gpu_opaque_vert_spv)
                        : sizeof(surface_id_opaque_vert_spv);
      sm.pCode = surfaceMode == 1 && cameraWork ? surface_id_gpu_opaque_vert_spv
                                                : surface_id_opaque_vert_spv;
    }
    if (identityAo) {
      const std::span<const uint32_t> code = cameraWork
          ? (opacity ? std::span<const uint32_t>(surface_id_ao_gpu_vert_spv)
                     : std::span<const uint32_t>(surface_id_ao_gpu_opaque_vert_spv))
          : (opacity ? std::span<const uint32_t>(surface_id_ao_vert_spv)
                     : std::span<const uint32_t>(surface_id_ao_opaque_vert_spv));
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    if (material) {
      const auto &code = depthOnly          ? material->depthVertex
                         : surfaceMode == 7 ? material->selectionVertex
                         : surfaceMode == 8 ? material->shadowVertex
                         : surfaceMode == 1
                             ? (cameraWork ? material->surfaceIdGpuVertex
                                           : material->surfaceIdVertex)
                         : surfaceMode == 2 ? material->surfaceResolveVertex
                         : diffuseGeometryPull ? material->diffusePrepareGeometryVertex
                         : diffusePull ? material->diffusePrepareVertex
                                            : material->vertex;
      sm.codeSize = code.size() * 4;
      sm.pCode = code.data();
    }
    if (regionalDraw && (surfaceMode == 0 || surfaceMode == 9)) {
      sm.pCode = regional_immutable_mesh_vert_spv;
      sm.codeSize = sizeof(regional_immutable_mesh_vert_spv);
    } else if (regionalDraw && surfaceMode == 1) {
      const std::span<const uint32_t> code = regionalProvokingIndices
          ? (opacity ? std::span<const uint32_t>(regional_immutable_id_provoking_vert_spv)
                     : std::span<const uint32_t>(regional_immutable_id_provoking_opaque_vert_spv))
          : (opacity ? std::span<const uint32_t>(regional_immutable_id_vert_spv)
                     : std::span<const uint32_t>(regional_immutable_id_opaque_vert_spv));
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    selectMaterialShader(sm);
    check(vkCreateShaderModule(device, &sm, nullptr, &modules[0]));
    sm.codeSize = cached && samples != VK_SAMPLE_COUNT_1_BIT
                      ? sizeof(frag_msaa_spv)
                      : sizeof(frag_spv);
    sm.pCode =
        cached && samples != VK_SAMPLE_COUNT_1_BIT ? frag_msaa_spv : frag_spv;
    if (rayVisibilityRequested && environmentVisibility) {
      const bool msaa = cached && samples != VK_SAMPLE_COUNT_1_BIT;
      sm.codeSize = msaa ? sizeof(frag_ray_msaa_spv) : sizeof(frag_ray_spv);
      sm.pCode = msaa ? frag_ray_msaa_spv : frag_ray_spv;
    }
    if (depthOnly) {
      sm.codeSize = sizeof(shadow_frag_spv);
      sm.pCode = shadow_frag_spv;
    }
    if (identityPass) {
      sm.codeSize = surfaceMode == 7 ? sizeof(selection_id_frag_spv)
                                     : sizeof(surface_id_frag_spv);
      sm.pCode = surfaceMode == 7 ? selection_id_frag_spv : surface_id_frag_spv;
      if (identityAo) {
        sm.pCode = surface_id_ao_frag_spv;
        sm.codeSize = sizeof(surface_id_ao_frag_spv);
      }
    }
    if (surfaceMode == 2) {
      sm.codeSize = rayVisibilityRequested && environmentVisibility
                        ? sizeof(frag_resolve_ray_spv)
                        : sizeof(frag_resolve_spv);
      sm.pCode = rayVisibilityRequested && environmentVisibility
                     ? frag_resolve_ray_spv
                     : frag_resolve_spv;
    }
    if (environmentProbeRequested && environmentVisibility && !depthOnly &&
        (surfaceMode == 0 || surfaceMode == 2)) {
      if (environmentProbeRadianceRequested) {
        sm.codeSize = surfaceMode == 2
                          ? sizeof(frag_resolve_probes_radiance_spv)
                          : sizeof(frag_probes_radiance_spv);
        sm.pCode = surfaceMode == 2 ? frag_resolve_probes_radiance_spv
                                    : frag_probes_radiance_spv;
      } else {
        sm.codeSize = surfaceMode == 2 ? sizeof(frag_resolve_probes_spv)
                                       : sizeof(frag_probes_spv);
        sm.pCode = surfaceMode == 2 ? frag_resolve_probes_spv : frag_probes_spv;
      }
    }
    if (sky && environmentProbeRequested && environmentVisibility &&
        surfaceMode == 2)
      sm.codeSize = sizeof(frag_resolve_probes_sky_spv),
      sm.pCode = frag_resolve_probes_sky_spv;
    if (surfaceMode == 2 && surfaceVisibility && environmentVisibility) {
      sm.codeSize = rayVisibilityRequested
                        ? sizeof(frag_resolve_visibility_ray_spv)
                        : sizeof(frag_resolve_visibility_spv);
      sm.pCode = rayVisibilityRequested ? frag_resolve_visibility_ray_spv
                                        : frag_resolve_visibility_spv;
    }
    if (surfaceMode == 2 && surfaceVisibilityQueued && environmentVisibility) {
      sm.codeSize = sizeof(frag_resolve_queued_spv);
      sm.pCode = frag_resolve_queued_spv;
    }
    if (surfaceMode == 2 && directSamples()) {
      const bool prepared = surfaceMaterialPrepared && environmentVisibility;
      sm.codeSize = prepared ? sizeof(frag_resolve_queued_prepared_direct_spv)
                             : sizeof(frag_resolve_direct_spv);
      sm.pCode = prepared ? frag_resolve_queued_prepared_direct_spv
                          : frag_resolve_direct_spv;
      if (directRasterSamples) {
        sm.codeSize =
            prepared ? sizeof(frag_resolve_queued_prepared_direct_raster_spv)
                     : sizeof(frag_resolve_direct_raster_spv);
        sm.pCode = prepared ? frag_resolve_queued_prepared_direct_raster_spv
                            : frag_resolve_direct_raster_spv;
      }
    }
    if ((surfaceMode == 2 && directLighting) || surfaceMode == 6) {
      const bool prepared = surfaceMaterialPrepared && environmentVisibility;
      if (surfaceMode == 6) {
        sm.codeSize =
            prepared ? sizeof(frag_resolve_queued_prepared_direct_capture_spv)
                     : sizeof(frag_resolve_direct_capture_spv);
        sm.pCode = prepared ? frag_resolve_queued_prepared_direct_capture_spv
                            : frag_resolve_direct_capture_spv;
        if (directRasterSamples) {
          sm.codeSize =
              prepared
                  ? sizeof(
                        frag_resolve_queued_prepared_direct_raster_capture_spv)
                  : sizeof(frag_resolve_direct_raster_capture_spv);
          sm.pCode =
              prepared ? frag_resolve_queued_prepared_direct_raster_capture_spv
                       : frag_resolve_direct_raster_capture_spv;
        }
      } else {
        sm.codeSize = prepared
                          ? sizeof(frag_resolve_queued_prepared_direct_read_spv)
                          : sizeof(frag_resolve_direct_read_spv);
        sm.pCode = prepared ? frag_resolve_queued_prepared_direct_read_spv
                            : frag_resolve_direct_read_spv;
      }
    }
    if (surfaceMode == 4) {
      sm.codeSize = sizeof(frag_classify_spv);
      sm.pCode = frag_classify_spv;
    }
    if (surfaceMode == 3) {
      sm.codeSize = rayVisibilityRequested
                        ? sizeof(frag_surface_visibility_ray_spv)
                        : sizeof(frag_surface_visibility_spv);
      sm.pCode = rayVisibilityRequested ? frag_surface_visibility_ray_spv
                                        : frag_surface_visibility_spv;
    }
    if (surfaceMaterialPrepared) {
      if (surfaceMode == 2 && environmentVisibility && !directSamples()) {
        sm.codeSize = sizeof(frag_resolve_queued_prepared_spv);
        sm.pCode = frag_resolve_queued_prepared_spv;
      }
      if (surfaceMode == 3) {
        sm.codeSize = rayVisibilityRequested
                          ? sizeof(frag_surface_visibility_prepared_ray_spv)
                          : sizeof(frag_surface_visibility_prepared_spv);
        sm.pCode = rayVisibilityRequested
                       ? frag_surface_visibility_prepared_ray_spv
                       : frag_surface_visibility_prepared_spv;
      }
      if (surfaceMode == 4) {
        sm.codeSize = sizeof(frag_classify_prepared_spv);
        sm.pCode = frag_classify_prepared_spv;
      }
      if (surfaceMode == 5) {
        sm.codeSize = sizeof(frag_material_prepare_spv);
        sm.pCode = frag_material_prepare_spv;
      }
    }
    if (surfaceResultReuseRequested && (surfaceMode == 3 || surfaceMode == 4)) {
      sm.codeSize = surfaceMode == 3
                        ? sizeof(frag_surface_visibility_prepared_reuse_spv)
                        : sizeof(frag_classify_prepared_reuse_spv);
      sm.pCode = surfaceMode == 3 ? frag_surface_visibility_prepared_reuse_spv
                                  : frag_classify_prepared_reuse_spv;
    }
    if (surfaceHistoryRequested && surfaceMode == 3) {
      sm.codeSize = sizeof(frag_surface_visibility_prepared_temporal_ray_spv);
      sm.pCode = frag_surface_visibility_prepared_temporal_ray_spv;
    }
    if (profileSurfaceVisibility && surfaceMaterialPrepared &&
        !rayVisibilityRequested && surfaceMode == 3) {
      sm.codeSize =
          surfaceResultReuseRequested
              ? sizeof(frag_surface_visibility_prepared_reuse_profile_spv)
              : sizeof(frag_surface_visibility_prepared_profile_spv);
      sm.pCode = surfaceResultReuseRequested
                     ? frag_surface_visibility_prepared_reuse_profile_spv
                     : frag_surface_visibility_prepared_profile_spv;
    }
    if (hdrSceneColor && !depthOnly && (surfaceMode == 0 || surfaceMode == 2)) {
      const auto code = detail::hdrColorShader(
          sm.pCode, screenReflectionsRequested && surfaceMode == 2);
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    if (diffuseIrradiance && !depthOnly &&
        (surfaceMode == 0 || surfaceMode == 2)) {
      // Transparent surfaces use forward shading. They must consume this
      // field too: the old diffuse-probe atlas is intentionally unprepared.
      const bool forward = surfaceMode == 0;
      const auto pick = [forward](std::span<const uint32_t> a,
                                  std::span<const uint32_t> b) {
        return forward ? a : b;
      };
      std::span<const uint32_t> code;
      if (environmentProbeRequested && environmentVisibility) {
        if (environmentProbeRadianceRequested)
          code = pick(frag_forward_probes_radiance_gi_hdr_spv,
                      frag_resolve_probes_radiance_gi_hdr_spv);
        else
          code = pick(frag_forward_probes_gi_hdr_spv,
                      frag_resolve_probes_gi_hdr_spv);
      } else
        code = pick(frag_forward_gi_hdr_spv, frag_resolve_gi_hdr_spv);
      if (diffuseIrradianceOptions->connectivity ==
              detail::DiffuseConnectivity::CellCandidates &&
          diffuseIrradiance->profiling()) {
        if (environmentProbeRequested && environmentVisibility)
          code =
              environmentProbeRadianceRequested
                  ? pick(frag_forward_probes_radiance_gi_cells_profile_hdr_spv,
                         frag_resolve_probes_radiance_gi_cells_profile_hdr_spv)
                  : pick(frag_forward_probes_gi_cells_profile_hdr_spv,
                         frag_resolve_probes_gi_cells_profile_hdr_spv);
        else
          code = pick(frag_forward_gi_cells_profile_hdr_spv,
                      frag_resolve_gi_cells_profile_hdr_spv);
      }
      if (diffuseVisibility && !forward) {
        if (environmentProbeRequested && environmentVisibility)
          code = environmentProbeRadianceRequested
                     ? std::span<const uint32_t>(
                           frag_resolve_probes_radiance_gi_mask_hdr_spv)
                     : std::span<const uint32_t>(
                           frag_resolve_probes_gi_mask_hdr_spv);
        else
          code = std::span<const uint32_t>(frag_resolve_gi_mask_hdr_spv);
      }
      if (diffuseReceivers) {
        if (environmentProbeRequested && environmentVisibility) {
          if (environmentProbeRadianceRequested)
            code = pick(frag_forward_probes_radiance_gi_cache_hdr_spv,
                        frag_resolve_probes_radiance_gi_cache_hdr_spv);
          else
            code = pick(frag_forward_probes_gi_cache_hdr_spv,
                        frag_resolve_probes_gi_cache_hdr_spv);
        } else
          code = pick(frag_forward_gi_cache_hdr_spv,
                      frag_resolve_gi_cache_hdr_spv);
        if (pageLookupRequested()) {
          if (environmentProbeRequested && environmentVisibility)
            code =
                environmentProbeRadianceRequested
                    ? pick(frag_forward_probes_radiance_gi_cache_pages_hdr_spv,
                           frag_resolve_probes_radiance_gi_cache_pages_hdr_spv)
                    : pick(frag_forward_probes_gi_cache_pages_hdr_spv,
                           frag_resolve_probes_gi_cache_pages_hdr_spv);
          else
            code = pick(frag_forward_gi_cache_pages_hdr_spv,
                        frag_resolve_gi_cache_pages_hdr_spv);
        }
        if (diffuseReceiverResolve && !forward) {
          if (environmentProbeRequested && environmentVisibility)
            code =
                environmentProbeRadianceRequested
                    ? std::span<const uint32_t>(
                          frag_resolve_probes_radiance_gi_cache_screen_hdr_spv)
                    : std::span<const uint32_t>(
                          frag_resolve_probes_gi_cache_screen_hdr_spv);
          else
            code = frag_resolve_gi_cache_screen_hdr_spv;
        }
      }
      if (screenReflectionsRequested && !forward)
        code = detail::diffuseReflectionShader(code.data());
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    if (areaVisibility && !depthOnly && surfaceMode == 2) {
      const auto code = detail::areaVisibilityShader(sm.pCode);
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    if (areaShadowMoments && !depthOnly &&
        (surfaceMode == 0 || surfaceMode == 2)) {
      // Preserve GI preparation, reflection outputs and other shader flags;
      // only the area-shadow query changes. Forward receivers evaluate their
      // own world position when the opaque visibility table is unavailable.
      const auto code = detail::filterableAreaShadowShader(sm.pCode);
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    if (material) {
      const auto &code = depthOnly          ? material->depthFragment
                         : surfaceMode == 7 ? material->selectionFragment
                         : surfaceMode == 8 ? material->depthFragment
                         : surfaceMode == 1 ? material->surfaceIdFragment
                         : surfaceMode == 2
                             ? (samples == VK_SAMPLE_COUNT_4_BIT
                                    ? (cached
                                           ? material->surfaceResolveMsaaCachedFragment
                                           : material->surfaceResolveMsaaFragment)
                                    : material->surfaceResolveFragment)
                         : surfaceMode == 9 ? material->diffusePrepareFragment
                                            : material->fragment;
      sm.codeSize = code.size() * 4;
      sm.pCode = code.data();
    }
    if (previewSurface) {
      sm.codeSize = sizeof(surface_preview_frag_spv);
      sm.pCode = surface_preview_frag_spv;
    }
    if(previewForward) {
      sm.codeSize=sizeof(forward_preview_frag_spv);
      sm.pCode=forward_preview_frag_spv;
    }
    if (target.minimalShading && !material && !depthOnly &&
        !previewSurface && !previewForward &&
        (surfaceMode == 0 || surfaceMode == 2)) {
      const std::span<const uint32_t> code = surfaceMode == 2
          ? (hdrSceneColor ? std::span<const uint32_t>(minimal_resolve_hdr_spv)
                           : std::span<const uint32_t>(minimal_resolve_display_spv))
          : (hdrSceneColor ? std::span<const uint32_t>(minimal_forward_hdr_spv)
                           : std::span<const uint32_t>(minimal_forward_display_spv));
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    if (regionalDraw && surfaceMode == 1) {
      const std::span<const uint32_t> code = regionalProvokingIndices
          ? std::span<const uint32_t>(regional_immutable_id_provoking_frag_spv)
          : std::span<const uint32_t>(regional_immutable_id_frag_spv);
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    } else if (regionalDraw && surfaceMode == 2) {
      if (material || shadows || directSamples() || directLighting || screenReflectionsRequested)
        throw std::invalid_argument("Unsupported regional surface effects");
      const std::span<const uint32_t> code = target.minimalShading
          ? (hdrSceneColor ? std::span<const uint32_t>(regional_minimal_resolve_hdr_spv)
                           : std::span<const uint32_t>(regional_minimal_resolve_display_spv))
          : (hdrSceneColor ? std::span<const uint32_t>(regional_general_resolve_hdr_spv)
                           : std::span<const uint32_t>(regional_general_resolve_display_spv));
      sm.pCode = code.data();
      sm.codeSize = code.size_bytes();
    }
    selectMaterialShader(sm, hdrSceneColor && opacity && forwardTransparent &&
                             !forwardOpaque && !material && !cached &&
                             !depthOnly && surfaceMode == 0);
    if (surfaceMode == 2 && samples == VK_SAMPLE_COUNT_4_BIT) {
      if (!material) {
        // Select after all material/effect variants: the companion keeps their
        // semantics and only replaces final winner selection/coverage.
        const auto code =
            detail::surfaceMultisampleShader({sm.pCode, sm.codeSize / 4}, cached);
        sm.pCode = code.data();
        sm.codeSize = code.size_bytes();
      }
      if (!sm.pCode || sm.codeSize < 5 * sizeof(uint32_t))
        throw std::runtime_error(
            cached ? "Material has no cached grouped 4x surface resolve program"
                   : "Material has no grouped 4x surface resolve program");
    }
    const auto fragmentLabel =
        detail::materialShaderLabel({sm.pCode, sm.codeSize / 4});
    const auto *ordinaryFragment = sm.pCode;
    if (panelLayout && !material && !target.commonRecords &&
        (surfaceMode == 5 || denseResolve))
      selectPanelShader(sm, fragmentLabel, surfaceMode == 5);
    check(vkCreateShaderModule(device, &sm, nullptr, &modules[1]));
    const auto fragmentBytes = sm.codeSize;
    const bool commonTarget=target.commonRecords;
    VkPipelineShaderStageCreateInfo stages[2]{};
    for (int i = 0; i < 2; ++i) {
      stages[i].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
      stages[i].stage =
          i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module = modules[i];
      stages[i].pName = "main";
    }
    VkVertexInputBindingDescription bindings[] = {
        {0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX},
        {1, detail::instanceTransformStride, VK_VERTEX_INPUT_RATE_INSTANCE},
        {2, 12, VK_VERTEX_INPUT_RATE_VERTEX},
        {3, 20, VK_VERTEX_INPUT_RATE_VERTEX},
        {4, detail::instanceMaterialStride, VK_VERTEX_INPUT_RATE_INSTANCE}};
    if (splitVertices)
      bindings[0].stride = 12;
    VkVertexInputAttributeDescription attrs[] = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, position)},
        {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, color)},
        {2, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 0},
        {3, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 16},
        {4, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 32},
        {5, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 48},
        {6, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Instance, tint)},
        {7, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, normal)},
        {8, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Instance, surface)},
        {9, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Instance, emission)},
        {10, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(Vertex, uv)},
        {11, 1, VK_FORMAT_R32G32B32A32_SINT, offsetof(Instance, baseTexture)},
        {12, 1, VK_FORMAT_R32G32B32A32_SFLOAT,
         offsetof(Instance, textureParams)},
        {13, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Instance, occlusion)},
        {14, 1, VK_FORMAT_R32G32B32A32_SINT,
         offsetof(Instance, occlusionTexture)},
        {15, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Instance, pbr)}};
    static_assert(sizeof(Instance) == 208);
    for (auto& attribute : attrs)
      if (attribute.binding == 1 && attribute.location > 5) {
        attribute.binding = 4;
        attribute.offset -= detail::instanceTransformStride;
      }
    static_assert(sizeof(Vertex) == 44);
    if (splitVertices) {
      attrs[1].binding = 3;
      attrs[1].offset = 0;
      attrs[7].binding = 2;
      attrs[7].offset = 0;
      attrs[10].binding = 3;
      attrs[10].offset = 12;
    }
    VkPipelineVertexInputStateCreateInfo vi{
        VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vi.vertexBindingDescriptionCount = uint32_t(std::size(bindings));
    vi.pVertexBindingDescriptions = bindings;
    vi.vertexAttributeDescriptionCount = uint32_t(std::size(attrs));
    vi.pVertexAttributeDescriptions = attrs;
    VkPipelineInputAssemblyStateCreateInfo ia{
        VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vp{
        VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo rs{
        VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.cullMode = VK_CULL_MODE_NONE;
    rs.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo ms{
        VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples = surfaceMode == 7 ? VK_SAMPLE_COUNT_1_BIT
                              : depthOnly      ? depthSamples
                                               : samples;
    VkPipelineDepthStencilStateCreateInfo ds{
        VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    ds.depthTestEnable = VK_TRUE;
    ds.depthWriteEnable = VK_TRUE;
    ds.depthCompareOp = environmentSourceDepth || publicCaptureDepth
                            ? VK_COMPARE_OP_LESS
                            : VK_COMPARE_OP_GREATER;
    VkPipelineColorBlendAttachmentState attachment{};
    attachment.colorWriteMask = 0xf;
    VkPipelineColorBlendStateCreateInfo blend{
        VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 1;
    blend.pAttachments = &attachment;
    VkDynamicState dynamic[] = {
        VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR,
        VK_DYNAMIC_STATE_CULL_MODE, VK_DYNAMIC_STATE_FRONT_FACE,
        VK_DYNAMIC_STATE_DEPTH_BIAS};
    VkPipelineDynamicStateCreateInfo dyn{
        VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dyn.dynamicStateCount = 5;
    dyn.pDynamicStates = dynamic;
    VkFormat colorFormat = VK_FORMAT_R8G8B8A8_UNORM;
    VkPipelineRenderingCreateInfo rendering{
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount = 1;
    rendering.pColorAttachmentFormats = &colorFormat;
    rendering.depthAttachmentFormat = VK_FORMAT_D32_SFLOAT;
    VkGraphicsPipelineCreateInfo p{
        VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    p.pNext = &rendering;
    p.stageCount = 2;
    p.pStages = stages;
    p.pVertexInputState = &vi;
    p.pInputAssemblyState = &ia;
    p.pViewportState = &vp;
    p.pRasterizationState = &rs;
    p.pMultisampleState = &ms;
    p.pDepthStencilState = &ds;
    p.pColorBlendState = &blend;
    p.pDynamicState = &dyn;
    p.layout = regionalDraw ? (material ? materialLayout : layout)
               : material ? (surfaceMode == 1 && cameraWork ? materialCameraLayout
                                                          : materialLayout)
               : surfaceMode == 1 && cameraWork ? cameraWork->graphicsLayout()
                                                : layout;
    if (pipelineStatistics)
      p.flags |= VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
    const VkSpecializationMapEntry entries[]{{0, 0, sizeof(VkBool32)},
                                             {1, sizeof(VkBool32), sizeof(VkBool32)},
                                             {2, 2 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {3, 3 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {4, 4 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {5, 5 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {6, 6 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {7, 7 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {8, 8 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {9, 9 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {10, 10 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {11, 11 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {12, 12 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {13, 13 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {14, 14 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {18, 15 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {19, 16 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {51, 17 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {20, 18 * sizeof(VkBool32), sizeof(uint32_t)},
                                             {21, 19 * sizeof(VkBool32), sizeof(uint32_t)},
                                             {53, 20 * sizeof(VkBool32), sizeof(uint32_t)},
                                             {59, 21 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {60, 22 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {510, 23 * sizeof(VkBool32), sizeof(uint32_t)},
                                             {511, 24 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {513, 25 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {62, 26 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {73, 27 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {74, 28 * sizeof(VkBool32), sizeof(VkBool32)},
                                             {75, 29 * sizeof(VkBool32), sizeof(int32_t)},
                                             {76, 30 * sizeof(VkBool32), sizeof(uint32_t)},
                                             {77, 31 * sizeof(VkBool32), sizeof(VkBool32)}};
    // 75: OVR_SCREEN_SPECULAR_OCCLUSION=1 traces reflections through the SSAO depth (mesh.frag).
    // 76: OVR_AREA_SPECULAR_SAMPLES ratio-estimates broad rectangles' specular (area_light.h).
    // Select the bounded camera gather while retaining the fast probe update schedule.
    uint32_t connectivity = diffuseIrradianceOptions ? uint32_t(diffuseIrradianceOptions->connectivity) : 0u;
    if (diffuseIrradianceOptions && detail::usesBoundedCameraGather(*diffuseIrradianceOptions))
      connectivity = 6u;
    const VkBool32 flags[]{
        opacity ? VK_TRUE : VK_FALSE,
        area ? VK_TRUE : VK_FALSE,
        shadows ? VK_TRUE : VK_FALSE,
        cached ? VK_TRUE : VK_FALSE,
        areaMultiview ? VK_TRUE : VK_FALSE,
        environmentVisibility ? VK_TRUE : VK_FALSE,
        environmentImportance ? VK_TRUE : VK_FALSE,
        boundedVisibility ? VK_TRUE : VK_FALSE,
        profileEnvironmentLobes,
        profileSurfaceVisibility ? VK_TRUE : VK_FALSE,
        surfaceVisibilityStride,
        profileShadowSamples ? VK_TRUE : VK_FALSE,
        directSamples(),
        directLightCandidates,
        areaShadowPcf ? VK_TRUE : VK_FALSE,
        profileAreaLobes,
        areaSolidAngleProposal ? VK_TRUE : VK_FALSE,
        diffuseIrradiance && diffuseIrradiance->profiling() ? VK_TRUE : VK_FALSE,
        visibilityColumns(),
        visibilityRows(),
        connectivity,
        diffuseIrradiance && diffuseIrradiance->profiling() ? VK_TRUE : VK_FALSE,
        diffuseIrradianceOptions && diffuseIrradianceOptions->hierarchicalCandidates ? VK_TRUE
                                                                                     : VK_FALSE,
        stochasticReflectionSamples ? 12u : 8u,
        areaVisibilityOptions && areaVisibilityOptions->profile ? VK_TRUE : VK_FALSE,
        areaVisibilityOptions && areaVisibilityOptions->currentDemand ? VK_TRUE : VK_FALSE,
        environmentPlaneMomentsRequested ? VK_TRUE : VK_FALSE,
        target.commonRecords ? VK_TRUE : VK_FALSE,
        [] {
            const char *value = std::getenv("OVR_SUN_PENUMBRA");
            return value && !std::strcmp(value, "1") ? VK_TRUE : VK_FALSE;
        }(),
        [] {
            const char *value = std::getenv("OVR_SCREEN_SPECULAR_OCCLUSION");
            return value && !std::strcmp(value, "1") ? VK_TRUE : VK_FALSE;
        }(),
        [] {
            const char *value = std::getenv("OVR_AREA_SPECULAR_SAMPLES");
            const long samples = value ? std::strtol(value, nullptr, 10) : 0;
            return VkBool32(std::clamp(samples, 0l, 64l));
        }(),
        cached && areaSpecularLobe() ? VK_TRUE : VK_FALSE};
    const VkSpecializationInfo specialization{32, entries, sizeof(flags), flags};
    auto create = [&](VkPipeline &target) {
      if (target)
        return;
      if (regionalDraw)
        vi.vertexBindingDescriptionCount = vi.vertexAttributeDescriptionCount = 0;
      const bool linearOutput = !material && hdrSceneColor && !depthOnly &&
                                (surfaceMode == 0 || surfaceMode == 2) &&
                                stages[1].module == modules[1] &&
                                rendering.colorAttachmentCount == 1 &&
                                colorFormat == VK_FORMAT_R8G8B8A8_UNORM;
      VkFormat hdrFormats[]{colorFormat, detail::HdrSceneColor::format};
      VkPipelineColorBlendAttachmentState hdrBlend[]{attachment, attachment};
      if (linearOutput) {
        rendering.colorAttachmentCount = blend.attachmentCount = 2;
        rendering.pColorAttachmentFormats = hdrFormats;
        blend.pAttachments = hdrBlend;
      }
      const VkPipelineCache cache =
          pipelineCache ? pipelineCache->handle() : VK_NULL_HANDLE;
      const bool profileMaterial = material && std::getenv("OVR_PROFILE_LOAD");
      const bool profileSurface = std::getenv("OVR_PROFILE_LOAD") &&
          (surfaceMode==2 || transparentTarget);
      const auto pipelineStarted =
          (profileMaterial || profileSurface) ? std::chrono::steady_clock::now()
                          : std::chrono::steady_clock::time_point{};
      check(vkCreateGraphicsPipelines(device, cache, 1, &p, nullptr, &target));
      if (profileMaterial)
        std::fprintf(stderr,
                     "OVR material-create area=%u shadows=%u mode=%u blend=%u "
                     "create=%.3f ms\n",
                     unsigned(area), unsigned(shadows), surfaceMode,
                     unsigned(attachment.blendEnable),
                     std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - pipelineStarted)
                         .count());
      if(profileSurface)
        std::fprintf(stderr,"OVR surface-pipeline shader=%.*s bytes=%zu common=%u "
                            "mode=%u blend=%u create=%.3f ms\n",
            int(fragmentLabel.size()),fragmentLabel.data(),fragmentBytes,
            unsigned(commonTarget),surfaceMode,
            unsigned(attachment.blendEnable),std::chrono::duration<double,std::milli>(
                std::chrono::steady_clock::now()-pipelineStarted).count());
      if (pipelineCache)
        pipelineCache->markDirty();
      if (linearOutput) {
        rendering.colorAttachmentCount = blend.attachmentCount = 1;
        rendering.pColorAttachmentFormats = &colorFormat;
        blend.pAttachments = &attachment;
      }
      if (pipelineStatistics) {
        const char *role =
            surfaceMode == 9                  ? "diffuse-material-prepare"
            : surfaceMode == 5                ? "surface-material-prepare"
            : surfaceMode == 4                ? "surface-classify"
            : surfaceMode == 3                ? "surface-visibility"
            : surfaceMode == 1                ? "surface-identity"
            : surfaceMode == 2                ? "surface-material-resolve"
            : environmentSourceDepth          ? "environment-source-depth"
            : publicCaptureDepth              ? "public-depth-capture"
            : depthOnly                       ? "camera-depth"
            : stages[1].module == modules[11] ? "visibility-receiver"
            : stages[0].module == modules[0]
                ? (cached                ? "cached-color"
                   : ds.depthWriteEnable ? "color"
                                         : "transparent")
                : (rendering.colorAttachmentCount ? "ao-prepass" : "shadow");
        detail::printPipelineStatistics(device, target, role, area, shadows,
                                        opacity);
      }
    };
    stages[1].pSpecializationInfo = &specialization;
    if (depthOnly) {
      VkVertexInputAttributeDescription depthAttrs[]{
          attrs[0], attrs[2],  attrs[3],  attrs[4], attrs[5],
          attrs[6], attrs[10], attrs[13], attrs[14]};
      vi.vertexAttributeDescriptionCount = uint32_t(std::size(depthAttrs));
      vi.pVertexAttributeDescriptions = depthAttrs;
      blend.attachmentCount = 0;
      rendering.colorAttachmentCount = 0;
      rendering.pColorAttachmentFormats = nullptr;
      // Public captures keep forward depth without raster bias. The camera
      // prepass uses a negative guard while color keeps strict GREATER ties.
      rs.depthBiasEnable = !environmentSourceDepth && !publicCaptureDepth;
      auto &depth = environmentSourceDepth ? target.environmentSourcePipelines
                    : publicCaptureDepth
                        ? captureDepthPipelines
                        : depthPipelines[depthSamples == VK_SAMPLE_COUNT_4_BIT];
      create(material  ? (publicCaptureDepth ? material->captureDepth
                                             : material->depth)
             : opacity ? depth.opacity
                       : depth.opaque);
      for (auto module : modules)
        if (module)
          vkDestroyShaderModule(device, module, nullptr);
      return;
    }
    if (surfaceMode == 9) {
      if (!material)
        throw std::logic_error("Diffuse material pass requires a program");
      if (!opacity && !material->diffusePrepareCanSkipOpacity)
        throw std::invalid_argument("Material program cannot omit diffuse coverage");
      ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
      VkPipelineColorBlendAttachmentState attachments[]{attachment, attachment};
      rendering.colorAttachmentCount = blend.attachmentCount = 2;
      rendering.pColorAttachmentFormats =
          detail::DeferredDiffuse::formats.data();
      blend.pAttachments = attachments;
      VkVertexInputAttributeDescription pulledAttrs[12];
      VkVertexInputBindingDescription pulledBindings[]{
          bindings[0], bindings[2], bindings[3], bindings[4]};
      if (diffusePull) {
        uint32_t count = 0;
        for (const auto &attribute : attrs)
          if ((attribute.location < 2 || attribute.location > 5) &&
              (!diffuseGeometryPull || (attribute.location != 1 &&
               attribute.location != 7 && attribute.location != 10)))
            pulledAttrs[count++] = attribute;
        vi.vertexAttributeDescriptionCount = count;
        vi.pVertexAttributeDescriptions = pulledAttrs;
        vi.vertexBindingDescriptionCount = uint32_t(std::size(pulledBindings));
        vi.pVertexBindingDescriptions = pulledBindings;
      }
      create(regionalDraw ? (opacity ? material->diffusePrepareRegional
                                     : material->diffusePrepareOpaqueRegional)
             : diffuseVertexInput == DiffuseVertexInput::Attributes
                 ? (opacity ? material->diffusePrepareLegacy
                            : material->diffusePrepareOpaqueLegacy)
             : diffuseVertexInput == DiffuseVertexInput::Matrix
                 ? (opacity ? material->diffusePrepareMatrix
                            : material->diffusePrepareOpaqueMatrix)
                 : (opacity ? material->diffusePrepare
                            : material->diffusePrepareOpaque));
      for (auto module : modules)
        if (module)
          vkDestroyShaderModule(device, module, nullptr);
      return;
    }
    if (surfaceMode == 8) {
      if (!material)
        throw std::logic_error("Shadow material pipeline requires a program");
      VkVertexInputAttributeDescription shadowAttrs[]{
          attrs[0], attrs[2],  attrs[3],  attrs[4], attrs[5],
          attrs[6], attrs[10], attrs[13], attrs[14]};
      vi.vertexAttributeDescriptionCount = uint32_t(std::size(shadowAttrs));
      vi.pVertexAttributeDescriptions = shadowAttrs;
      ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
      ds.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
      rs.depthBiasEnable = VK_TRUE;
      blend.attachmentCount = 0;
      rendering.colorAttachmentCount = 0;
      rendering.pColorAttachmentFormats = nullptr;
      create(material->shadow);
      ds.depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
      create(material->reverseShadow);
      for (auto module : modules)
        if (module)
          vkDestroyShaderModule(device, module, nullptr);
      return;
    }
    if (surfaceMode) {
      if (identityPass) {
        colorFormat = VK_FORMAT_R32G32_UINT;
        VkVertexInputAttributeDescription idAttrs[]{
            attrs[0], attrs[2], attrs[3], attrs[4], attrs[5],
            attrs[6], attrs[10], attrs[13], attrs[14], {}};
        vi.vertexAttributeDescriptionCount = opacity ? uint32_t(std::size(idAttrs)) - 1 : 5;
        const VkFormat formats[]{colorFormat, VK_FORMAT_R16G16B16A16_SFLOAT};
        const VkPipelineColorBlendAttachmentState outputs[]{attachment, attachment};
        if (identityAo) {
          idAttrs[vi.vertexAttributeDescriptionCount++] = attrs[7];
          rendering.colorAttachmentCount = blend.attachmentCount = 2;
          rendering.pColorAttachmentFormats = formats;
          blend.pAttachments = outputs;
        }
        vi.pVertexAttributeDescriptions = idAttrs;
        create(regionalDraw       ? target.surfaceIdRegionalPipelines[opacity]
               : material           ? (surfaceMode == 7 ? material->selection
                                     : cameraWork     ? material->surfaceIdGpu
                                                      : material->surfaceId)
               : surfaceMode == 7 ? selectionIdPipelines[opacity]
                                  : surfaceIdPipelines[opacity]);
      } else {
        vi.vertexBindingDescriptionCount = vi.vertexAttributeDescriptionCount =
            0;
        ds.depthTestEnable = ds.depthWriteEnable = VK_FALSE;
        if (surfaceMode == 4 || surfaceMode == 5) {
          rendering.colorAttachmentCount = blend.attachmentCount = 0;
          rendering.pColorAttachmentFormats = nullptr;
          rendering.depthAttachmentFormat = VK_FORMAT_UNDEFINED;
          create(surfaceMode == 5
                     ? surfaceMaterialPipeline
                     : surfaceClassifyPipelines[environmentImportance]);
        } else if (surfaceMode == 6) {
          VkFormat formats[2]{detail::DirectLighting::format,
                              detail::DirectLighting::format};
          VkPipelineColorBlendAttachmentState attachments[2]{attachment,
                                                             attachment};
          rendering.colorAttachmentCount = blend.attachmentCount = 2;
          rendering.pColorAttachmentFormats = formats;
          blend.pAttachments = attachments;
          rendering.depthAttachmentFormat = VK_FORMAT_UNDEFINED;
          create(
              directCapturePipelines[unsigned(area) | unsigned(shadows) << 1 |
                                     unsigned(cached) << 2 |
                                     unsigned(environmentVisibility) << 3 |
                                     unsigned(environmentImportance) << 4]);
        } else if (surfaceMode == 3) {
          VkFormat formats[4]{
              VK_FORMAT_R32G32B32A32_SFLOAT, VK_FORMAT_R32G32B32A32_SFLOAT,
              VK_FORMAT_R32G32B32A32_SFLOAT, VK_FORMAT_R32G32B32A32_SFLOAT};
          VkPipelineColorBlendAttachmentState attachments[4]{
              attachment, attachment, attachment, attachment};
          rendering.colorAttachmentCount = blend.attachmentCount = 4;
          rendering.pColorAttachmentFormats = formats;
          blend.pAttachments = attachments;
          rendering.depthAttachmentFormat = VK_FORMAT_UNDEFINED;
          create(surfaceVisibilityPipelines[environmentImportance]);
        } else {
          const unsigned variant = unsigned(area) | unsigned(shadows) << 1 |
                                   unsigned(cached) << 2 |
                                   unsigned(environmentVisibility) << 3 |
                                   unsigned(environmentImportance) << 4;
          create(regionalDraw ? target.surfaceResolveRegionalPipelines[variant]
                 : previewSurface ? surfacePreviewPipeline
                 : surfaceTarget  ? *surfaceTarget
                 : material       ? material->surfaceResolve[variant]
                 : sky            ? surfaceSkyPipelines[variant]
                                  : surfaceResolvePipelines[variant]);
          // The warmup worker publishes this bit with the completed
          // pipeline. Preview draws never read a pending variant.
          if (denseResolve)
            target.panelResolve[variant] = sm.pCode != ordinaryFragment;
        }
      }
      for (auto module : modules)
        if (module)
          vkDestroyShaderModule(device, module, nullptr);
      return;
    }
    // Receivers and transparent-only draws do not need an opaque or
    // alpha-tested forward color program. Keep their other pipelines lazy
    // and independent of the surface-resolve color path.
    if (!sharedOnly && forwardOpaque) {
      create(opacity ? colorOpacity : colorOpaque);
    }
    ds.depthWriteEnable = VK_FALSE;
    attachment.blendEnable = VK_TRUE;
    attachment.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    attachment.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    attachment.colorBlendOp = VK_BLEND_OP_ADD;
    attachment.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    attachment.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    attachment.alphaBlendOp = VK_BLEND_OP_ADD;
    // A foreground cutout variant can be requested while the corresponding
    // blend variant is compiling. Only the worker may write its target until
    // submit publishes the completed handle.
    if (!regionalDraw && !sharedOnly && opacity && forwardTransparent && !cached &&
        (material || transparentTarget || !transparentWarmup.valid() ||
         &colorTransparent != transparentWarmupTarget))
      create(colorTransparent);
    if (material && !(sharedOnly && sharedStages == sharedAoPipelines)) {
      for (auto module : modules)
        if (module)
          vkDestroyShaderModule(device, module, nullptr);
      return;
    }
    ds.depthWriteEnable = VK_TRUE;
    attachment.blendEnable = VK_FALSE;
    if (cached) {
      sm.codeSize = sizeof(visibility_receiver_frag_spv);
      sm.pCode = visibility_receiver_frag_spv;
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[11]));
      stages[1].module = modules[11];
      VkFormat receiverFormats[]{VK_FORMAT_R32G32B32A32_SFLOAT,
                                 VK_FORMAT_R32G32B32A32_SFLOAT};
      VkPipelineColorBlendAttachmentState receiverBlend[]{attachment,
                                                          attachment};
      rendering.colorAttachmentCount = 2;
      rendering.pColorAttachmentFormats = receiverFormats;
      blend.attachmentCount = 2;
      blend.pAttachments = receiverBlend;
      ms.rasterizationSamples = samples;
      if (opacity)
        create(visibilityOpacityPrepass);
      else
        create(visibilityPrepass);
      rendering.colorAttachmentCount = 1;
      rendering.pColorAttachmentFormats = &colorFormat;
      blend.attachmentCount = 1;
      blend.pAttachments = &attachment;
      if (!opacity && !visibilityPipeline) {
        sm.codeSize = samples != VK_SAMPLE_COUNT_1_BIT
                          ? sizeof(visibility_msaa_comp_spv)
                          : sizeof(visibility_comp_spv);
        sm.pCode = samples != VK_SAMPLE_COUNT_1_BIT ? visibility_msaa_comp_spv
                                                    : visibility_comp_spv;
        if (areaShadowMoments) {
          sm.codeSize = sizeof(visibility_filterable_comp_spv);
          sm.pCode = visibility_filterable_comp_spv;
        }
        if (profileShadowSamples) {
          sm.codeSize = samples != VK_SAMPLE_COUNT_1_BIT
                            ? sizeof(visibility_profile_msaa_comp_spv)
                            : sizeof(visibility_profile_comp_spv);
          sm.pCode = samples != VK_SAMPLE_COUNT_1_BIT
                         ? visibility_profile_msaa_comp_spv
                         : visibility_profile_comp_spv;
        }
        if (areaShadowRaySamples) {
          sm.codeSize = areaShadowSoftware
                            ? (samples != VK_SAMPLE_COUNT_1_BIT
                                   ? sizeof(visibility_software_msaa_comp_spv)
                                   : sizeof(visibility_software_comp_spv))
                        : samples != VK_SAMPLE_COUNT_1_BIT
                            ? sizeof(visibility_ray_msaa_comp_spv)
                            : sizeof(visibility_ray_comp_spv);
          sm.pCode =
              areaShadowSoftware ? (samples != VK_SAMPLE_COUNT_1_BIT
                                        ? visibility_software_msaa_comp_spv
                                        : visibility_software_comp_spv)
              : samples != VK_SAMPLE_COUNT_1_BIT ? visibility_ray_msaa_comp_spv
                                                 : visibility_ray_comp_spv;
          if (areaShadowSoftware && profileShadowSamples) {
            sm.codeSize =
                samples != VK_SAMPLE_COUNT_1_BIT
                    ? sizeof(visibility_software_profile_msaa_comp_spv)
                    : sizeof(visibility_software_profile_comp_spv);
            sm.pCode = samples != VK_SAMPLE_COUNT_1_BIT
                           ? visibility_software_profile_msaa_comp_spv
                           : visibility_software_profile_comp_spv;
          }
          if (areaShadowBatched) {
            sm.codeSize =
                profileShadowSamples
                    ? sizeof(visibility_software_batch_profile_comp_spv)
                    : sizeof(visibility_software_batch_comp_spv);
            sm.pCode = profileShadowSamples
                           ? visibility_software_batch_profile_comp_spv
                           : visibility_software_batch_comp_spv;
          }
        }
        if (profileShadowReuse) {
          if (!shadowReuseAudit)
            shadowReuseAudit = std::make_unique<detail::ShadowReuseAudit>(
                device, lightingLayout, graphicsPushStages, frameCount);
          sm.codeSize = sizeof(visibility_reuse_comp_spv);
          sm.pCode = visibility_reuse_comp_spv;
        }
        if (reuseShadowTiles) {
          if (!shadowReuseAudit)
            shadowReuseAudit = std::make_unique<detail::ShadowReuseAudit>(
                device, lightingLayout, graphicsPushStages, frameCount);
          if (!shadowTileWork)
            shadowTileWork = std::make_unique<detail::ShadowTileWork>(
                device, shadowReuseAudit->layout(), boundedVisibility);
          sm.codeSize = sizeof(visibility_tiles_comp_spv);
          sm.pCode = visibility_tiles_comp_spv;
        }
        selectMaterialShader(sm);
        check(vkCreateShaderModule(device, &sm, nullptr, &modules[12]));
        VkComputePipelineCreateInfo compute{
            VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        compute.layout = (profileShadowReuse || reuseShadowTiles) ? shadowReuseAudit->layout()
                         : areaRayLayout                          ? areaRayLayout
                                                                  : layout;
        compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
        compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        compute.stage.module = modules[12];
        compute.stage.pName = "main";
        compute.stage.pSpecializationInfo = &specialization;
        if (pipelineStatistics)
          compute.flags |= VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
        check(vkCreateComputePipelines(device, computeCache, 1, &compute,
                                       nullptr, &visibilityPipeline));
        if (pipelineStatistics)
          detail::printPipelineStatistics(device, visibilityPipeline,
                                          "visibility-compute", true, true,
                                          false);
        if (reuseShadowTiles) {
          VkShaderModule denseModule{};
          try {
            sm.codeSize = sizeof(visibility_comp_spv);
            sm.pCode = visibility_comp_spv;
            selectMaterialShader(sm);
            check(vkCreateShaderModule(device, &sm, nullptr, &denseModule));
            compute.layout = layout;
            compute.stage.module = denseModule;
            check(vkCreateComputePipelines(device, computeCache, 1, &compute,
                                           nullptr, &denseVisibilityPipeline));
          } catch (...) {
            if (denseModule)
              vkDestroyShaderModule(device, denseModule, nullptr);
            if (denseVisibilityPipeline)
              vkDestroyPipeline(device, denseVisibilityPipeline, nullptr);
            denseVisibilityPipeline = VK_NULL_HANDLE;
            vkDestroyPipeline(device, visibilityPipeline, nullptr);
            visibilityPipeline = VK_NULL_HANDLE;
            throw;
          }
          vkDestroyShaderModule(device, denseModule, nullptr);
        }
        if (boundedVisibility) {
          compute.layout = layout;
          VkShaderModule boundsModule{};
          try {
            sm.codeSize = sizeof(visibility_bounds_comp_spv);
            sm.pCode = visibility_bounds_comp_spv;
            selectMaterialShader(sm);
            check(vkCreateShaderModule(device, &sm, nullptr, &boundsModule));
            compute.stage.module = boundsModule;
            compute.stage.pSpecializationInfo = &specialization;
            check(vkCreateComputePipelines(device, computeCache, 1, &compute,
                                           nullptr, &visibilityBoundsPipeline));
          } catch (...) {
            if (boundsModule)
              vkDestroyShaderModule(device, boundsModule, nullptr);
            if (visibilityBoundsPipeline)
              vkDestroyPipeline(device, visibilityBoundsPipeline, nullptr);
            visibilityBoundsPipeline = VK_NULL_HANDLE;
            if (denseVisibilityPipeline)
              vkDestroyPipeline(device, denseVisibilityPipeline, nullptr);
            denseVisibilityPipeline = VK_NULL_HANDLE;
            vkDestroyPipeline(device, visibilityPipeline, nullptr);
            visibilityPipeline = VK_NULL_HANDLE;
            throw;
          }
          vkDestroyShaderModule(device, boundsModule, nullptr);
        }
      }
    }
    // Shared AO, cluster and shadow pipelines are created only by the
    // base variant. Additional color variants must not replace them.
    if (area || shadows || cached || environmentVisibility) {
      for (auto module : modules)
        if (module)
          vkDestroyShaderModule(device, module, nullptr);
      return;
    }
    if (sharedStages & sharedAoPipelines) {
      sm.codeSize = regionalDraw ? sizeof(regional_immutable_ao_vert_spv) : sizeof(ao_vert_spv);
      sm.pCode = regionalDraw ? regional_immutable_ao_vert_spv : ao_vert_spv;
      if (material && !regionalDraw) {
        sm.codeSize = material->aoVertex.size() * sizeof(uint32_t);
        sm.pCode = material->aoVertex.data();
      }
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[3]));
      sm.codeSize = sizeof(ao_frag_spv);
      sm.pCode = ao_frag_spv;
      if (material) {
        sm.codeSize = material->aoFragment.size() * sizeof(uint32_t);
        sm.pCode = material->aoFragment.data();
      }
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[4]));
      stages[0].module = modules[3];
      stages[1].module = modules[4];
      VkVertexInputAttributeDescription aoAttrs[]{
          attrs[0], attrs[2], attrs[3],  attrs[4],  attrs[5],
          attrs[7], attrs[6], attrs[10], attrs[13], attrs[14]};
      vi.vertexAttributeDescriptionCount = 10;
      vi.pVertexAttributeDescriptions = aoAttrs;
      ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
      colorFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
      if (material)
        create(regionalDraw ? material->aoRegionalPrepass : material->aoPrepass);
      else if (opacity)
        create(regionalDraw ? target.aoRegionalOpacityPrepass : aoOpacityPrepass);
      else
        create(regionalDraw ? target.aoRegionalPrepass : aoPrepass);
      for (int i = 0; !opacity && i < 2; ++i) {
        if (i ? aoBlurPipeline : aoPipeline)
          continue;
        sm.codeSize = i ? sizeof(ao_blur_comp_spv) : sizeof(ssao_comp_spv);
        sm.pCode = i ? ao_blur_comp_spv : ssao_comp_spv;
        selectMaterialShader(sm);
        check(vkCreateShaderModule(device, &sm, nullptr, &modules[5 + i]));
        VkComputePipelineCreateInfo compute{
            VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        compute.layout = layout;
        compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
        compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        compute.stage.module = modules[5 + i];
        compute.stage.pName = "main";
        check(vkCreateComputePipelines(device, computeCache, 1, &compute,
                                       nullptr,
                                       i ? &aoBlurPipeline : &aoPipeline));
      }
    }
    if (!opacity && (sharedStages & sharedClusterPipelines)) {
      sm.codeSize = sizeof(clusters_comp_spv);
      sm.pCode = clusters_comp_spv;
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[8]));
      VkComputePipelineCreateInfo compute{
          VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      compute.layout = layout;
      compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      compute.stage.module = modules[8];
      compute.stage.pName = "main";
      check(vkCreateComputePipelines(device, computeCache, 1, &compute, nullptr,
                                     &clusterCountPipeline));
      const VkBool32 writeIndices = VK_TRUE;
      const VkSpecializationMapEntry entry{0, 0, sizeof(writeIndices)};
      const VkSpecializationInfo specialization{1, &entry, sizeof(writeIndices),
                                                &writeIndices};
      compute.stage.pSpecializationInfo = &specialization;
      check(vkCreateComputePipelines(device, computeCache, 1, &compute, nullptr,
                                     &clusterPipeline));
      // Cell bounds prepass (H56): constant 1.
      {
        const VkBool32 bounds = VK_TRUE;
        const VkSpecializationMapEntry boundsEntry{1, 0, sizeof(bounds)};
        const VkSpecializationInfo boundsSpecialization{1, &boundsEntry, sizeof(bounds), &bounds};
        compute.stage.pSpecializationInfo = &boundsSpecialization;
        check(vkCreateComputePipelines(device, computeCache, 1, &compute, nullptr,
                                       &clusterBoundsPipeline));
      }
      compute.stage.pSpecializationInfo = nullptr;
      sm.codeSize = sizeof(clusters_prefix_comp_spv);
      sm.pCode = clusters_prefix_comp_spv;
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[9]));
      compute.stage.module = modules[9];
      check(vkCreateComputePipelines(device, computeCache, 1, &compute, nullptr,
                                     &clusterPrefixPipeline));
      sm.codeSize = sizeof(clusters_groups_comp_spv);
      sm.pCode = clusters_groups_comp_spv;
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[10]));
      compute.stage.module = modules[10];
      check(vkCreateComputePipelines(device, computeCache, 1, &compute, nullptr,
                                     &clusterGroupsPipeline));
      if (directSamples()) {
        VkShaderModule sort{};
        sm.codeSize = sizeof(clusters_sort_comp_spv);
        sm.pCode = clusters_sort_comp_spv;
        selectMaterialShader(sm);
        check(vkCreateShaderModule(device, &sm, nullptr, &sort));
        compute.stage.module = sort;
        const auto status = vkCreateComputePipelines(
            device, computeCache, 1, &compute, nullptr, &clusterSortPipeline);
        vkDestroyShaderModule(device, sort, nullptr);
        check(status);
      }
    }
    if (sharedStages & sharedShadowPipelines) {
      sm.codeSize = sizeof(shadow_spv);
      sm.pCode = shadow_spv;
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[2]));
      stages[0].module = modules[2];
      sm.codeSize = sizeof(shadow_frag_spv);
      sm.pCode = shadow_frag_spv;
      selectMaterialShader(sm);
      check(vkCreateShaderModule(device, &sm, nullptr, &modules[7]));
      stages[1].module = modules[7];
      p.stageCount = 2;
      VkVertexInputAttributeDescription shadowAttrs[]{
          attrs[0], attrs[2],  attrs[3],  attrs[4], attrs[5],
          attrs[6], attrs[10], attrs[13], attrs[14]};
      vi.vertexAttributeDescriptionCount = 9;
      vi.pVertexAttributeDescriptions = shadowAttrs;
      ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
      ds.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
      rs.depthBiasEnable = VK_TRUE;
      rs.depthBiasConstantFactor = 4;
      rs.depthBiasSlopeFactor = 2;
      blend.attachmentCount = 0;
      rendering.colorAttachmentCount = 0;
      rendering.pColorAttachmentFormats = nullptr;
      if (opacity)
        create(shadowOpacityPipeline);
      else
        create(shadowPipeline);
      ds.depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
      if (opacity)
        create(reverseShadowOpacityPipeline);
      else
        create(reverseShadowPipeline);
    }
  } catch (...) {
    for (auto m : modules)
      if (m)
        vkDestroyShaderModule(device, m, nullptr);
    throw;
  }
  for (auto m : modules)
    vkDestroyShaderModule(device, m, nullptr);
}

auto VulkanBackend::Impl::createPublicDepthPipeline(
    SceneMaterialPipelines &target, bool opacity, MaterialClass *material)
    -> void {
  createPipelines(target, opacity, false, false, false, VK_SAMPLE_COUNT_1_BIT,
                  false, false, false, 0, true, material, 0, false, false,
                  nullptr, false, nullptr, true, true);
}

auto VulkanBackend::Impl::publishTransparentWarmup(bool wait) -> void {
  if (!transparentWarmup.valid() ||
      (!wait && transparentWarmup.wait_for(std::chrono::seconds(0)) !=
                    std::future_status::ready))
    return;
  auto *target = transparentWarmupTarget;
  transparentWarmupTarget = nullptr;
  try {
    VkPipeline pipeline = transparentWarmup.get();
    if (target && !*target)
      *target = pipeline;
    else if (pipeline)
      vkDestroyPipeline(device, pipeline, nullptr);
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(
          stderr, "OVR transparent prewarm ready elapsed=%.3f ms\n",
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - transparentWarmupStarted)
              .count());
  } catch (const std::exception &error) {
    transparentWarmupFailed = true;
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR transparent prewarm failed: %s\n",
                   error.what());
  } catch (...) {
    transparentWarmupFailed = true;
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR transparent prewarm failed\n");
  }
}

auto VulkanBackend::Impl::publishSurfaceWarmup(bool wait) -> void {
  if (!surfaceWarmup.valid() ||
      (!wait && surfaceWarmup.wait_for(std::chrono::seconds(0)) !=
                    std::future_status::ready))
    return;
  auto *target = surfaceWarmupTarget;
  surfaceWarmupTarget = nullptr;
  try {
    VkPipeline pipeline = surfaceWarmup.get();
    if (target && !*target)
      *target = pipeline;
    else if (pipeline)
      vkDestroyPipeline(device, pipeline, nullptr);
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR full surface pipeline ready elapsed=%.3f ms\n",
                   std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - surfaceWarmupStarted)
                       .count());
  } catch (const std::exception &error) {
    surfaceWarmupFailed = true;
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR full surface pipeline failed: %s\n",
                   error.what());
  } catch (...) {
    surfaceWarmupFailed = true;
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR full surface pipeline failed\n");
  }
}

auto VulkanBackend::Impl::publishTransparentPreviewWarmup(bool wait) -> void {
  if (!transparentPreviewWarmup.valid() ||
      (!wait && transparentPreviewWarmup.wait_for(std::chrono::seconds(0)) !=
                    std::future_status::ready))
    return;
  auto *target = transparentPreviewWarmupTarget;
  transparentPreviewWarmupTarget = nullptr;
  try {
    const VkPipeline pipeline = transparentPreviewWarmup.get();
    if (target && !*target)
      *target = pipeline;
    else if (pipeline)
      vkDestroyPipeline(device, pipeline, nullptr);
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR transparent preview prewarm ready\n");
  } catch (...) {
    transparentPreviewWarmupFailed = true;
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR transparent preview prewarm failed\n");
  }
}

auto VulkanBackend::Impl::ensureSharedPipelines(SceneMaterialPipelines &target,
                                                bool ao, bool clusters,
                                                bool shadows, bool opacity)
    -> void {
  auto &aoPrepass = target.aoPrepass;
  auto &aoOpacityPrepass = target.aoOpacityPrepass;
  auto &shadowPipeline = target.shadowPipeline;
  auto &shadowOpacityPipeline = target.shadowOpacityPipeline;
  auto &reverseShadowPipeline = target.reverseShadowPipeline;
  auto &reverseShadowOpacityPipeline = target.reverseShadowOpacityPipeline;
  unsigned base = 0;
  if (ao && (!aoPrepass || !aoPipeline || !aoBlurPipeline))
    base |= sharedAoPipelines;
  if (clusters && (!clusterCountPipeline || !clusterPrefixPipeline ||
                   !clusterGroupsPipeline || !clusterPipeline ||
                   (directSamples() && !clusterSortPipeline)))
    base |= sharedClusterPipelines;
  if (shadows && (!shadowPipeline || !reverseShadowPipeline))
    base |= sharedShadowPipelines;
  if (base)
    createPipelines(target, false, false, false, false, {}, false, false, false,
                    0, true, nullptr, base, true);
  if (!opacity)
    return;
  unsigned alpha = 0;
  if (ao && !aoOpacityPrepass)
    alpha |= sharedAoPipelines;
  if (shadows && (!shadowOpacityPipeline || !reverseShadowOpacityPipeline))
    alpha |= sharedShadowPipelines;
  if (alpha)
    createPipelines(target, true, false, false, false, {}, false, false, false,
                    0, true, nullptr, alpha, true);
}

} // namespace ovr
