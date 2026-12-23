// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "renderer_state.h"
#include "geometry/coverage/scene.h"
#include <ovr/detail/surface_identity_layout.h>

namespace ovr {
// Stack-scoped recording state. Prepared values are borrowed for one
// submission; Slot owns GPU resources. Methods record in caller order and never
// submit/wait.
struct VulkanBackend::Impl::FrameRecording {
  Impl &p;
  Slot &s;
  const FrameRequest &request;
  const Lighting &lighting;
  const std::array<float, 16> &matrix;
  const std::array<float, 16> &hdrInverseCamera;
  const std::shared_ptr<MaterialSnapshot> &materials;
  const SceneMaterialPipelines &scenePipelines;
  VkDescriptorSet textureSet;
  InstanceView instances;
  std::span<const Draw> draws;
  std::span<const Draw> opaqueDraws;
  std::span<const Draw> shadowDraws;
  const detail::ClusterParams &clusters;
  const detail::ShadowPlan &shadows;
  const FieldParameters &fieldParameters;
  const std::array<VkRect2D, 96> &environmentRegions;
  const std::vector<uint32_t> &dirtyShadowViews;
  const std::vector<uint32_t> &dirtyStaticViews;
  // Dirty slot views drawn from cleared depth with every caster instead of
  // copying the static image; disjoint from dirtyStaticViews.
  const std::vector<uint32_t> &composedShadowViews;
  const std::vector<std::array<uint32_t, 2>> &visibilityRanges;
  const std::array<float, 4> &rayOrigin;
  // The eye (xyz): rayOrigin is snapped near it (frame_submission.cpp), so reflections use this.
  const std::array<float, 4> &rayEye;
  // Visibility slots whose denoising keeps no history (traced sphere, spot and sun planes; bit per
  // slot below 64).
  uint64_t freshAreaPlanes;
  VkPipeline scenePipeline;
  VkPipeline sceneOpacityPipeline;
  VkPipeline sceneTransparentPipeline;
  VkPipeline fullSurfacePipeline;
  VkDeviceSize motionBytes;
  const VkCommandBufferBeginInfo &bi;
  bool depthOnly;
  bool capture;
  bool captureDepth;
  bool captureGpu;
  bool rasterLit;
  bool rasterSurface;
  bool deferredDiffuse;
  bool cameraOcclusionActive;
  bool wireframeActive;
  bool meshEdgesActive;
  bool debugLinesActive;
  bool outlinesActive;
  bool hasOpacity;
  bool gpuCamera;
  bool environmentVisibility;
  bool aoEnabled;
  bool identityAo;
  bool refreshEnvironment;
  bool refreshEnvironmentProbes;
  bool fullEnvironmentProbes;
  bool selectiveEnvironment;
  bool softwareDepthActive;
  bool visibilityPass;
  bool environmentImportance;
  bool surfaceResolve;
  bool skyActive;
  bool areaVisibilityActive;
  bool previewSurface;
  bool separatedVisibility;
  bool queuedVisibility;
  bool colorDepthPrepass;
  bool linearColorActive;
  bool hdrDisplayActive;
  bool reflectionsActive;
  bool rebuildClusters;
  bool rebuildReceivers;
  bool rebuildVisibility;
  bool diffuseActive;
  bool rayActive;
  bool softwareSceneActive; // The software scene is prepared and recorded this frame.
  bool areaRayWork;         // Area-shadow rays refresh visibility this frame.
  bool shadowEnabled;
  bool gpuShadowWork;
  bool temporalVisibility;
  bool visibilityHistory;
  bool historyValid;
  bool fullResolutionLines;
  bool gpuShadowDependencies;
  uint32_t visibilityCount;
  uint32_t activeRectangles;
  uint32_t materialVariant;
  uint32_t surfaceVariant;
  uint32_t slot;
  uint32_t shadowReuseBase;
  uint32_t shadowTileCount;
  uint32_t shadowTileQueueBase;
  uint32_t shadowSize;
  uint32_t previousHistorySlot;
  uint64_t visibilityPixels;
  uint64_t visibilityStorage;
  size_t clusterCount;
  const std::optional<detail::CameraVisibilityState>& previousCameraVisibility;
  std::optional<detail::CameraVisibilityState> cameraVisibility;
  bool needsOpacity(uint32_t index) const {
    return instanceNeedsOpacity(instances.material(index), s.materials, index);
  }
  const uint32_t queryBase = slot * p.timestampsPerFrame;
  uint32_t diffuseOpaqueBatches{};
  uint32_t diffuseMatrixPullBatches{};
  uint32_t diffuseGeometryPullBatches{};
  uint32_t regionalCoverageBatches{};
  // Each camera consumer starts with canonical indices bound. Change the
  // binding only on a stream transition, and restore it before direct/regional
  // work can reuse the command buffer. Outstanding plans own their base values;
  // Impl retains both buffers until geometry replacement retires all slots.
  struct CameraIndexBinding {
    Impl &p;
    VkCommandBuffer command;
    bool rebased{};
    void bind(const detail::CameraWork::Batch &batch) {
      if(rebased==batch.rebasedIndices)return;
      rebased=batch.rebasedIndices;
      vkCmdBindIndexBuffer(command,rebased?p.rasterIndices.handle:p.indices.handle,
                           0,rebased?p.rasterIndexType:VK_INDEX_TYPE_UINT32);
    }
    ~CameraIndexBinding() {
      if(rebased)vkCmdBindIndexBuffer(command,p.indices.handle,0,VK_INDEX_TYPE_UINT32);
    }
  };
  // Scratch for the order-independent occluder depth pass.
  std::vector<uint64_t> seedBatchOrder;
  bool sidednessKnown{}, labelActive{};
  VkCullModeFlags lastCull = VK_CULL_MODE_NONE;
  VkFrontFace lastFront = VK_FRONT_FACE_COUNTER_CLOCKWISE;
  void setRasterControl(bool cull, uint32_t extra = 0) {
    // Culled batches already adjust hardware winding for reflected instances.
    // No-cull batches retain mixed handedness; compensate in the vertex shader
    // without splitting those batches or resolving transforms on the CPU.
    const uint32_t control = extra | (cull ? 0u : OVR_RASTER_CORRECT_REFLECTION_BIT);
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages,
                       OVR_RASTER_CONTROL_OFFSET, sizeof(control), &control);
  }
  void drawIndexed(const Draw &draw, bool shadow = false) {
    const VkCullModeFlags cull =
        draw.cullBackFaces ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
    const VkFrontFace front = (draw.frontFaceClockwise ^ shadow)
                                  ? VK_FRONT_FACE_CLOCKWISE
                                  : VK_FRONT_FACE_COUNTER_CLOCKWISE;
    if (!sidednessKnown || cull != lastCull)
      vkCmdSetCullMode(s.cmd, cull);
    if (!sidednessKnown || front != lastFront)
      vkCmdSetFrontFace(s.cmd, front);
    sidednessKnown = true;
    lastCull = cull;
    lastFront = front;
    if (!shadow)
      setRasterControl(draw.cullBackFaces);
    if (p.diffuseReceivers && !shadow)
      vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 64, 4,
                         &draw.firstIndex);
    vkCmdDrawIndexed(s.cmd, draw.indexCount, draw.instanceCount,
                     draw.firstIndex, 0, draw.firstInstance);
  }
  void endLabel() {
    if (labelActive) {
      p.endDebugLabel(s.cmd);
      labelActive = false;
    }
  }
  void labelPass(const char *name) {
    if (!p.beginDebugLabel)
      return;
    endLabel();
    VkDebugUtilsLabelEXT label{VK_STRUCTURE_TYPE_DEBUG_UTILS_LABEL_EXT};
    label.pLabelName = name;
    label.color[0] = .2f;
    label.color[1] = .6f;
    label.color[2] = .9f;
    label.color[3] = 1;
    p.beginDebugLabel(s.cmd, &label);
    labelActive = true;
  }
  VkPipeline recordRegional(bool deferred);
  void recordRegionalIdentity();
#ifdef OVR_VULKAN_MESH
  void recordRegionalMeshIdentity();
#endif
  void recordCameraVisibility();
  // A camera-visible dome goes under the finished color pass when no Lit
  // surface resolve draws it (Fast Diffuse, scenes without geometry, and the
  // provisional preview resolve, surface_preview.frag, which leaves pixels
  // without a surface black until the full resolve compiles).
  bool domeVisible() const {
    return lighting.environmentDiffuseRadiance[3] > .5f &&
           lighting.environmentControl[0] >= 0;
  }
  // Camera-visible emitters always go under; with them the dome does too,
  // since the Lit resolve would otherwise cover them (frame_submission.cpp).
  bool domeUnder() const {
    if (depthOnly || !p.domeBackground)
      return false;
    return p.lights.cameraEmitters > 0 || (domeVisible() && (!surfaceResolve || previewSurface));
  }
  // Disjoint query scopes: no nested pipeline-statistics queries. Read only
  // queries actually issued by this slot after its ordinary frame fence.
  // Color's aggregate is reconstructed from disjoint pieces. Queries begun
  // inside dynamic rendering also end there; outside queries never end inside.
  void beginRasterPass(uint32_t index) {
    if (p.rasterQueries && p.profileRasterPasses) {
      vkCmdBeginQuery(s.cmd, p.rasterQueries,
                     slot * p.rasterQueriesPerFrame() + index, 0);
      s.rasterPassMask |= 1u << index;
    }
  }
  void endRasterPass(uint32_t index) {
    if (p.rasterQueries && p.profileRasterPasses)
      vkCmdEndQuery(s.cmd, p.rasterQueries,
                   slot * p.rasterQueriesPerFrame() + index);
  }
  void recordSurfaceIdentity();
  void stampPass(uint32_t index) {
    if (p.timestampsPerFrame == Impl::profileTimestampCount)
      vkCmdWriteTimestamp2(s.cmd, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,
                           p.queries, queryBase + index);
  }
  void recordAreaVisibility();
  void begin();
  void recordEnvironmentAndClusters();
  void recordDiffuseUpdate();
  void recordShadows();
  void recordReceivers();
  void recordAo();
  void recordAoGeometry();
  void copyIdentityDepthForAo();
  void recordColor();
  void recordOutput();
};
} // namespace ovr
