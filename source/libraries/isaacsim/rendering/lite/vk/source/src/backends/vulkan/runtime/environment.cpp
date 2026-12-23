// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment_field_comp.h"
#include "environment_sampling_comp.h"
#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::destroyFieldHierarchy() -> void {
  auto &f = environmentField;
  for (auto &view : f.mipViews) {
    if (view)
      vkDestroyImageView(device, view, nullptr);
    view = {};
  }
  destroy(f.depthBounds);
  f.mipCount = f.resolution = 0;
}

auto VulkanBackend::Impl::destroyEnvironmentField() -> void {
  auto &f = environmentField;
  destroyDepthTarget(f.depth);
  destroyDepthTarget(f.sourceDepth);
  destroyDepthTarget(f.staticDepth);
  destroyDepthTarget(f.sourceStaticDepth);
  destroyFieldHierarchy();
  destroy(f.placeholder);
  destroy(f.boundsPlaceholder);
  destroy(f.parameters);
  destroy(f.sampling);
  if (f.occlusionPipeline)
    vkDestroyPipeline(device, f.occlusionPipeline, nullptr);
  if (f.occlusionPipelineLayout)
    vkDestroyPipelineLayout(device, f.occlusionPipelineLayout, nullptr);
  if (f.occlusionPool)
    vkDestroyDescriptorPool(device, f.occlusionPool, nullptr);
  if (f.occlusionLayout)
    vkDestroyDescriptorSetLayout(device, f.occlusionLayout, nullptr);
  if (f.samplingPipeline)
    vkDestroyPipeline(device, f.samplingPipeline, nullptr);
  if (f.pipeline)
    vkDestroyPipeline(device, f.pipeline, nullptr);
  if (f.pool)
    vkDestroyDescriptorPool(device, f.pool, nullptr);
  if (f.layout)
    vkDestroyDescriptorSetLayout(device, f.layout, nullptr);
  if (f.sampler)
    vkDestroySampler(device, f.sampler, nullptr);
}

auto VulkanBackend::Impl::fieldDescriptors() -> void {
  environmentCaptureChanges.boundImages = {};
  auto &f = environmentField;
  const unsigned shadingBegin = frameCount + unsigned(f.computeSets.size());
  for (unsigned setIndex = 0;
       setIndex < shadingBegin + (environmentMoments ? frameCount : 0);
       ++setIndex) {
    const bool shading = setIndex >= shadingBegin;
    const bool frame = setIndex < frameCount || shading;
    const unsigned frameIndex = shading ? setIndex - shadingBegin : setIndex;
    const auto destination = shading ? slots[frameIndex].environmentShadingSet
                             : frame ? slots[frameIndex].environmentSet
                                     : f.computeSets[setIndex - frameCount];
    const unsigned mip = frame ? 0 : setIndex - frameCount;
    const bool valid = mip < f.mipCount;
    std::array<VkDescriptorImageInfo, 5> images{
        {{depthSampler,
          f.depth.image.view ? f.depth.image.view : f.placeholder.view,
          f.depth.image.view ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                             : VK_IMAGE_LAYOUT_GENERAL},
         {f.sampler,
          f.depthBounds.view ? f.depthBounds.view : f.boundsPlaceholder.view,
          f.depthBounds.view ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
                             : VK_IMAGE_LAYOUT_GENERAL},
         {VK_NULL_HANDLE, valid ? f.mipViews[mip] : f.boundsPlaceholder.view,
          VK_IMAGE_LAYOUT_GENERAL},
         {VK_NULL_HANDLE,
          valid && mip ? f.mipViews[mip - 1] : f.boundsPlaceholder.view,
          VK_IMAGE_LAYOUT_GENERAL},
         {depthSampler,
          f.sourceDepth.image.view ? f.sourceDepth.image.view
                                   : f.placeholder.view,
          f.sourceDepth.image.view ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                                   : VK_IMAGE_LAYOUT_GENERAL}}};
    if (shading)
      images[4] = environmentMoments->sampled();
    // The hierarchy shader uses only images; its dummy UBO is immutable.
    VkDescriptorBufferInfo bufferInfo{
        frame ? slots[frameIndex].environmentParameters.handle
              : f.parameters.handle,
        0, sizeof(FieldUpload)};
    VkDescriptorBufferInfo samplingInfo{f.sampling.handle, 0, VK_WHOLE_SIZE};
    std::array<VkWriteDescriptorSet, 10> writes{};
    constexpr unsigned bindings[]{0, 1, 3, 4, 5, 6, 2};
    for (unsigned i = 0; i < 7; ++i) {
      auto &w = writes[i];
      w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
      w.dstSet = destination;
      w.dstBinding = bindings[i];
      w.descriptorCount = 1;
      w.descriptorType = (i < 2 || i == 6)
                             ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                         : i == 2 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                         : i == 5 ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER
                                  : VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
      if (i == 2)
        w.pBufferInfo = &bufferInfo;
      else if (i == 5)
        w.pBufferInfo = &samplingInfo;
      else
        w.pImageInfo = &images[i == 6 ? 4 : i < 2 ? i : i - 1];
    }
    VkDescriptorImageInfo probeImages[2]{};
    VkDescriptorBufferInfo probeState{};
    if (environmentProbes) {
      probeImages[0] = environmentProbes->sampled();
      probeImages[1] = environmentProbes->storage();
      for (unsigned i = 0; i < 2; ++i) {
        auto &w = writes[7 + i];
        w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        w.dstSet = destination;
        w.dstBinding = 7 + i;
        w.descriptorCount = 1;
        w.descriptorType = i ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                             : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w.pImageInfo = &probeImages[i];
      }
      probeState = environmentProbes->state();
      auto &w = writes[9];
      w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      w.dstSet = destination;
      w.dstBinding = 9;
      w.descriptorCount = 1;
      w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      w.pBufferInfo = &probeState;
    }
    vkUpdateDescriptorSets(device, environmentProbes ? 10 : 7, writes.data(), 0,
                           nullptr);
  }
}

auto VulkanBackend::Impl::initEnvironmentField() -> void {
  auto &f = environmentField;
  constexpr auto stages =
      VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
  VkDescriptorSetLayoutBinding bindings[]{
      {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, stages, nullptr},
      {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, stages, nullptr},
      {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, stages, nullptr},
      {3, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1,
       stages | VK_SHADER_STAGE_VERTEX_BIT, nullptr},
      {4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {5, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {6, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
       stages | VK_SHADER_STAGE_VERTEX_BIT, nullptr},
      {7, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, stages, nullptr},
      {8, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr},
      {9, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
       nullptr}};
  VkDescriptorSetLayoutCreateInfo create{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  create.bindingCount = environmentProbeRequested ? 10 : 7;
  create.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &create, nullptr, &f.layout));
  const uint32_t setCount =
      frameCount + 8 + (environmentPlaneMomentsRequested ? frameCount : 0);
  VkDescriptorPoolSize sizes[]{
      {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
       (environmentProbeRequested ? 4u : 3u) * setCount},
      {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, setCount},
      {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
       (environmentProbeRequested ? 3u : 2u) * setCount},
      {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
       (environmentProbeRequested ? 2u : 1u) * setCount}};
  VkDescriptorPoolCreateInfo poolInfo{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  poolInfo.maxSets = setCount;
  poolInfo.poolSizeCount = 4;
  poolInfo.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(device, &poolInfo, nullptr, &f.pool));
  VkDescriptorSetAllocateInfo allocate{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
  allocate.descriptorPool = f.pool;
  allocate.descriptorSetCount = 1;
  allocate.pSetLayouts = &f.layout;
  for (auto &slot : slots) {
    check(vkAllocateDescriptorSets(device, &allocate, &slot.environmentSet));
    if (environmentPlaneMomentsRequested)
      check(vkAllocateDescriptorSets(device, &allocate,
                                     &slot.environmentShadingSet));
    buffer(slot.environmentParameters, sizeof(FieldUpload),
           VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
    std::memset(slot.environmentParameters.mapped, 0, sizeof(FieldUpload));
  }
  for (auto &set : f.computeSets)
    check(vkAllocateDescriptorSets(device, &allocate, &set));
  VkSamplerCreateInfo samplerInfo{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
  samplerInfo.magFilter = samplerInfo.minFilter = VK_FILTER_NEAREST;
  samplerInfo.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
  samplerInfo.maxLod = VK_LOD_CLAMP_NONE;
  samplerInfo.addressModeU = samplerInfo.addressModeV =
      samplerInfo.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  check(vkCreateSampler(device, &samplerInfo, nullptr, &f.sampler));
  buffer(f.parameters, sizeof(FieldUpload), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
         true);
  std::memset(f.parameters.mapped, 0, sizeof(FieldUpload));
  image(f.placeholder, VK_FORMAT_R32_SFLOAT, VK_IMAGE_USAGE_SAMPLED_BIT,
        VK_IMAGE_ASPECT_COLOR_BIT, 1, 1, 1, VK_SAMPLE_COUNT_1_BIT, 1);
  image(f.boundsPlaceholder, VK_FORMAT_R32_UINT,
        VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT,
        VK_IMAGE_ASPECT_COLOR_BIT, 1, 1, 1, VK_SAMPLE_COUNT_1_BIT, 1);
  buffer(f.sampling, 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
  std::memset(f.sampling.mapped, 0, 16);
  if (environmentProbeRequested)
    environmentProbes = std::make_unique<detail::EnvironmentProbeGrid>(
        physical, device, environmentProbeAxis, f.selective,
        !diffuseIrradianceOptions);
  if (environmentPlaneMomentsRequested) {
    environmentMoments =
        std::make_unique<detail::EnvironmentDepthMoments>(physical, device);
    environmentMoments->prepare(1, 1, f.placeholder.view,
                                VK_IMAGE_LAYOUT_GENERAL);
  }
  fieldDescriptors();
  const auto cmd = slots[0].cmd;
  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  check(vkBeginCommandBuffer(cmd, &begin));
  if (environmentProbes)
    environmentProbes->initialize(cmd);
  if (environmentMoments)
    environmentMoments->initialize(cmd);
  for (const auto placeholder :
       {f.placeholder.handle, f.boundsPlaceholder.handle})
    barrier(cmd, placeholder, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
            VK_PIPELINE_STAGE_2_NONE, 0,
            VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_READ_BIT, 0, 1, 1);
  check(vkEndCommandBuffer(cmd));
  check(vkResetFences(device, 1, &slots[0].fence));
  VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  submit.commandBufferCount = 1;
  submit.pCommandBuffers = &cmd;
  check(submitQueue(submit, slots[0].fence));
  check(vkWaitForFences(device, 1, &slots[0].fence, VK_TRUE, UINT64_MAX));
  if (environmentMoments)
    environmentMoments->submitted();
}

auto VulkanBackend::Impl::makeEnvironmentDepth(uint32_t resolution,
                                               uint32_t layers, bool transfer)
    -> DepthTarget {
  DepthTarget target{{}, {}, resolution, resolution, layers, false};
  try {
    image(target.image, VK_FORMAT_D32_SFLOAT,
          VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
              VK_IMAGE_USAGE_SAMPLED_BIT |
              (transfer ? (VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                           VK_IMAGE_USAGE_TRANSFER_DST_BIT)
                        : 0),
          VK_IMAGE_ASPECT_DEPTH_BIT, resolution, resolution, 1,
          VK_SAMPLE_COUNT_1_BIT, layers);
    target.layers.resize(layers);
    for (uint32_t layer = 0; layer < layers; ++layer) {
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image = target.image.handle;
      view.viewType = VK_IMAGE_VIEW_TYPE_2D;
      view.format = VK_FORMAT_D32_SFLOAT;
      view.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, layer, 1};
      check(vkCreateImageView(device, &view, nullptr, &target.layers[layer]));
    }
  } catch (...) {
    destroyDepthTarget(target);
    throw;
  }
  return target;
}

auto VulkanBackend::Impl::prepareEnvironmentField(uint32_t resolution,
                                                  uint32_t layers) -> void {
  auto &f = environmentField;
  if (f.depth.image.handle && f.depth.width == resolution &&
      f.depth.count == layers && f.resolution == resolution && f.pipeline)
    return;
  // Only allocation/descriptor replacement retires the queue. Ordinary scene
  // edits overwrite these private images in the frame command stream.
  check(waitDeviceIdle());
  f.initialized = false;
  f.sourceReady = false;
  // Keep the allocation fast path invalid if a later replacement fails.
  destroyFieldHierarchy();
  destroyDepthTarget(f.depth);
  f.depth = {};
  destroyDepthTarget(f.staticDepth);
  f.staticDepth = {};
  f.staticUpdated = false;
  // This private target supports seeding from static depth. Public pooled
  // snapshots do not promise TRANSFER_DST usage and cannot substitute for it.
  f.depth = makeEnvironmentDepth(resolution, layers);
  if (environmentMoments)
    environmentMoments->prepare(resolution, layers, f.depth.image.view);
  if (!f.pipeline) {
    VkShaderModule shader{};
    VkShaderModuleCreateInfo module{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    module.codeSize = sizeof(environment_field_comp_spv);
    module.pCode = environment_field_comp_spv;
    check(vkCreateShaderModule(device, &module, nullptr, &shader));
    VkComputePipelineCreateInfo compute{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    compute.layout = layout;
    compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    compute.stage.module = shader;
    compute.stage.pName = "main";
    const auto status = vkCreateComputePipelines(
        device, VK_NULL_HANDLE, 1, &compute, nullptr, &f.pipeline);
    vkDestroyShaderModule(device, shader, nullptr);
    check(status);
  }
  {
    const auto resolution = f.depth.width;
    if (resolution < 2 || resolution > 256 || (resolution & (resolution - 1)) ||
        f.depth.height != resolution)
      throw std::logic_error("Invalid environment hierarchy dimensions");
    const uint32_t mipCount = std::bit_width(resolution) - 1;
    image(f.depthBounds, VK_FORMAT_R32_UINT,
          VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, resolution / 2, resolution / 2, mipCount,
          VK_SAMPLE_COUNT_1_BIT, f.depth.count);
    for (unsigned mip = 0; mip < mipCount; ++mip) {
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image = f.depthBounds.handle;
      view.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
      view.format = VK_FORMAT_R32_UINT;
      view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, mip, 1, 0,
                               f.depth.count};
      check(vkCreateImageView(device, &view, nullptr, &f.mipViews[mip]));
    }
    f.mipCount = mipCount;
    f.resolution = resolution;
  }
  fieldDescriptors();
}

auto VulkanBackend::Impl::recordGpuEnvironmentCapture(
    Slot &slot, const FieldParameters &parameters,
    InstanceView instances, std::span<const Draw> draws,
    std::span<const VkRect2D> regions) -> bool {
  if (!gpuCaptureRequested || !slot.gpuEnvironmentCaptureActive)
    return false;
  if (!captureWork) {
    // Automatic capture is needed only when caster records change. Keep its
    // pipelines and private work storage out of camera-only and diffuse-only
    // initialization. All work still consumes the ordinary Draw/Instance data.
    try {
      captureWork = std::make_unique<detail::CaptureWork>(
          physical, device, textureLayout, splitVertices);
    } catch (const VulkanError &error) {
      if (error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
          error.result != VK_ERROR_OUT_OF_HOST_MEMORY)
        throw;
      gpuCaptureRequested = false;
      return false;
    } catch (const std::bad_alloc &) {
      gpuCaptureRequested = false;
      return false;
    }
  }
  auto &f = environmentField;
  const unsigned index = unsigned(&slot - slots);
  try {
    const char *drawCull = std::getenv("OVR_CAPTURE_REGION_DRAW_CULL");
    const uint32_t extent =
        drawCull && std::strcmp(drawCull, "0") == 0 ? 0 : f.depth.width;
    if (!captureWork->prepare(
            index, draws, instances, slot.instanceUpdates.changedRanges(),
            shadowScene.dynamicInstances, slot.instances.handle,
            parameters.matrices, parameters.origin, regions, extent,
            materialBlending(), materialSnapshot && materialSnapshot->common))
      return false;
  } catch (const VulkanError &error) {
    if (gpuCaptureExplicit || (error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
                               error.result != VK_ERROR_OUT_OF_HOST_MEMORY))
      throw;
    captureWork->invalidate(index);
    gpuCaptureRequested = false;
    return false;
  } catch (const std::bad_alloc &) {
    captureWork->invalidate(index);
    return false;
  }
  const auto total = captureWork->renderable(index),
             moving = captureWork->moving(index);
  bool useStatic = f.reuseStatic && moving && moving < total;
  const bool matricesChanged =
      std::memcmp(&parameters, &f.staticPrepared, sizeof(parameters)) != 0;
  const bool rebuildStatic = !f.staticDepth.ready ||
                             f.staticRevision != shadowScene.staticRevision ||
                             matricesChanged;
  f.staticUpdated = false;
  if (useStatic && !f.staticDepth.image.handle) {
    try {
      f.staticDepth = makeEnvironmentDepth(f.depth.width, f.depth.count);
    } catch (const VulkanError &error) {
      if (error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
          error.result != VK_ERROR_OUT_OF_HOST_MEMORY)
        throw;
      f.reuseStatic = useStatic = false;
    } catch (const std::bad_alloc &) {
      f.reuseStatic = useStatic = false;
    }
  }
  const DepthCaptureRequest request{f.depth.width,
                                    f.depth.height,
                                    parameters.matrices,
                                    instances.records(),
                                    draws,
                                    instances.transforms(),
                                    instances.transformSource()};
  const auto record = [&](DepthTarget &target,
                          detail::CaptureWork::Partition partition,
                          const DepthTarget *seed,
                          std::span<const VkRect2D> dirty) {
    recordCaptureTargetPasses(
        slot.cmd, target, request, seed, dirty,
        [&](const auto &recordLayerPass) {
          const auto batches = captureWork->batches(index);
          for (size_t batchIndex = 0; batchIndex < batches.size();
               ++batchIndex) {
            const auto batch = batches[batchIndex];
            captureWork->recordBatch(slot.cmd, index, partition, batchIndex);
            if (indexCount)
              captureWork->bind(slot.cmd, index, sceneTextureSet(),
                                vertices.handle, indices.handle, vertexCount);
            for (uint32_t layer = batch.firstView;
                 layer < batch.firstView + batch.viewCount; ++layer)
              recordLayerPass(layer, [&](uint32_t view) {
                if (indexCount)
                  captureWork->draw(slot.cmd, index, view,
                                    parameters.matrices[view]);
              });
          }
        });
  };
  if (useStatic && rebuildStatic) {
    record(f.staticDepth, detail::CaptureWork::Partition::Static, nullptr, {});
    f.staticUpdated = true;
  }
  record(f.depth,
         useStatic ? detail::CaptureWork::Partition::Dynamic
                   : detail::CaptureWork::Partition::All,
         useStatic ? &f.staticDepth : nullptr, regions);
  captureWork->recordStatistics(slot.cmd, index, serial + 1);
  // Binding capture's private set zero disturbs the renderer's higher sets.
  // Restore the environment set used by source depth and subsequent shading.
  vkCmdBindDescriptorSets(slot.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 2,
                          1, &slot.environmentSet, 0, nullptr);
  if (timestampsPerFrame == profileTimestampCount)
    std::fprintf(
        stderr,
        "OVRENVFIELD serial=%llu gpu-work=1 reuse=%d static-rebuilt=%d "
        "static-parameters-changed=%d draws=%zu dynamic=%zu batches=%zu "
        "command-bytes=%llu\n",
        static_cast<unsigned long long>(serial + 1), int(useStatic),
        int(f.staticUpdated), int(matricesChanged), total, moving,
        captureWork->batches(index).size(),
        static_cast<unsigned long long>(captureWork->commandStorageBytes(index)));
  return true;
}

auto VulkanBackend::Impl::recordEnvironmentCaptureLegacy(
    Slot &slot, const FieldParameters &parameters,
    InstanceView instances, std::span<const Draw> draws,
    std::span<const VkRect2D> regions) -> void {
  auto &f = environmentField;
  // Keep subtraction in double precision before writing relative float
  // transforms. Subtracting absolute world coordinates in a vertex shader
  // would lose precision in large-origin scenes.
  std::vector<Instance> relative(instances.records().begin(), instances.records().end());
  for (size_t i = 0; i < relative.size(); ++i) {
    auto &instance = relative[i];
    instance.transform = instances.transform(i);
    for (unsigned col = 0; col < 4; ++col)
      for (unsigned row = 0; row < 3; ++row)
        instance.transform[col * 4 + row] = float(
            double(instance.transform[col * 4 + row]) -
            double(parameters.origin[row]) * instance.transform[col * 4 + 3]);
  }
  // Positive-depth environment projections reverse the camera winding.
  std::vector<Draw> captureDraws(draws.begin(), draws.end());
  for (auto &draw : captureDraws)
    draw.frontFaceClockwise = !draw.frontFaceClockwise;
  const DepthCaptureRequest request{f.depth.width, f.depth.height,
                                    parameters.matrices, relative,
                                    captureDraws};
  detail::DepthCaptureScene scene(request, indexCount, textureCount,
                                  materialKinds(), materialBlending());
  const auto cmd = slot.cmd;
  const auto dynamic = [&](const auto &item) {
    const auto index = item.draw.firstInstance;
    return index >= shadowScene.dynamicInstances.size() ||
           shadowScene.dynamicInstances[index];
  };
  const auto moving =
      std::count_if(scene.draws.begin(), scene.draws.end(), dynamic);
  bool useStatic =
      f.reuseStatic && moving && size_t(moving) < scene.draws.size();
  const bool matricesChanged =
      std::memcmp(&parameters, &f.staticPrepared, sizeof(parameters)) != 0;
  const bool rebuildStatic = !f.staticDepth.ready ||
                             f.staticRevision != shadowScene.staticRevision ||
                             matricesChanged;
  f.staticUpdated = false;
  const size_t totalDraws = scene.draws.size();
  std::optional<detail::DepthCaptureScene> staticScene;
  CapturePlan staticPlan;
  if (useStatic) {
    try {
      if (!f.staticDepth.image.handle)
        f.staticDepth = makeEnvironmentDepth(f.depth.width, f.depth.count);
      if (rebuildStatic) {
        staticScene.emplace(scene);
        std::erase_if(staticScene->draws, dynamic);
        staticPlan =
            prepareDepthCapture(request, *staticScene,
                                slot.environmentStaticCapture, slot.materials);
      }
    } catch (const VulkanError &error) {
      if (error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
          error.result != VK_ERROR_OUT_OF_HOST_MEMORY)
        throw;
      // Optional reuse must not make a render fail solely because its extra
      // depth target or command storage does not fit. Nothing was recorded yet.
      f.reuseStatic = useStatic = false;
    } catch (const std::bad_alloc &) {
      f.reuseStatic = useStatic = false;
    }
    if (!useStatic) {
      staticScene.reset();
      // This slot is retired and no static commands were recorded. Release
      // optional scratch before preparing the original full-scene path.
      destroy(slot.environmentStaticCapture.instances);
      destroy(slot.environmentStaticCapture.indirect);
      slot.environmentStaticCapture = {};
      if (!f.staticDepth.ready) {
        destroyDepthTarget(f.staticDepth);
        f.staticDepth = {};
      }
    }
  }
  if (useStatic)
    std::erase_if(scene.draws,
                  [&](const auto &item) { return !dynamic(item); });
  const auto plan = prepareDepthCapture(request, scene, slot.environmentCapture,
                                        slot.materials);
  const bool cull = useStatic && f.occlude &&
                    prepareEnvironmentOcclusion(slot, request, scene, plan);
  if (useStatic && rebuildStatic) {
    recordDepthCapture(cmd, f.staticDepth, request, *staticScene,
                       slot.environmentStaticCapture, staticPlan, nullptr, {},
                       slot.materials);
    f.staticUpdated = true;
  }
  if (cull)
    recordEnvironmentOcclusion(slot);
  recordDepthCapture(cmd, f.depth, request, scene, slot.environmentCapture,
                     plan, useStatic ? &f.staticDepth : nullptr, regions,
                     slot.materials);
  if (timestampsPerFrame == profileTimestampCount)
    std::fprintf(stderr,
                 "OVRENVFIELD serial=%llu reuse=%d static-rebuilt=%d "
                 "static-parameters-changed=%d draws=%zu dynamic=%zu\n",
                 static_cast<unsigned long long>(serial + 1), int(useStatic),
                 int(f.staticUpdated), int(matricesChanged), totalDraws,
                 size_t(moving));
}

auto VulkanBackend::Impl::recordSoftwareEnvironmentCapture(
    Slot &slot, const FieldParameters &parameters,
    std::span<const VkRect2D> regions) -> void {
  auto &f = environmentField;
  if (!softwareDepthCapture || !softwareScene || !f.depth.ready ||
      regions.size() != f.depth.count)
    throw std::logic_error(
        "Software environment capture requires a ready depth atlas");
  const auto cmd = slot.cmd;
  const auto index = unsigned(&slot - slots);
  barrier(cmd, f.depth.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
          VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
          0, 1, f.depth.count);
  uint32_t views = 0;
  uint64_t pixels = 0;
  for (uint32_t layer = 0; layer < f.depth.count; ++layer) {
    const auto &region = regions[layer];
    if (!region.extent.width || !region.extent.height)
      continue;
    softwareDepthCapture->record(cmd, softwareScene->descriptors(index),
                                 sceneTextureSet(), f.depth.layers[layer],
                                 f.depth.width, f.depth.height, region,
                                 inverse(parameters.matrices[layer]));
    ++views;
    pixels += uint64_t(region.extent.width) * region.extent.height;
  }
  barrier(cmd, f.depth.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
          VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, 0, 1, f.depth.count);
  const VkRect2D full{{0, 0}, {f.depth.width, f.depth.height}};
  vkCmdSetScissor(cmd, 0, 1, &full);
  const VkDescriptorSet restore[]{slot.lightingSet, sceneTextureSet(),
                                  slot.environmentSet};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 3,
                          restore, 0, nullptr);
  f.staticUpdated = false;
  if (timestampsPerFrame == profileTimestampCount)
    std::fprintf(stderr, "OVRENVSOFTWARE serial=%llu views=%u pixels=%llu\n",
                 static_cast<unsigned long long>(serial + 1), views,
                 static_cast<unsigned long long>(pixels));
}

auto VulkanBackend::Impl::recordEnvironmentField(
    Slot &slot, const FieldParameters &parameters,
    InstanceView instances, std::span<const Draw> draws,
    std::span<const VkRect2D> regions, bool software) -> void {
  if (software)
    recordSoftwareEnvironmentCapture(slot, parameters, regions);
  else if (!recordGpuEnvironmentCapture(slot, parameters, instances, draws,
                                        regions))
    recordEnvironmentCaptureLegacy(slot, parameters, instances, draws, regions);
  auto &f = environmentField;
  const auto cmd = slot.cmd;
  if (timestampsPerFrame == profileTimestampCount) {
    uint64_t pixels = 0;
    uint32_t views = 0;
    if (regions.empty()) {
      views = f.depth.count;
      pixels = uint64_t(views) * f.depth.width * f.depth.height;
    } else
      for (const auto &r : regions) {
        pixels += uint64_t(r.extent.width) * r.extent.height;
        views += r.extent.width && r.extent.height;
      }
    std::fprintf(stderr,
                 "OVRENVCAPTURE serial=%llu selective=%u views=%u pixels=%llu "
                 "possible_pixels=%llu\n",
                 static_cast<unsigned long long>(serial + 1),
                 unsigned(!regions.empty()), views,
                 static_cast<unsigned long long>(pixels),
                 static_cast<unsigned long long>(
                     uint64_t(f.depth.count) * f.depth.width * f.depth.height));
  }
  barrier(cmd, f.depthBounds.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          f.initialized ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
                        : VK_IMAGE_LAYOUT_UNDEFINED,
          VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, 0, f.mipCount, f.depth.count);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, f.pipeline);
  for (uint32_t mip = 0; mip < f.mipCount; ++mip) {
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 2, 1,
                            &f.computeSets[mip], 0, nullptr);
    vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_COMPUTE_BIT, 80,
                       sizeof(mip), &mip);
    const uint32_t extent = (f.resolution / 2) >> mip;
    vkCmdDispatch(cmd, (extent + 7) / 8, (extent + 7) / 8, f.depth.count);
    barrier(cmd, f.depthBounds.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_STORAGE_READ_BIT, mip, 1, f.depth.count);
  }
  barrier(cmd, f.depthBounds.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, 0, f.mipCount, f.depth.count);
  if (environmentMoments) {
    environmentMoments->record(cmd, regions);
    if (timestampsPerFrame == profileTimestampCount)
      std::fprintf(
          stderr, "OVRENVMOMENTS serial=%llu views=%u side=%u bytes=%llu\n",
          static_cast<unsigned long long>(serial + 1), f.depth.count,
          f.depth.width,
          static_cast<unsigned long long>(environmentMoments->bytes()));
  }
}

auto VulkanBackend::Impl::prepareEnvironmentSampling(
    const Lighting &lighting, const FieldParameters &parameters,
    bool fieldRefresh, InstanceView instances,
    std::span<const Draw> draws) -> void {
  auto &f = environmentField;
  f.sourceRebuild = false;
  f.sourceReuseActive = f.sourceStaticRebuild = f.sourceStaticUpdated = false;
  f.sourceStaticDraws.clear();
  f.sourceDynamicDraws.clear();
  f.requestedSources = {int(lighting.environmentDiffuseRadiance[0] >= 0
                                ? lighting.environmentDiffuseRadiance[0]
                                : lighting.environmentControl[0]),
                        int(lighting.environmentControl[0])};
  f.samplingActive = false;
  for (int source : f.requestedSources)
    f.samplingActive |=
        textureDimensions.at(size_t(source)) != std::array<uint32_t, 2>{1, 1};
  if (!f.samplingActive)
    return;
  if (!f.samplingAllocated) {
    // Replacing descriptor storage is rare and must wait for prior readers.
    check(waitDeviceIdle());
    Buffer storage;
    buffer(storage, 2ull * OVR_ENVIRONMENT_SOURCE_STRIDE * 16,
           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
    destroy(f.sampling);
    f.sampling = storage;
    f.samplingAllocated = true;
    fieldDescriptors();
  }
  if (!f.samplingPipeline) {
    VkShaderModule shader{};
    VkShaderModuleCreateInfo module{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    module.codeSize = sizeof(environment_sampling_comp_spv);
    module.pCode = environment_sampling_comp_spv;
    check(vkCreateShaderModule(device, &module, nullptr, &shader));
    VkComputePipelineCreateInfo compute{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    compute.layout = layout;
    compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    compute.stage.module = shader;
    compute.stage.pName = "main";
    const auto result = vkCreateComputePipelines(
        device, VK_NULL_HANDLE, 1, &compute, nullptr, &f.samplingPipeline);
    vkDestroyShaderModule(device, shader, nullptr);
    check(result);
  }
  f.sourceRebuild = fieldRefresh || !f.sourceReady || !f.samplingReady ||
                    f.samplingSources != f.requestedSources ||
                    f.sourceRevision != shadowScene.revision ||
                    f.sourceRotation != lighting.environmentRotation;
  // Ray visibility consumes the same importance samples, without depth views.
  if (rayVisibilityRequested)
    return;
  if (!f.sourceRebuild)
    return;
  constexpr unsigned resolution = 256,
                     layers = 2 * OVR_ENVIRONMENT_IMPORTANCE_SAMPLES;
  if (!f.sourceDepth.image.handle) {
    check(waitDeviceIdle());
    f.sourceDepth =
        makeEnvironmentDepth(resolution, layers, f.reuseSourceStatic);
    fieldDescriptors();
  }
  // Reuse ordinary depth-writing and winding rules. The GPU projections cover
  // the entire geometry bounds, so no CPU per-view frustum test is necessary.
  detail::DepthCaptureScene scene(
      {resolution, resolution, std::span(parameters.matrices.data(), 1),
       instances.records(), draws, instances.transforms(), instances.transformSource()},
      indexCount, textureCount, materialKinds(), materialBlending());
  f.sourceDraws.clear();
  scene.visit([](size_t) { return false; },
              [&](const auto &item) { f.sourceDraws.push_back(item); });
  const auto dynamic = [&](const auto &item) {
    const auto index = item.draw.firstInstance;
    return index >= shadowScene.dynamicInstances.size() ||
           shadowScene.dynamicInstances[index];
  };
  const auto moving =
      f.reuseSourceStatic
          ? std::count_if(scene.draws.begin(), scene.draws.end(), dynamic)
          : 0;
  if (f.reuseSourceStatic && moving && size_t(moving) < scene.draws.size()) {
    // The GPU source matrices depend on the HDR CDF, source rotation, capture
    // bounds and rebasing origin. A full parameter comparison is deliberately
    // conservative. Scene staticRevision includes topology, vertex uploads,
    // opacity resources and the first edit that moves a static instance into
    // the dynamic partition. Texture upload also invalidates samplingReady.
    f.sourceStaticRebuild =
        !f.sourceStaticDepth.ready || !f.samplingReady ||
        f.sourceStaticRevision != shadowScene.staticRevision ||
        f.sourceStaticSources != f.requestedSources ||
        f.sourceStaticRotation != lighting.environmentRotation ||
        std::memcmp(&parameters, &f.sourceStaticPrepared, sizeof(parameters)) !=
            0;
    try {
      if (!f.sourceStaticDepth.image.handle)
        f.sourceStaticDepth = makeEnvironmentDepth(resolution, layers);
      // Partition the one-instance items before visit coalesces them. A single
      // input draw can contain both static and dynamic instances.
      if (f.sourceStaticRebuild)
        scene.visit(
            [&](size_t i) { return dynamic(scene.draws[i]); },
            [&](const auto &item) { f.sourceStaticDraws.push_back(item); });
      scene.visit(
          [&](size_t i) { return !dynamic(scene.draws[i]); },
          [&](const auto &item) { f.sourceDynamicDraws.push_back(item); });
      f.sourceReuseActive = true;
    } catch (const VulkanError &error) {
      if (error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
          error.result != VK_ERROR_OUT_OF_HOST_MEMORY)
        throw;
      f.reuseSourceStatic = false;
    } catch (const std::bad_alloc &) {
      f.reuseSourceStatic = false;
    }
    if (!f.sourceReuseActive) {
      // No optional commands were recorded. Keep a previously submitted target
      // alive for pending queue readers; release only an unpublished
      // allocation.
      f.sourceStaticDraws.clear();
      f.sourceDynamicDraws.clear();
      if (!f.sourceStaticDepth.ready) {
        destroyDepthTarget(f.sourceStaticDepth);
        f.sourceStaticDepth = {};
      }
    }
  }
  auto &variants = materialPipelines(materialSnapshot);
  auto &sourcePipelines = variants.environmentSourcePipelines;
  if (!sourcePipelines.opaque)
    createPipelines(variants, false, false, false, false, VK_SAMPLE_COUNT_1_BIT,
                    false, false, true);
  if (!sourcePipelines.opacity &&
      std::any_of(f.sourceDraws.begin(), f.sourceDraws.end(),
                  [](const auto &item) { return item.opacity; }))
    createPipelines(variants, true, false, false, false, VK_SAMPLE_COUNT_1_BIT,
                    false, false, true);
}

auto VulkanBackend::Impl::recordEnvironmentSampling(VkCommandBuffer cmd,
                                                    VkDescriptorSet lightingSet,
                                                    VkDescriptorSet fieldSet)
    -> void {
  auto &f = environmentField;
  // Directions, radiance, PDFs and projection matrices change only with the
  // source-depth inputs already tracked by prepareEnvironmentSampling.
  if (!f.samplingActive || !f.sourceRebuild)
    return;
  auto sync = [&](VkPipelineStageFlags2 src, VkAccessFlags2 read,
                  VkPipelineStageFlags2 dst, VkAccessFlags2 write) {
    VkBufferMemoryBarrier2 b{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    b.srcStageMask = src;
    b.srcAccessMask = read;
    b.dstStageMask = dst;
    b.dstAccessMask = write;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.buffer = f.sampling.handle;
    b.offset = 0;
    b.size = VK_WHOLE_SIZE;
    VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dependency.bufferMemoryBarrierCount = 1;
    dependency.pBufferMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &dependency);
  };
  constexpr auto compute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  constexpr auto read = VK_ACCESS_2_SHADER_STORAGE_READ_BIT,
                 write = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  constexpr auto graphics = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                            VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT;
  sync(compute | graphics, read | write, compute, read | write);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, f.samplingPipeline);
  VkDescriptorSet sets[]{lightingSet, sceneTextureSet(), fieldSet};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0, 3,
                          sets, 0, nullptr);
  const bool rebuild =
      !f.samplingReady || f.samplingSources != f.requestedSources;
  if (rebuild)
    f.samplingReady =
        false; // Only publish readiness after queue submission succeeds.
  for (uint32_t phase = rebuild ? 0 : 3; phase < 4; ++phase) {
    vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_COMPUTE_BIT, 80,
                       sizeof(phase), &phase);
    vkCmdDispatch(cmd,
                  phase == 0   ? OVR_ENVIRONMENT_BINS / 64
                  : phase == 2 ? 1
                               : 2,
                  1, 2);
    sync(compute, write, compute | graphics, read | write);
  }
}

auto VulkanBackend::Impl::recordEnvironmentSourceDepth(VkCommandBuffer cmd,
                                                       VkBuffer instanceBuffer, size_t instanceCount)
    -> void {
  auto &f = environmentField;
  const auto &sourcePipelines =
      materialPipelines(materialSnapshot).environmentSourcePipelines;
  if (!f.sourceRebuild)
    return;
  f.sourceReady = false; // Published only after successful queue submission.
  const auto activeLayers = f.requestedSources[0] == f.requestedSources[1]
                                ? uint32_t(OVR_ENVIRONMENT_IMPORTANCE_SAMPLES)
                                : f.sourceDepth.count;
  const auto tests = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                     VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
  const auto shaders = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                       VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  const VkViewport viewport{0,
                            float(f.sourceDepth.height),
                            float(f.sourceDepth.width),
                            -float(f.sourceDepth.height),
                            0,
                            1};
  const VkRect2D area{{0, 0}, {f.sourceDepth.width, f.sourceDepth.height}};
  vkCmdSetViewport(cmd, 0, 1, &viewport);
  vkCmdSetScissor(cmd, 0, 1, &area);
  vkCmdSetDepthBias(cmd, 0, 0, 0);
  if (indexCount) {
    bindSceneVertices(cmd, instanceBuffer, instanceCount);
    vkCmdBindIndexBuffer(cmd, indices.handle, 0, VK_INDEX_TYPE_UINT32);
    const auto sourceTextures = sceneTextureSet();
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 1, 1,
                            &sourceTextures, 0, nullptr);
  }
  const auto record =
      [&](DepthTarget &target,
          std::span<const detail::DepthCaptureScene::Item> sourceDraws,
          bool seeded) {
        const bool staticTarget = &target == &f.sourceStaticDepth;
        const auto priorStages =
            seeded ? VK_PIPELINE_STAGE_2_COPY_BIT
            : target.ready
                ? (staticTarget ? VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT
                                : shaders)
                : VK_PIPELINE_STAGE_2_NONE;
        const auto priorAccess =
            seeded ? VK_ACCESS_2_TRANSFER_WRITE_BIT
            : target.ready
                ? (staticTarget ? (VK_ACCESS_2_MEMORY_READ_BIT |
                                   VK_ACCESS_2_MEMORY_WRITE_BIT)
                                : VK_ACCESS_2_SHADER_SAMPLED_READ_BIT)
                : 0;
        barrier(cmd, target.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                seeded         ? VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL
                : target.ready ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                               : VK_IMAGE_LAYOUT_UNDEFINED,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, priorStages,
                priorAccess, tests,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                0, 1, target.count);
        for (uint32_t layer = 0; layer < activeLayers; ++layer) {
          VkRenderingAttachmentInfo attachment{
              VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
          attachment.imageView = target.layers[layer];
          attachment.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
          attachment.loadOp =
              seeded ? VK_ATTACHMENT_LOAD_OP_LOAD : VK_ATTACHMENT_LOAD_OP_CLEAR;
          attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
          attachment.clearValue.depthStencil = {1, 0};
          VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
          rendering.renderArea = area;
          rendering.layerCount = 1;
          rendering.pDepthAttachment = &attachment;
          vkCmdBeginRendering(cmd, &rendering);
          vkCmdPushConstants(cmd, layout, graphicsPushStages, 64, sizeof(layer),
                             &layer);
          VkPipeline current{};
          for (const auto &item : sourceDraws) {
            const auto pipeline =
                item.opacity ? sourcePipelines.opacity : sourcePipelines.opaque;
            if (pipeline != current) {
              vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
              current = pipeline;
            }
            const auto &draw = item.draw;
            vkCmdSetCullMode(cmd, draw.cullBackFaces ? VK_CULL_MODE_BACK_BIT
                                                     : VK_CULL_MODE_NONE);
            // Positive-depth environment views reverse the camera winding
            // convention.
            vkCmdSetFrontFace(cmd, draw.frontFaceClockwise
                                       ? VK_FRONT_FACE_COUNTER_CLOCKWISE
                                       : VK_FRONT_FACE_CLOCKWISE);
            vkCmdDrawIndexed(cmd, draw.indexCount, draw.instanceCount,
                             draw.firstIndex, 0, draw.firstInstance);
          }
          vkCmdEndRendering(cmd);
        }
        barrier(cmd, target.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL, tests,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT, shaders,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, 0, 1, target.count);
      };
  if (f.sourceReuseActive) {
    if (f.sourceStaticRebuild) {
      record(f.sourceStaticDepth, f.sourceStaticDraws, false);
      f.sourceStaticUpdated = true;
    }
    auto &seed = f.sourceStaticDepth;
    auto &target = f.sourceDepth;
    barrier(cmd, seed.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT, 0, 1,
            seed.count);
    barrier(cmd, target.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            target.ready ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                         : VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, 0, 1,
            target.count);
    VkImageCopy copy{};
    // Equal diffuse/specular source indices consume only the first six layers.
    // Never copy uninitialized pixels from the unused second source's layers.
    copy.srcSubresource =
        copy.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, activeLayers};
    copy.extent = {target.width, target.height, 1};
    vkCmdCopyImage(cmd, seed.image.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                   target.image.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1,
                   &copy);
    barrier(cmd, seed.image.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
            VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT,
            0, 1, seed.count);
    record(target, f.sourceDynamicDraws, true);
  } else
    record(f.sourceDepth, f.sourceDraws, false);
  if (timestampsPerFrame == profileTimestampCount)
    std::fprintf(stderr,
                 "OVRENVSOURCE serial=%llu reuse=%d static-rebuilt=%d "
                 "draws=%zu static=%zu dynamic=%zu layers=%u\n",
                 static_cast<unsigned long long>(serial + 1),
                 int(f.sourceReuseActive), int(f.sourceStaticUpdated),
                 f.sourceDraws.size(), f.sourceStaticDraws.size(),
                 f.sourceDynamicDraws.size(), activeLayers);
}

} // namespace ovr
