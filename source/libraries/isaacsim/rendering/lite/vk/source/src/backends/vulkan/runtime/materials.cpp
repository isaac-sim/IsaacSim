// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"
#include "materials/dependencies.h"
#include <bit>

namespace ovr {

auto VulkanBackend::Impl::buildMaterialPipelines(
    std::shared_ptr<MaterialPrograms> prepared,
    const std::shared_ptr<std::atomic<bool>> &cancelled, bool areaLights,
    std::span<const uint8_t> blendingClasses)
    -> std::shared_ptr<MaterialPrograms> {
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  // Capture the light workload before workers launch. uploadLights can
  // replace the live tables while a background library is compiling.
  const bool separatedDiffuse =
      diffusePath == DiffusePath::Deferred ||
      (diffusePath == DiffusePath::Automatic && areaLights);
  // The candidate, device, pipeline layouts and pipeline cache remain alive
  // until the backend's workers are joined. Only class-local pipeline targets
  // are written by these workers. Vulkan internally synchronizes this cache.
  const unsigned available = std::thread::hardware_concurrency();
  const unsigned workers = std::min<size_t>(
      prepared->classes.size(), available ? std::min(available, 4u) : 1u);
  std::atomic<size_t> next{};
  std::atomic<bool> stopped{};
  std::exception_ptr failure;
  std::mutex failureMutex;
  std::vector<double> classMs(profile ? prepared->classes.size() : 0);
  auto buildClass = [&] {
    try {
      size_t index;
      while (!stopped.load(std::memory_order_relaxed) &&
             !(cancelled && cancelled->load(std::memory_order_relaxed)) &&
             (index = next.fetch_add(1, std::memory_order_relaxed)) <
                 prepared->classes.size()) {
        const auto begin = profile ? std::chrono::steady_clock::now()
                                   : std::chrono::steady_clock::time_point{};
        // Synchronous preparation keeps blend variants lazy. A background
        // publication supplies the classes which must be ready to blend.
        auto &program = prepared->classes[index];
        const bool blended = !blendingClasses.empty() && blendingClasses[index];
        const bool separated =
            separatedDiffuse && !program.diffusePrepareFragment.empty();
        if (!separated || blended)
          createPipelines(true, areaLights, false, false, {}, false, false,
                          false, 0,
                          /*forwardOpaque=*/!separated, &program, 0, false,
                          false, nullptr, false, nullptr,
                          /*forwardTransparent=*/blended);
        if (separated)
          createDiffusePreparePipeline(program, true);
        if (!prepared->classes[index].shadowVertex.empty())
          createPipelines(true, false, false, false, {}, false, false, false, 8,
                          true, &prepared->classes[index]);
        // Background jobs accept forward-only programs. Check the immutable
        // candidate first, so they never read the lazily created capture owner.
        if (!prepared->classes[index].shadowCaptureVertex.empty() && shadowWork)
          prepared->classes[index].shadowWork =
              shadowWork->createMaterialGraphics(
                  materialSetLayout,
                  prepared->classes[index].shadowCaptureVertex,
                  prepared->classes[index].shadowCaptureFragment);
        if (profile)
          classMs[index] = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - begin)
                               .count();
      }
    } catch (...) {
      stopped.store(true, std::memory_order_relaxed);
      std::lock_guard lock(failureMutex);
      if (!failure)
        failure = std::current_exception();
    }
  };
  {
    std::vector<std::jthread> threads;
    threads.reserve(workers - 1);
    for (unsigned i = 1; i < workers; ++i)
      threads.emplace_back(buildClass);
    buildClass();
  }
  if (failure)
    std::rethrow_exception(failure);
  if (cancelled && cancelled->load(std::memory_order_relaxed))
    return {};
  if (profile)
    for (size_t i = 0; i < classMs.size(); ++i)
      std::fprintf(stderr, "OVR material-pipeline class=%zu create=%.3f ms\n",
                   i, classMs[i]);
  return prepared;
}

std::shared_ptr<MaterialPrograms> VulkanBackend::Impl::copyMaterialPrograms(
    std::span<const detail::MaterialProgramCode> programs) {
  auto &p = *this;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  if (programs.empty() || programs.size() > UINT32_MAX)
    throw std::invalid_argument("Invalid material program count");
  auto prepared = std::make_shared<MaterialPrograms>(p.device);
  prepared->classCount = uint32_t(programs.size());
  prepared->classes.reserve(programs.size());
  for (const auto &code : programs) {
    for (auto words : {code.vertex, code.fragment})
      if (words.size() < 5 || words.front() != 0x07230203u)
        throw std::invalid_argument("Invalid material SPIR-V module");
    MaterialClass program;
    program.standardMeshVertex = code.standardMeshVertex;
    if (code.diffusePrepareCanSkipOpacity && code.diffusePrepareFragment.empty())
      throw std::invalid_argument("Opaque diffuse capability requires a preparation module");
    program.diffusePrepareCanSkipOpacity = code.diffusePrepareCanSkipOpacity;
    program.vertex.assign(code.vertex.begin(), code.vertex.end());
    program.fragment.assign(code.fragment.begin(), code.fragment.end());
    if (code.aoVertex.empty() != code.aoFragment.empty())
      throw std::invalid_argument("Incomplete material AO program");
    prepared->aoSupported &= !code.aoVertex.empty();
    if (!code.aoVertex.empty()) {
      for (auto words : {code.aoVertex, code.aoFragment})
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument("Invalid material AO SPIR-V");
      program.aoVertex.assign(code.aoVertex.begin(), code.aoVertex.end());
      program.aoFragment.assign(code.aoFragment.begin(), code.aoFragment.end());
    }
    if (code.selectionVertex.empty() != code.selectionFragment.empty())
      throw std::invalid_argument("Incomplete material selection program");
    if (!code.selectionVertex.empty()) {
      for (auto words : {code.selectionVertex, code.selectionFragment})
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument("Invalid material selection SPIR-V");
      program.selectionVertex.assign(code.selectionVertex.begin(),
                                     code.selectionVertex.end());
      program.selectionFragment.assign(code.selectionFragment.begin(),
                                       code.selectionFragment.end());
    }
    if (code.depthVertex.empty() != code.depthFragment.empty())
      throw std::invalid_argument("Incomplete material depth program");
    prepared->cameraDepthSupported &= !code.depthVertex.empty();
    if (!code.depthVertex.empty()) {
      for (auto words : {code.depthVertex, code.depthFragment})
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument("Invalid material depth SPIR-V");
      program.depthVertex.assign(code.depthVertex.begin(),
                                 code.depthVertex.end());
      program.depthFragment.assign(code.depthFragment.begin(),
                                   code.depthFragment.end());
    }
    const bool anyShadow = !code.shadowVertex.empty() ||
                           !code.shadowCaptureVertex.empty() ||
                           !code.shadowCaptureFragment.empty();
    if (anyShadow) {
      for (auto words : {code.shadowVertex, code.shadowCaptureVertex,
                         code.shadowCaptureFragment, code.depthFragment})
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument("Incomplete raster Lit shadow SPIR-V");
      program.shadowVertex.assign(code.shadowVertex.begin(),
                                  code.shadowVertex.end());
      program.shadowCaptureVertex.assign(code.shadowCaptureVertex.begin(),
                                         code.shadowCaptureVertex.end());
      program.shadowCaptureFragment.assign(code.shadowCaptureFragment.begin(),
                                           code.shadowCaptureFragment.end());
    }
    if (!code.diffusePrepareFragment.empty()) {
      const auto words = code.diffusePrepareFragment;
      if (words.size() < 5 || words.front() != 0x07230203u)
        throw std::invalid_argument(
            "Invalid diffuse preparation SPIR-V module");
      program.diffusePrepareFragment.assign(words.begin(), words.end());
    }
    if (!code.diffusePrepareVertex.empty()) {
      const auto words = code.diffusePrepareVertex;
      if (!code.standardMeshVertex || code.diffusePrepareFragment.empty() ||
          words.size() < 5 || words.front() != 0x07230203u)
        throw std::invalid_argument(
            "Invalid deferred diffuse matrix-pulling vertex module");
      program.diffusePrepareVertex.assign(words.begin(), words.end());
      program.diffusePrepareUsesInstancePulling = p.diffuseInstancePullingSupported;
    }
    if (!code.diffusePrepareGeometryVertex.empty()) {
      const auto words = code.diffusePrepareGeometryVertex;
      if (!code.standardMeshVertex || code.diffusePrepareVertex.empty() ||
          code.diffusePrepareFragment.empty() || words.size() < 5 ||
          words.front() != 0x07230203u)
        throw std::invalid_argument(
            "Invalid deferred diffuse geometry-pulling vertex module");
      program.diffusePrepareGeometryVertex.assign(words.begin(), words.end());
      program.diffusePrepareUsesGeometryPulling = p.diffuseGeometryPullingSupported;
    }
    if (!code.rasterCaptureFragment.empty()) {
      const auto words = code.rasterCaptureFragment;
      if (words.size() < 5 || words.front() != 0x07230203u)
        throw std::invalid_argument(
            "Invalid raster material capture SPIR-V module");
      program.rasterCaptureFragment.assign(words.begin(), words.end());
    }
    const bool anySurface = !code.surfaceIdVertex.empty() ||
                            !code.surfaceIdFragment.empty() ||
                            !code.surfaceResolveVertex.empty() ||
                            !code.surfaceResolveFragment.empty() ||
                            !code.surfaceResolveMsaaFragment.empty() ||
                            !code.surfaceResolveMsaaCachedFragment.empty() ||
                            !code.surfaceIdGpuVertex.empty();
    if (anySurface) {
      for (auto words :
           {code.surfaceIdVertex, code.surfaceIdFragment,
            code.surfaceResolveVertex, code.surfaceResolveFragment})
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument("Incomplete raster Lit surface SPIR-V");
      program.surfaceIdVertex.assign(code.surfaceIdVertex.begin(),
                                     code.surfaceIdVertex.end());
      program.surfaceIdFragment.assign(code.surfaceIdFragment.begin(),
                                       code.surfaceIdFragment.end());
      program.surfaceResolveVertex.assign(code.surfaceResolveVertex.begin(),
                                          code.surfaceResolveVertex.end());
      program.surfaceResolveFragment.assign(code.surfaceResolveFragment.begin(),
                                            code.surfaceResolveFragment.end());
      if (!code.surfaceResolveMsaaFragment.empty()) {
        const auto words = code.surfaceResolveMsaaFragment;
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument(
              "Invalid raster Lit multisample surface SPIR-V");
        program.surfaceResolveMsaaFragment.assign(words.begin(), words.end());
      }
      if (!code.surfaceResolveMsaaCachedFragment.empty()) {
        const auto words = code.surfaceResolveMsaaCachedFragment;
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument(
              "Invalid raster Lit cached multisample surface SPIR-V");
        program.surfaceResolveMsaaCachedFragment.assign(words.begin(), words.end());
      }
      if (!code.surfaceIdGpuVertex.empty()) {
        const auto words = code.surfaceIdGpuVertex;
        if (words.size() < 5 || words.front() != 0x07230203u)
          throw std::invalid_argument(
              "Invalid raster Lit GPU-camera ID SPIR-V");
        program.surfaceIdGpuVertex.assign(words.begin(), words.end());
      }
    }
    prepared->classes.push_back(std::move(program));
  }
  if (!p.materialLayout) {
    VkDescriptorSetLayout set{};
    VkPipelineLayout layout{};
    try {
      VkDescriptorSetLayoutBinding bindings[4]{};
      for (uint32_t i = 0; i < 3; ++i)
        bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                       VK_SHADER_STAGE_FRAGMENT_BIT |
                           VK_SHADER_STAGE_COMPUTE_BIT,
                       nullptr};
      bindings[3] = {
          3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, p.textureLimit + OVR_MATERIAL_NATIVE_SAMPLERS,
          VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
      const VkDescriptorBindingFlags flags[]{
          0, 0, 0,
          VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT |
              VK_DESCRIPTOR_BINDING_VARIABLE_DESCRIPTOR_COUNT_BIT};
      VkDescriptorSetLayoutBindingFlagsCreateInfo flagInfo{
          VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO};
      flagInfo.bindingCount = 4;
      flagInfo.pBindingFlags = flags;
      VkDescriptorSetLayoutCreateInfo setInfo{
          VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
      setInfo.pNext = &flagInfo;
      setInfo.bindingCount = 4;
      setInfo.pBindings = bindings;
      check(vkCreateDescriptorSetLayout(p.device, &setInfo, nullptr, &set));
      auto sets = p.pipelineSetLayouts;
      sets[1] = set;
      const VkPushConstantRange ranges[]{{graphicsPushStages, 0, 80},
                                         {VK_SHADER_STAGE_COMPUTE_BIT, 80, 32}};
      VkPipelineLayoutCreateInfo info{
          VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
      info.setLayoutCount = uint32_t(sets.size());
      info.pSetLayouts = sets.data();
      info.pushConstantRangeCount = 2;
      info.pPushConstantRanges = ranges;
      check(vkCreatePipelineLayout(p.device, &info, nullptr, &layout));
    } catch (...) {
      if (layout)
        vkDestroyPipelineLayout(p.device, layout, nullptr);
      if (set)
        vkDestroyDescriptorSetLayout(p.device, set, nullptr);
      throw;
    }
    p.materialSetLayout = set;
    p.materialLayout = layout;
  }
  if (p.cameraWork && !p.materialCameraLayout &&
      std::any_of(prepared->classes.begin(), prepared->classes.end(),
                  [](const MaterialClass &program) {
                    return !program.surfaceIdGpuVertex.empty();
                  })) {
    auto sets = p.pipelineSetLayouts;
    sets[0] = p.cameraWork->descriptorLayout();
    sets[1] = p.materialSetLayout;
    const VkPushConstantRange ranges[]{{graphicsPushStages, 0, 80},
                                       {VK_SHADER_STAGE_COMPUTE_BIT, 80, 32}};
    VkPipelineLayoutCreateInfo info{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    info.setLayoutCount = uint32_t(sets.size());
    info.pSetLayouts = sets.data();
    info.pushConstantRangeCount = 2;
    info.pPushConstantRanges = ranges;
    check(vkCreatePipelineLayout(p.device, &info, nullptr,
                                 &p.materialCameraLayout));
  }
  return prepared;
}
void VulkanBackend::Impl::beginDeferredDiffusePreparation(
    const MaterialPrograms &programs) {
  if (deferredDiffuse || deferredDiffuseWarmup.valid() ||
      samples != VK_SAMPLE_COUNT_1_BIT || !preferDeferredDiffuse() ||
      !std::all_of(programs.classes.begin(), programs.classes.end(),
                   [](const MaterialClass &program) {
                     return !program.diffusePrepareFragment.empty();
                   }))
    return;
  // Capture only immutable device handles and this workload's values. The
  // worker owns its complete result; uploads, resize and later material/light
  // publications never mutate it. Destruction joins before releasing the device.
  deferredDiffuseWarmup = std::async(std::launch::async,
      [physical = physical, device = device, lighting = pipelineSetLayouts[0],
       cache = pipelineCache->handle(), supported = compactLightingSupported,
       history = largeScene, width = width, height = height,
       localLights = uint32_t(lights.records.size()) - lights.directional] {
        auto prepared = std::make_unique<detail::DeferredDiffuse>(
            physical, device, lighting, cache, supported, history);
        prepared->preparePipelines(width, height, localLights);
        return prepared;
      });
  pipelineCache->markDirty();
}

void VulkanBackend::prepareMaterialPrograms(
    std::span<const detail::MaterialProgramCode> programs) {
  auto candidate = impl->copyMaterialPrograms(programs);
  impl->beginDeferredDiffusePreparation(*candidate);
  // Upgrade the live generation independently of a background replacement.
  // Provisional frames can first request depth/selection variants after the
  // replacement starts compiling. Cancelling here strands the provider's
  // retained completion: it has already handed off the modules and will keep
  // polling a future that no longer exists. Scene owners explicitly discard
  // pending work when changing generations.
  const bool areaLights = impl->lights.rectangles > 0;
  impl->materialPrograms =
      impl->buildMaterialPipelines(std::move(candidate), {}, areaLights);
}
void VulkanBackend::beginMaterialProgramPreparation(
    std::span<const detail::MaterialProgramCode> programs,
    std::span<const uint8_t> blendingClasses) {
  if (!blendingClasses.empty() && blendingClasses.size() != programs.size())
    throw std::invalid_argument("Material blend class mask size differs");
  // A worker may only touch immutable backend state and its own candidate.
  // Shadow capture has a separate mutable owner and remains synchronous.
  for (const auto &code : programs)
    if (!code.shadowVertex.empty() || !code.shadowCaptureVertex.empty() ||
        !code.shadowCaptureFragment.empty())
      throw std::invalid_argument(
          "Background material preparation supports forward programs only");
  auto candidate = impl->copyMaterialPrograms(programs);
  impl->beginDeferredDiffusePreparation(*candidate);
  discardPreparedMaterialPrograms();
  auto cancelled = std::make_shared<std::atomic<bool>>(false);
  const bool areaLights = impl->lights.rectangles > 0;
  auto &p = *impl;
  // One active job and one replaceable queued job bound driver compilation
  // concurrency even when a client replaces scenes faster than a cold driver
  // call can finish. Promise futures can be discarded without joining work.
  if (!p.materialWorker.joinable())
    p.materialWorker = std::jthread([&p](std::stop_token stop) {
      while (!stop.stop_requested()) {
        Impl::MaterialJob job;
        {
          std::unique_lock lock(p.materialJobMutex);
          p.materialJobReady.wait(
              lock, stop, [&p] { return p.queuedMaterialJob.has_value(); });
          if (stop.stop_requested())
            return;
          job = std::move(*p.queuedMaterialJob);
          p.queuedMaterialJob.reset();
        }
        try {
          job.output.set_value(
              p.buildMaterialPipelines(std::move(job.candidate), job.cancelled,
                                       job.areaLights, job.blends));
        } catch (...) {
          job.output.set_exception(std::current_exception());
        }
      }
    });
  Impl::MaterialJob job;
  job.candidate = std::move(candidate);
  job.cancelled = cancelled;
  job.areaLights = areaLights;
  job.blends.assign(blendingClasses.begin(), blendingClasses.end());
  p.pendingMaterialPrograms = job.output.get_future();
  p.pendingMaterialCancel = std::move(cancelled);
  {
    std::lock_guard lock(p.materialJobMutex);
    p.queuedMaterialJob = std::move(job);
  }
  p.materialJobReady.notify_one();
}
bool VulkanBackend::materialProgramPreparationReady() const noexcept {
  const auto &job = impl->pendingMaterialPrograms;
  return job.valid() &&
         job.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}
bool VulkanBackend::publishPreparedMaterialPrograms() {
  auto &p = *impl;
  if (!materialProgramPreparationReady())
    return false;
  auto job = std::move(p.pendingMaterialPrograms);
  p.pendingMaterialCancel.reset();
  auto prepared = job.get();
  if (!prepared)
    return false;
  // Frame material snapshots retain their old generation until retirement.
  p.materialPrograms = std::move(prepared);
  return true;
}
void VulkanBackend::discardPreparedMaterialPrograms() {
  auto &p = *impl;
  if (p.pendingMaterialPrograms.valid()) {
    if (p.pendingMaterialCancel)
      p.pendingMaterialCancel->store(true, std::memory_order_relaxed);
    p.pendingMaterialPrograms = {};
    p.pendingMaterialCancel.reset();
  }
  std::lock_guard lock(p.materialJobMutex);
  p.queuedMaterialJob.reset();
}
void VulkanBackend::prepareRasterLitForwardProgram(
    uint32_t classCount, const detail::MaterialProgramCode &combined) {
  if (!classCount || combined.vertex.empty() || combined.fragment.empty() ||
      !combined.rasterCaptureFragment.empty())
    throw std::invalid_argument("Invalid combined raster Lit forward program");
  if (impl->cameraWork && !combined.surfaceIdVertex.empty() &&
      combined.surfaceIdGpuVertex.empty())
    throw std::invalid_argument("Raster Lit GPU-camera ID vertex is required");
  // Reuse transactional ownership from the diffuse path. One shared class
  // owns the forward and optional surface pipelines; original class IDs stay
  // in the material records for dispatch inside its fragment shaders.
  prepareMaterialPrograms(std::span(&combined, 1));
  impl->materialPrograms->classCount = classCount;
  impl->materialPrograms->rasterLit = true;
}
bool VulkanBackend::supportsRasterLitSimple() const noexcept {
  const auto &p = *impl;
  return !p.hdrSceneColor && !p.diffuseIrradiance && !p.screenReflections &&
         !p.adaptiveShading && !p.directLighting && !p.surfaceMaterialPrepared;
}
bool VulkanBackend::wantsCameraDepthPrograms() const noexcept {
  return impl->cameraOccluderIndices != 0;
}
bool VulkanBackend::wantsMultisampleSurfacePrograms() const noexcept {
  return impl->surfaceResolveRequested &&
         impl->samples == VK_SAMPLE_COUNT_4_BIT;
}
bool VulkanBackend::wantsDeferredDiffusePrograms() const noexcept {
  return impl->preferDeferredDiffuse() &&
         impl->samples == VK_SAMPLE_COUNT_1_BIT &&
         detail::DeferredDiffuse::supported(impl->physical);
}
bool VulkanBackend::deferredOpacityPipelineReady() const noexcept {
  const auto &pending = impl->transparentWarmup;
  return !pending.valid() ||
         pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}
bool VulkanBackend::supportsProvisionalMaterialShading() const noexcept {
  return bool(impl->hdrSceneColor) && !impl->transparentPreviewWarmupFailed;
}
void VulkanBackend::setMaterialRecords(
    const detail::MaterialRecordInput &input) {
  setMaterialRecordsImpl(input, false);
}
void VulkanBackend::setCommonMaterialRecords(
    const detail::MaterialRecordInput &input) {
  if (!supportsCommonMaterialRecords())
    throw std::logic_error(
        "Common materials require portable source visibility");
  setMaterialRecordsImpl(input, true);
}
bool VulkanBackend::supportsCommonMaterialRecords() const noexcept {
  return !impl->rayScene || impl->rayScene->giTraversal();
}
void VulkanBackend::setMaterialRecordsImpl(
    const detail::MaterialRecordInput &input, bool common) {
  auto &p = *impl;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  if (!common && !p.materialPrograms)
    throw std::logic_error("Material programs are not prepared");
  if (input.shaderClasses.size() != input.argumentWords.size() ||
      input.blending.size() != input.argumentWords.size() ||
      (!input.needsCoverage.empty() &&
       input.needsCoverage.size() != input.argumentWords.size()))
    throw std::invalid_argument("Material instance table sizes differ");
  for (auto index : input.shaderClasses)
    if (!common && index >= p.materialPrograms->classCount)
      throw std::invalid_argument(
          "Material shader class outside prepared library");
  auto next = std::make_shared<MaterialSnapshot>(p.device);
  next->common = common;
  if (!common)
    next->programs = p.materialPrograms;
  next->textures = p.textureResources;
  detail::CommonMaterialDependencies dependencies;
  const bool retainDependencies = common && (p.regionalScene || p.coverageRequested);
  next->storage = std::make_unique<detail::MaterialStorage>(
      p.physical, p.device,
      detail::MaterialStorage::Data{input.arguments, input.resources,
                                    input.argumentWords, input.shaderClasses,
                                    p.textureDimensions, input.uvTransforms,
                                    common}, retainDependencies ? &dependencies : nullptr);
  if (retainDependencies) {
    std::vector<std::shared_ptr<const void>> images;
    images.reserve(next->textures->images.size());
    for (const auto& image : next->textures->images) images.push_back(image);
    next->dependencies = std::make_shared<detail::MaterialDependencies>(
        dependencies, input.uvTransforms, images,
        p.materialSnapshot ? p.materialSnapshot->dependencies.get() : nullptr);
  }
  for (size_t offset = 0; offset < input.resources.size(); offset += 16) {
    uint32_t image;
    std::memcpy(&image, input.resources.data() + offset, 4);
    if (image != UINT32_MAX && next->textures->srgb[image]) {
      uint32_t gamma;
      std::memcpy(&gamma,input.resources.data()+offset+12,4);
      // An sRGB view already returns linear texels, including texelFetch.
      // Applying a resource gamma as well would decode the source twice.
      if (std::bit_cast<float>(gamma)!=1.f)
        throw std::invalid_argument("sRGB material views require unit resource gamma");
    }
  }
  next->classes.assign(input.shaderClasses.begin(), input.shaderClasses.end());
  next->blending.assign(input.blending.begin(), input.blending.end());
  // Common records have a validated schema; custom/generated programs need an
  // explicit certificate from their owner. Never guess from arbitrary shader
  // argument bytes or from blending (binary procedural cutouts do not blend).
  if (!common && !input.needsCoverage.empty())
    next->coverage.assign(input.needsCoverage.begin(), input.needsCoverage.end());
  else
    next->coverage.assign(input.argumentWords.size(), !common);
  if (common)
    for (size_t i = 0; i < input.argumentWords.size(); ++i) {
      if (!input.shaderClasses[i])
        continue;
      float opacity;
      uint32_t expression;
      const auto *root =
          input.arguments.data() + size_t(input.argumentWords[i]) * 4;
      std::memcpy(&opacity, root + 3 * 4, 4);
      std::memcpy(&expression, root + 5 * 4, 4);
      // Unknown spatial coverage must not silently become opaque when the
      // provider clears legacy texture fields. Positive instance cutoffs still
      // select depth-writing cutout coverage at frame classification time.
      next->blending[i] |= opacity < 1 || expression != 0;
      next->coverage[i] = opacity != 1 || expression != 0;
    }
  const uint32_t count = next->textures->images.empty() ? 1u :
      uint32_t(next->textures->images.size()) + OVR_MATERIAL_NATIVE_SAMPLERS;
  const VkDescriptorPoolSize sizes[]{
      {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, common ? 1u : 3u},
      {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, count}};
  VkDescriptorPoolCreateInfo pool{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = 1;
  pool.poolSizeCount = 2;
  pool.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(p.device, &pool, nullptr, &next->pool));
  VkDescriptorSetVariableDescriptorCountAllocateInfo variable{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_VARIABLE_DESCRIPTOR_COUNT_ALLOCATE_INFO};
  variable.descriptorSetCount = 1;
  variable.pDescriptorCounts = &count;
  VkDescriptorSetAllocateInfo allocation{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
  allocation.pNext = &variable;
  allocation.descriptorPool = next->pool;
  allocation.descriptorSetCount = 1;
  allocation.pSetLayouts = common ? &p.textureLayout : &p.materialSetLayout;
  check(vkAllocateDescriptorSets(p.device, &allocation, &next->set));
  const auto arena = next->storage->arenaBinding();
  for (uint32_t i = 0; i < (common ? 1u : 3u); ++i) {
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = next->set;
    write.dstBinding = i;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.pBufferInfo = common ? &*arena : &next->storage->bindings()[i];
    vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
  }
  if (!next->textures->images.empty()) {
    VkCopyDescriptorSet copy{VK_STRUCTURE_TYPE_COPY_DESCRIPTOR_SET};
    copy.srcSet = next->textures->set;
    copy.srcBinding = 3;
    copy.dstSet = next->set;
    copy.dstBinding = 3;
    copy.descriptorCount = count;
    vkUpdateDescriptorSets(p.device, 0, nullptr, 1, &copy);
  }
  p.materialSnapshot = std::move(next);
  // A numeric edit can change coverage/radiance without changing any legacy
  // Instance field or image ID. Retained visibility must observe publication.
  p.shadowScene.invalidate();
  p.environmentField.samplingReady = false;
  if (p.environmentProbes)
    p.environmentProbes->invalidate();
  if (p.diffuseIrradiance)
    p.diffuseIrradiance->invalidate();
  if (p.diffuseReceivers)
    p.diffuseReceivers->invalidate();
  if (p.areaVisibility)
    p.areaVisibility->invalidate();
}
void VulkanBackend::clearMaterialRecords() {
  if (impl->materialSnapshot) {
    impl->shadowScene.invalidate();
    impl->environmentField.samplingReady = false;
    if (impl->environmentProbes)
      impl->environmentProbes->invalidate();
    if (impl->diffuseIrradiance)
      impl->diffuseIrradiance->invalidate();
    if (impl->diffuseReceivers)
      impl->diffuseReceivers->invalidate();
    if (impl->areaVisibility)
      impl->areaVisibility->invalidate();
  }
  impl->materialSnapshot.reset();
  impl->materialPrograms.reset();
}

void VulkanBackend::setLightFieldRegion(const std::array<float, 3> &lo,
                                        const std::array<float, 3> &hi) {
  impl->lightFieldRegion = std::make_pair(lo, hi);
}

void VulkanBackend::uploadLights(std::span<const Light> lights) {
  // Large scenes bound local lights at 0.15 of the brightest directional
  // irradiance by default (884 DSX lamps otherwise reach every cluster). In
  // the DSX data hall, against 0.01: 0.1 leaves 0.04-0.08% of pixels above
  // 16/255, 0.15 0.2-0.9% for 1.5 ms less lighting, 0.2 1.1-1.7% and 0.3
  // 4.5-6%; the (1 - (d/r)^4)^2 range window darkens well inside the range.
  const float policy = impl->largeScene ? .15f : 0.f;
  // The far field takes its lights before the cutoff bounds the rest, and IES
  // lights may join it (their profile is sampled per grid point). DSX
  // interior: RMSE 0.425 -> 0.204 against the plain 0.15 cutoff (0.274 at a
  // 0.01 cutoff); the cutoff for the remaining lights no longer matters
  // (0.2038 at 0.15, 0.2039 at 0.01). OVR_LIGHT_SPLIT=0 bounds every light
  // first, so a large scene's far field stays empty.
  static const bool split = [] {
    const char *value = std::getenv("OVR_LIGHT_SPLIT");
    return !(value && *value == '0');
  }();
  const auto settings = lighting::LightFarFieldSettings::fromEnvironment();
  const bool field = impl->lightFieldRegion && settings.enabled;
  auto prepared = detail::prepareLights(lights, policy, field && split);
  // Near/far split of unshadowed unbounded local lights over the receiver
  // region (lighting/light_far_field.h). Records follow prepareLights'
  // directional-first stable order, as photometry does.
  if (impl->lightFieldRegion) {
    std::vector<bool> photometricOrder;
    std::vector<const lighting::PhotometricLookup *> profiles;
    std::vector<float> peaks;
    photometricOrder.reserve(lights.size());
    for (bool directional : {true, false})
      for (const auto &light : lights)
        if ((light.type == LightType::Directional) == directional) {
          photometricOrder.push_back(bool(light.photometry));
          profiles.push_back(light.photometry.get());
          peaks.push_back(detail::photometricPeak(light));
        }
    std::unique_ptr<bool[]> flags(new bool[photometricOrder.size()]);
    for (size_t i = 0; i < photometricOrder.size(); ++i) flags[i] = photometricOrder[i];
    std::vector<float> before;
    if (split)
      for (const auto &record : prepared.records) before.push_back(record.positionRange[3]);
    impl->lightFarField = lighting::buildLightFarField(
        prepared.records, {flags.get(), photometricOrder.size()},
        impl->lightFieldRegion->first, impl->lightFieldRegion->second,
        settings, &impl->lightFarField, detail::shadowViewLimit,
        split ? std::span<const lighting::PhotometricLookup *const>(profiles)
              : std::span<const lighting::PhotometricLookup *const>());
    if (field && split) {
      // Lights the far field split keep their near range; bound the rest.
      std::unique_ptr<bool[]> taken(new bool[before.size()]);
      for (size_t i = 0; i < before.size(); ++i)
        taken[i] = prepared.records[i].positionRange[3] != before[i];
      detail::boundLightRanges(prepared.records, peaks, detail::lightCutoffFraction(policy),
                               {taken.get(), before.size()});
    }
  } else {
    impl->lightFarField = {};
  }
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(impl->physical, &properties);
  const auto budget = properties.limits.maxStorageBufferRange;
  const auto prefix = lights.size() * sizeof(detail::LightRecord) + 16 +
                      impl->lightFarField.words() * 4;
  if (prefix > budget) throw std::length_error("Light buffer exceeds device storage range");
  auto photometry = lighting::prepareLightPhotometry(lights, budget-prefix, impl->photometry);
  if (std::getenv("OVR_PROFILE_LOAD"))
    std::fprintf(
        stderr, "OVR scene-lights total=%zu rectangles=%u directional=%u bounded=%zu\n",
        prepared.records.size(), prepared.rectangles, prepared.directional,
        size_t(std::count_if(prepared.records.begin(), prepared.records.end(),
            [](const auto &record) { return record.intensityType[3] != 0 && record.positionRange[3] < 1e5f; })));
  if (std::getenv("OVR_PROFILE_LOAD") && !impl->lightFarField.empty())
    std::fprintf(stderr,
                 "OVR light-far-field lights=%u grid=%ux%ux%u cell=%g near-range=%g\n",
                 impl->lightFarField.eligible, impl->lightFarField.dims[0],
                 impl->lightFarField.dims[1], impl->lightFarField.dims[2],
                 double(impl->lightFarField.cell),
                 double(impl->lightFarField.cell *
                        lighting::LightFarFieldSettings::fromEnvironment().rangeCells));
  if (impl->lightRevision == UINT64_MAX)
    throw std::overflow_error("Light revision exhausted");
  impl->lights = std::move(prepared);
  impl->photometry = std::move(photometry);
  ++impl->lightRevision;
}

} // namespace ovr
