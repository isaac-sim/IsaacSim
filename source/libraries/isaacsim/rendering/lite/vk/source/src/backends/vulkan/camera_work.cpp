// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "camera_work.h"
#include <algorithm>
#include <cstring>
#include <ovr/detail/instance_changes.h>
#include <ovr/detail/camera_lod.h>
#include "camera_lod.h"
#include "materials/coverage.h"
#include "memory_type_capacity.h"
#include "camera_cull_comp.h"
#include "camera_compact_comp.h"
#include "camera_compact_prefix_comp.h"
#include "camera_compact_scatter_comp.h"
#include "camera_occlusion_cull_comp.h"
#include "camera_profile_cull_comp.h"
#include "camera_occlusion_profile_cull_comp.h"
#include "camera_seed_cull_comp.h"
#include "camera_seed_profile_cull_comp.h"
#include "camera_tree_cull_comp.h"
#include "camera_tree_profile_cull_comp.h"
#include "camera_tree_seed_cull_comp.h"
#include "camera_tree_seed_profile_cull_comp.h"
#include "camera_tree_occlusion_cull_comp.h"
#include "camera_tree_occlusion_profile_cull_comp.h"
#include "camera_lod_cull_comp.h"
#include "camera_lod_profile_cull_comp.h"
#include "camera_lod_seed_cull_comp.h"
#include "camera_lod_seed_profile_cull_comp.h"
#include "camera_lod_occlusion_cull_comp.h"
#include "camera_lod_occlusion_profile_cull_comp.h"
#include "camera_cull_comp_classes.h"
#include "camera_occlusion_cull_comp_classes.h"
#include "camera_profile_cull_comp_classes.h"
#include "camera_occlusion_profile_cull_comp_classes.h"
#include "camera_seed_cull_comp_classes.h"
#include "camera_seed_profile_cull_comp_classes.h"
#include "camera_tree_cull_comp_classes.h"
#include "camera_tree_profile_cull_comp_classes.h"
#include "camera_tree_seed_cull_comp_classes.h"
#include "camera_tree_seed_profile_cull_comp_classes.h"
#include "camera_tree_occlusion_cull_comp_classes.h"
#include "camera_tree_occlusion_profile_cull_comp_classes.h"
#include "camera_lod_cull_comp_classes.h"
#include "camera_lod_profile_cull_comp_classes.h"
#include "camera_lod_seed_cull_comp_classes.h"
#include "camera_lod_seed_profile_cull_comp_classes.h"
#include "camera_lod_occlusion_cull_comp_classes.h"
#include "camera_lod_occlusion_profile_cull_comp_classes.h"
#include <bit>
#include <algorithm>
#include <optional>
#include <tuple>
#include <chrono>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace ovr::detail {
namespace {
// camera_cull.comp specialization constants 0..3. Variants without the
// viewport (and so without constant 3) ignore the final entry.
struct CullSpecialization { uint32_t wireframe, meshEdges, occluderIndices; float minimumFeaturePixels, minimumSeedPixels, lodPixels; };
constexpr VkSpecializationMapEntry cullSpecializationEntries[]{{0,0,4},{1,4,4},{2,8,4},{3,12,4},{4,16,4},{5,20,4}};
// OVR_SMALL_FEATURE_PIXELS > 0 enables contribution culling: instances whose
// projected bounds stay below that many pixels on both axes are not drawn.
// OVR_CAMERA_COMMAND_RUNS bounds hierarchy refinement to 1..8 runs per
// record (default 8, large scenes 1). One keeps whole-record culling and LOD
// selection but skips per-record node traversal, which dominates very large
// instanced scenes.
uint32_t commandRunLimit(bool largeScene) {
  const uint32_t fallback = largeScene ? 1u : 8u;
  const char *value = std::getenv("OVR_CAMERA_COMMAND_RUNS");
  if (!value || !*value) return fallback;
  const long runs = std::strtol(value, nullptr, 10);
  return runs >= 1 && runs <= 8 ? uint32_t(runs) : fallback;
}
// OVR_CAMERA_SEED_PIXELS: occlusion seeds must project to at least this many
// pixels on one axis. Default 0 (every seed), large scenes 64.
float seedPixels(bool largeScene) {
  const float fallback = largeScene ? 64.f : 0.f;
  const char *value = std::getenv("OVR_CAMERA_SEED_PIXELS");
  if (!value || !*value) return fallback;
  char *end = nullptr;
  const float pixels = std::strtof(value, &end);
  return end != value && pixels >= 0.f && pixels < 1e6f ? pixels : fallback;
}
// Default 0 (off), large scenes 4 pixels; zero disables explicitly.
float smallFeaturePixels(bool largeScene) {
  const float fallback = largeScene ? 4.f : 0.f;
  const char *value = std::getenv("OVR_SMALL_FEATURE_PIXELS");
  if (!value || !*value) return fallback;
  char *end = nullptr;
  const float pixels = std::strtof(value, &end);
  return end != value && pixels >= 0.f && pixels < 1e6f ? pixels : fallback;
}
void check(VkResult result) {
  if (result == VK_ERROR_OUT_OF_HOST_MEMORY || result == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      result == VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw CameraWork::Unavailable("Camera work Vulkan error " + std::to_string(result));
  if (result != VK_SUCCESS)
    throw std::runtime_error("Camera work Vulkan error " + std::to_string(result));
}
void saturatingAdd(uint64_t& total, uint64_t value) {
  const auto maximum=std::numeric_limits<uint64_t>::max();
  total=value>maximum-total ? maximum : total+value;
}
}
CameraWork::CameraWork(VkPhysicalDevice physical, VkDevice device, VkDescriptorSetLayout textures, bool profile, bool meshlets, Mode mode, VkDescriptorSetLayout occlusion, uint32_t occluderIndices, bool lod, bool largeScene)
    : physical_(physical), device_(device), occluderIndices_(occluderIndices), profile_(profile), meshletMode_(meshlets || lod), lodMode_(lod), largeScene_(largeScene), mode_(mode) {
  if (meshletMode_ && mode != Mode::Indexed)
    throw std::invalid_argument("Wireframe work cannot use meshlet face culling");
  VkShaderModule module{};
  try {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical_, &properties);
    maxRange_ = properties.limits.maxStorageBufferRange;
    maxGroups_ = properties.limits.maxComputeWorkGroupCount[0];
    maxDraws_ = properties.limits.maxDrawIndirectCount;
    if (lodMode_) lod_ = std::make_unique<LodState>(largeScene_);
    {
      const char* setting = std::getenv("OVR_CAMERA_DEVICE_INPUTS");
      deviceInputs_ = !profile_ && mode_ == Mode::Indexed && !(setting && std::strcmp(setting, "0") == 0);
    }
    gpuClassesSupported_=mode_==Mode::Indexed && properties.limits.maxPerStageDescriptorStorageBuffers>=9 &&
        properties.limits.maxDescriptorSetStorageBuffers>=9 && properties.limits.maxPushConstantsSize>=96;
    storageAlignment_=properties.limits.minStorageBufferOffsetAlignment;
    const uint32_t bindingCount = storageBindings_ = gpuClassesSupported_?9:lodMode_?8:meshletMode_?7:occlusion?6:5;
    if (properties.limits.maxPerStageDescriptorStorageBuffers < bindingCount ||
        properties.limits.maxDescriptorSetStorageBuffers < bindingCount)
      throw std::runtime_error("Camera work exceeds device storage descriptor capacity");
    VkDescriptorSetLayoutBinding bindings[9]{};
    for (uint32_t i = 0; i < bindingCount; ++i)
      bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
        VkShaderStageFlags(VK_SHADER_STAGE_COMPUTE_BIT | (i == 2 ? VK_SHADER_STAGE_VERTEX_BIT : 0)), nullptr};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = bindingCount; layout.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &layout, nullptr, &layout_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, bindingCount * 3};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3; pool.poolSizeCount = 1; pool.pPoolSizes = &size;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    VkDescriptorSetAllocateInfo sets{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sets.descriptorPool = pool_; sets.descriptorSetCount = 1; sets.pSetLayouts = &layout_;
    for (auto &slot : slots_) check(vkAllocateDescriptorSets(device_, &sets, &slot.set));
    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, gpuClassesSupported_ ? 96u : (meshletMode_ || occlusion) ? 80u : 64u};
    VkPipelineLayoutCreateInfo pipelineLayout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayout.setLayoutCount = 1; pipelineLayout.pSetLayouts = &layout_;
    pipelineLayout.pushConstantRangeCount = 1; pipelineLayout.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &pipelineLayout, nullptr, &computeLayout_));
    VkDescriptorSetLayout graphicsSets[]{layout_, textures};
    // Match the renderer's graphics push range so returning to its passes
    // does not require restoring a different push-constant layout.
    VkPushConstantRange graphicsPush[]{
      {VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, 80},
      {VK_SHADER_STAGE_COMPUTE_BIT, 80, 32}};
    pipelineLayout.setLayoutCount = 2; pipelineLayout.pSetLayouts = graphicsSets;
    pipelineLayout.pushConstantRangeCount = 2; pipelineLayout.pPushConstantRanges = graphicsPush;
    check(vkCreatePipelineLayout(device_, &pipelineLayout, nullptr, &graphicsLayout_));
    const auto create = [&](const uint32_t *code, size_t bytes, VkPipeline &result, uint32_t maxIndices=0, VkPipelineLayout selectedLayout=VK_NULL_HANDLE) {
      VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      shader.codeSize = bytes; shader.pCode = code;
      check(vkCreateShaderModule(device_, &shader, nullptr, &module));
      VkComputePipelineCreateInfo pipeline{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      pipeline.layout = selectedLayout ? selectedLayout : computeLayout_;
      pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      pipeline.stage.module = module; pipeline.stage.pName = "main";
      const CullSpecialization flags{
          mode_ != Mode::Indexed,          mode_ == Mode::MeshEdges, maxIndices,
          smallFeaturePixels(largeScene_), seedPixels(largeScene_),  cameraLodPixels(largeScene_)};
      const VkSpecializationInfo specialization{6, cullSpecializationEntries, sizeof(flags), &flags};
      pipeline.stage.pSpecializationInfo = &specialization;
      check(vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &pipeline, nullptr, &result));
      vkDestroyShaderModule(device_, module, nullptr); module = {};
    };
    const bool diagnostic=profile_ && mode_==Mode::Indexed;
    const auto choose=[&](std::span<const uint32_t> base, std::span<const uint32_t> profiled,
                          std::span<const uint32_t> tree, std::span<const uint32_t> treeProfiled,
                          std::span<const uint32_t> lodCode, std::span<const uint32_t> lodProfiled) {
      return lodMode_ ? (diagnostic ? lodProfiled : lodCode) : meshletMode_ ? (diagnostic ? treeProfiled : tree) : (diagnostic ? profiled : base);
    };
    const auto cameraCode=choose(camera_cull_comp_spv,camera_profile_cull_comp_spv,
        camera_tree_cull_comp_spv,camera_tree_profile_cull_comp_spv,camera_lod_cull_comp_spv,camera_lod_profile_cull_comp_spv);
    create(cameraCode.data(),cameraCode.size_bytes(),pipeline_);
    if(mode_==Mode::Indexed)create(camera_compact_comp_spv,sizeof(camera_compact_comp_spv),compactPipeline_);
    if (occlusion) {
      if(mode_!=Mode::Indexed || !occluderIndices)
        throw std::invalid_argument("Occlusion requires indexed camera work and an occluder budget");
      VkDescriptorSetLayout sets[]{layout_,occlusion};
      VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT,0,gpuClassesSupported_?96u:80u};
      VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
      layout.setLayoutCount=2;layout.pSetLayouts=sets;layout.pushConstantRangeCount=1;layout.pPushConstantRanges=&push;
      check(vkCreatePipelineLayout(device_,&layout,nullptr,&occlusionLayout_));
      const auto seedCode=choose(camera_seed_cull_comp_spv,camera_seed_profile_cull_comp_spv,
          camera_tree_seed_cull_comp_spv,camera_tree_seed_profile_cull_comp_spv,camera_lod_seed_cull_comp_spv,camera_lod_seed_profile_cull_comp_spv);
      create(seedCode.data(),seedCode.size_bytes(),occluderPipeline_,occluderIndices);
      const auto code=choose(camera_occlusion_cull_comp_spv,camera_occlusion_profile_cull_comp_spv,
          camera_tree_occlusion_cull_comp_spv,camera_tree_occlusion_profile_cull_comp_spv,camera_lod_occlusion_cull_comp_spv,camera_lod_occlusion_profile_cull_comp_spv);
      create(code.data(),code.size_bytes(),occlusionPipeline_,0,occlusionLayout_);
    }
    if (mode_ == Mode::Indexed) {
      // This optimization has a separate four-binding layout and never raises
      // the ordinary camera feature minimum. Keep the serial path available
      // if optional setup cannot be allocated on a constrained device.
      try { prepareParallelCompaction(); }
      catch (const Unavailable&) {}
      catch (const std::bad_alloc&) {}
    }
  } catch (...) {
    if (module) vkDestroyShaderModule(device_, module, nullptr);
    destroy(); throw;
  }
}
CameraWork::Buffer CameraWork::allocate(VkDeviceSize bytes, VkBufferUsageFlags usage, bool mapped, bool staging) {
  Buffer result;
  try {
    VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    buffer.size = bytes; buffer.usage = usage;
    check(vkCreateBuffer(device_, &buffer, nullptr, &result.handle));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_, result.handle, &requirements);
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    const uint32_t memoryTypes = memoryTypesWithCapacity(memory, requirements);
    const VkMemoryPropertyFlags flags = mapped
      ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
      : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = UINT32_MAX;
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i) {
      const auto available = memory.memoryTypes[i].propertyFlags;
      if (!(memoryTypes & (1u << i)) || (available & flags) != flags) continue;
      if (type == UINT32_MAX) type = i;
      // Prefer resident host-visible memory on UMA/BAR devices, except for
      // staging, which the GPU reads once per upload.
      if (staging ? !(available & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)
                  : (available & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) != 0) { type = i; break; }
    }
    if (type == UINT32_MAX) throw std::runtime_error("No camera work buffer memory");
    VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocate.allocationSize = requirements.size; allocate.memoryTypeIndex = type;
    auto allocated = vkAllocateMemory(device_, &allocate, nullptr, &result.memory);
    // A discrete GPU may expose only a small BAR heap as host-visible device
    // memory. Exhausting that preferred heap is not exhaustion of compatible
    // coherent host memory. Keep the same storage/layout and retry a different
    // compatible type, as the main renderer buffer allocator already does.
    if (allocated == VK_ERROR_OUT_OF_DEVICE_MEMORY && mapped) {
      for (uint32_t i = 0; i < memory.memoryTypeCount; ++i) {
        if (i == type || !(memoryTypes & (1u << i)) ||
            (memory.memoryTypes[i].propertyFlags & flags) != flags) continue;
        allocate.memoryTypeIndex = i;
        result.memory = VK_NULL_HANDLE;
        allocated = vkAllocateMemory(device_, &allocate, nullptr, &result.memory);
        if (allocated == VK_SUCCESS) {
          if (std::getenv("OVR_PROFILE_LOAD"))
            std::fprintf(stderr,"OVR camera-memory fallback bytes=%llu preferred-type=%u selected-type=%u\n",
                static_cast<unsigned long long>(requirements.size),type,i);
          break;
        }
        if (allocated != VK_ERROR_OUT_OF_DEVICE_MEMORY) break;
      }
    }
    check(allocated);
    check(vkBindBufferMemory(device_, result.handle, result.memory, 0));
    if (mapped) check(vkMapMemory(device_, result.memory, 0, bytes, 0, &result.mapped));
  } catch (...) { release(result); throw; }
  return result;
}
void CameraWork::release(Buffer &buffer) {
  if (buffer.mapped) vkUnmapMemory(device_, buffer.memory);
  if (buffer.handle) vkDestroyBuffer(device_, buffer.handle, nullptr);
  if (buffer.memory) vkFreeMemory(device_, buffer.memory, nullptr);
  buffer = {};
}
CameraWork::Inputs::~Inputs() {
  if(records.mapped) vkUnmapMemory(device,records.memory);
  if(records.handle) vkDestroyBuffer(device,records.handle,nullptr);
  if(records.memory) vkFreeMemory(device,records.memory,nullptr);
  if(recordStaging.mapped) vkUnmapMemory(device,recordStaging.memory);
  if(recordStaging.handle) vkDestroyBuffer(device,recordStaging.handle,nullptr);
  if(recordStaging.memory) vkFreeMemory(device,recordStaging.memory,nullptr);
}
void CameraWork::destroy() {
  lod_.reset();
  latestPlan_.reset();
  for (auto &slot : slots_) { slot.plan.reset(); release(slot.commands); release(slot.counts); release(slot.scratchBuffer); release(slot.seedHistory); release(slot.lodRecords); release(slot.lodStaging); release(slot.lodRecordStaging); release(slot.scratchStaging); release(slot.compactCommands); }
  destroyParallelCompaction();
  if(classPipeline_)vkDestroyPipeline(device_,classPipeline_,nullptr);
  if(classOccluderPipeline_)vkDestroyPipeline(device_,classOccluderPipeline_,nullptr);
  if(classOcclusionPipeline_)vkDestroyPipeline(device_,classOcclusionPipeline_,nullptr);
  if(occluderPipeline_)vkDestroyPipeline(device_,occluderPipeline_,nullptr);
  if(occlusionPipeline_)vkDestroyPipeline(device_,occlusionPipeline_,nullptr);
  if(occlusionLayout_)vkDestroyPipelineLayout(device_,occlusionLayout_,nullptr);
  release(geometryBuffer_);
  if (pipeline_) vkDestroyPipeline(device_, pipeline_, nullptr);
  if (compactPipeline_) vkDestroyPipeline(device_, compactPipeline_, nullptr);
  if (computeLayout_) vkDestroyPipelineLayout(device_, computeLayout_, nullptr);
  if (graphicsLayout_) vkDestroyPipelineLayout(device_, graphicsLayout_, nullptr);
  if (pool_) vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (layout_) vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
}
CameraWork::~CameraWork() { destroy(); }
void CameraWork::destroyParallelCompaction() {
  if (compactPrefixPipeline_) vkDestroyPipeline(device_,compactPrefixPipeline_,nullptr);
  if (compactScatterPipeline_) vkDestroyPipeline(device_,compactScatterPipeline_,nullptr);
  if (compactComputeLayout_) vkDestroyPipelineLayout(device_,compactComputeLayout_,nullptr);
  if (compactPool_) vkDestroyDescriptorPool(device_,compactPool_,nullptr);
  if (compactLayout_) vkDestroyDescriptorSetLayout(device_,compactLayout_,nullptr);
  compactPrefixPipeline_={};compactScatterPipeline_={};compactComputeLayout_={};
  compactPool_={};compactLayout_={};
  for (auto& slot:slots_) {slot.cullSet={};slot.compactSet={};}
}
void CameraWork::prepareParallelCompaction() {
  VkShaderModule module{};
  try {
    VkDescriptorSetLayoutBinding bindings[4]{};
    for (uint32_t i=0;i<4;++i)
      bindings[i]={i,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount=4;layout.pBindings=bindings;
    check(vkCreateDescriptorSetLayout(device_,&layout,nullptr,&compactLayout_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,(storageBindings_+4)*3};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=6;pool.poolSizeCount=1;pool.pPoolSizes=&size;
    check(vkCreateDescriptorPool(device_,&pool,nullptr,&compactPool_));
    const VkDescriptorSetLayout layouts[]{layout_,compactLayout_};
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool=compactPool_;allocate.descriptorSetCount=2;allocate.pSetLayouts=layouts;
    for (auto& slot:slots_) {
      VkDescriptorSet sets[2]{};
      check(vkAllocateDescriptorSets(device_,&allocate,sets));
      slot.cullSet=sets[0];slot.compactSet=sets[1];
    }
    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT,0,16};
    VkPipelineLayoutCreateInfo pipelineLayout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayout.setLayoutCount=1;pipelineLayout.pSetLayouts=&compactLayout_;
    pipelineLayout.pushConstantRangeCount=1;pipelineLayout.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device_,&pipelineLayout,nullptr,&compactComputeLayout_));
    const auto create=[&](std::span<const uint32_t> code,VkPipeline& result) {
      VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      shader.codeSize=code.size_bytes();shader.pCode=code.data();
      check(vkCreateShaderModule(device_,&shader,nullptr,&module));
      VkComputePipelineCreateInfo pipeline{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      pipeline.layout=compactComputeLayout_;
      pipeline.stage={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      pipeline.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT;pipeline.stage.module=module;pipeline.stage.pName="main";
      check(vkCreateComputePipelines(device_,VK_NULL_HANDLE,1,&pipeline,nullptr,&result));
      vkDestroyShaderModule(device_,module,nullptr);module={};
    };
    create(camera_compact_prefix_comp_spv,compactPrefixPipeline_);
    create(camera_compact_scatter_comp_spv,compactScatterPipeline_);
  } catch (...) {
    if(module)vkDestroyShaderModule(device_,module,nullptr);
    destroyParallelCompaction();
    throw;
  }
}
void CameraWork::prepareClassPipelines() {
  if(classPipeline_) return;
  if(!gpuClassesSupported_) throw std::invalid_argument("GPU transform classes require indexed camera work and nine storage bindings");
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  const auto started = profile ? std::chrono::steady_clock::now()
                              : std::chrono::steady_clock::time_point{};
  const auto report = [&](bool success) {
    if (profile)
      // Count the requested factory size; failed partial handles are released.
      std::fprintf(stderr, "OVRCOMPUTECREATE role=camera-work variant=%s "
          "classified=1 profiled=%u pipelines=%u success=%u create_ms=%.3f\n",
          lodMode_ ? "lod" : meshletMode_ ? "hierarchy" : "instance",
          unsigned(profile_), occluderPipeline_ ? 3u : 1u, unsigned(success),
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - started).count());
  };
  const auto choose=[&](std::span<const uint32_t> base,std::span<const uint32_t> profiled,
                       std::span<const uint32_t> tree,std::span<const uint32_t> treeProfiled,
                       std::span<const uint32_t> lod,std::span<const uint32_t> lodProfiled) {
    return lodMode_?(profile_?lodProfiled:lod):meshletMode_?(profile_?treeProfiled:tree):(profile_?profiled:base);
  };
  const auto create=[&](std::span<const uint32_t> code,VkPipelineLayout layout,uint32_t occluders) {
    VkShaderModule module{};VkPipeline result{};
    try {
      VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      shader.codeSize=code.size_bytes();shader.pCode=code.data();check(vkCreateShaderModule(device_,&shader,nullptr,&module));
      const CullSpecialization flags{0,
                                     0,
                                     occluders,
                                     smallFeaturePixels(largeScene_),
                                     seedPixels(largeScene_),
                                     cameraLodPixels(largeScene_)};
      const VkSpecializationInfo specialization{6,cullSpecializationEntries,sizeof(flags),&flags};
      VkComputePipelineCreateInfo pipeline{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};pipeline.layout=layout;
      pipeline.stage={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};pipeline.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT;
      pipeline.stage.module=module;pipeline.stage.pName="main";pipeline.stage.pSpecializationInfo=&specialization;
      check(vkCreateComputePipelines(device_,VK_NULL_HANDLE,1,&pipeline,nullptr,&result));
      vkDestroyShaderModule(device_,module,nullptr);return result;
    } catch(...) {if(module)vkDestroyShaderModule(device_,module,nullptr);throw;}
  };
  VkPipeline camera{},seed{},occlusion{};
  try {
    camera=create(choose(camera_cull_comp_classes_spv,camera_profile_cull_comp_classes_spv,
        camera_tree_cull_comp_classes_spv,camera_tree_profile_cull_comp_classes_spv,
        camera_lod_cull_comp_classes_spv,camera_lod_profile_cull_comp_classes_spv),computeLayout_,0);
    if(occluderPipeline_) {
      seed=create(choose(camera_seed_cull_comp_classes_spv,camera_seed_profile_cull_comp_classes_spv,
          camera_tree_seed_cull_comp_classes_spv,camera_tree_seed_profile_cull_comp_classes_spv,
          camera_lod_seed_cull_comp_classes_spv,camera_lod_seed_profile_cull_comp_classes_spv),computeLayout_,occluderIndices_);
      occlusion=create(choose(camera_occlusion_cull_comp_classes_spv,camera_occlusion_profile_cull_comp_classes_spv,
          camera_tree_occlusion_cull_comp_classes_spv,camera_tree_occlusion_profile_cull_comp_classes_spv,
          camera_lod_occlusion_cull_comp_classes_spv,camera_lod_occlusion_profile_cull_comp_classes_spv),occlusionLayout_,0);
    }
  } catch(...) {
    if (camera) vkDestroyPipeline(device_, camera, nullptr);
    if (seed) vkDestroyPipeline(device_, seed, nullptr);
    if (occlusion) vkDestroyPipeline(device_, occlusion, nullptr);
    report(false);
    throw;
  }
  classPipeline_=camera;classOccluderPipeline_=seed;classOcclusionPipeline_=occlusion;
  report(true);
}
bool CameraWork::supportsWireframe(std::span<const Draw> draws, size_t instances) const {
  if (mode_ == Mode::Indexed || maxDraws_ < blockSize ||
      instances > maxRange_ / sizeof(Instance)) return false;
  const uint64_t limit = std::min(uint64_t(maxGroups_)*blockSize,
      uint64_t(maxRange_/sizeof(Record)/blockSize)*blockSize);
  uint64_t count=0;
  for(const auto& draw:draws) if(draw.indexCount) {
    if(draw.instanceCount > limit-count) return false;
    count+=draw.instanceCount;
  }
  return true;
}
void CameraWork::prepare(unsigned index, std::span<const Draw> draws,
                         InstanceView instances, VkBuffer instanceBuffer, VkBuffer edgeCounts, VkDeviceSize edgeCountBytes, std::span<const uint32_t> edgeCountIndices, std::span<const uint32_t> materialClasses, std::span<const uint8_t> materialCoverage, bool allowLod, std::span<const uint32_t> conditions, VkDescriptorBufferInfo conditionFlags, const DrawMetadataOwners& metadata, const GpuTransformClasses& transformClasses) try {
  auto &slot = slots_.at(index);
  slot.coverageChecks = slot.metadataScans = 0;
  // Only retired slots may be prepared. A failed setup invalidates its local
  // readiness, without changing any published immutable plan or other slot.
  struct PlanGuard {
    Slot& slot;
    bool complete{};
    ~PlanGuard() { if (!complete) slot.planValid = false; }
  } guard{slot};
  const bool classified=transformClasses.flags.buffer!=VK_NULL_HANDLE;
  if(classified) {
    if(!gpuClassesSupported_ || transformClasses.firstGpuInstance>instances.size() || instances.size()>UINT32_MAX ||
       transformClasses.flags.range!=VkDeviceSize(instances.size())*4 || !transformClasses.flags.range ||
       transformClasses.flags.range>maxRange_ || transformClasses.flags.offset%4 ||
       transformClasses.flags.offset%storageAlignment_ ||
       transformClasses.flags.offset>UINT64_MAX-transformClasses.flags.range)
      throw std::invalid_argument("Invalid GPU camera transform classes");
    prepareClassPipelines();
  }
  if(!materialClasses.empty() && materialClasses.size()!=instances.size()) throw std::invalid_argument("Material class count differs from instances");
  if(!materialCoverage.empty() && materialCoverage.size()!=instances.size()) throw std::invalid_argument("Material coverage count differs from instances");
  if(mode_==Mode::MeshEdges && (!edgeCounts || edgeCountIndices.size()!=draws.size()))
    throw std::invalid_argument("Missing dense mesh-edge count indices");
  if (!conditions.empty()) {
    if (mode_ != Mode::Indexed || !conditionFlags.buffer ||
        conditionFlags.offset % 4 || !conditionFlags.range || conditionFlags.range % 4 ||
        conditionFlags.range > (1u << 20) * sizeof(uint32_t))
      throw std::invalid_argument("Invalid conditional camera work");
  } else conditionFlags = {};
  // LOD can select appended canonical indices after preparation. Until those
  // generations have their own rebased stream, keep the entire plan canonical.
  const bool rebaseAllowed=mode_==Mode::Indexed && rasterIndices_ &&
      !rasterIndices_->ranges.empty() && !(lod_ && allowLod);
  const auto capacityFailure=[&](const char* message) {
    if(rebaseAllowed)throw Unavailable(message);
    throw std::runtime_error(message);
  };
  const auto sameDraw = [](const Draw &a, const Draw &b) {
    return a.firstIndex == b.firstIndex && a.indexCount == b.indexCount &&
           a.firstInstance == b.firstInstance && a.instanceCount == b.instanceCount &&
           a.boundsMin == b.boundsMin && a.boundsMax == b.boundsMax &&
           a.cullBackFaces == b.cullBackFaces &&
           a.frontFaceClockwise == b.frontFaceClockwise;
  };
  auto coverage = [&](size_t i) {
    ++slot.coverageChecks;
    return needsMaterialCoverage(instances.material(i),
                                 !materialCoverage.empty() && materialCoverage[i]);
  };
  auto sameMetadata = [&](const ImmutableSpanIdentity& identity,
                          const std::shared_ptr<const void>& owner,
                          auto values, const auto& previous) {
    if(values.size()!=previous.size()) return false;
    if(values.empty() || identity.matches(owner,values)) return true;
    ++slot.metadataScans;
    return std::equal(values.begin(),values.end(),previous.begin());
  };
  auto matches = [&](const std::shared_ptr<const Inputs>& candidate,const PlanObservation& observed) {
    if(!candidate ||
       candidate->rebaseAllowed!=rebaseAllowed ||
       candidate->conditionBytes!=conditionFlags.range ||
       candidate->instanceCount!=instances.size() ||
       (mode_==Mode::MeshEdges && (candidate->edgeCountBytes!=edgeCountBytes ||
        !sameMetadata({}, {}, edgeCountIndices,candidate->plannedEdgeIndices))) ||
       candidate->plannedDraws.size()!=draws.size() ||
       (!draws.empty() && !observed.drawIdentity.matches(metadata.draws,draws) &&
        (++slot.metadataScans,!std::equal(draws.begin(),draws.end(),candidate->plannedDraws.begin(),sameDraw))) ||
       !sameMetadata(observed.conditionIdentity,metadata.conditions,conditions,candidate->plannedConditions) ||
       !sameMetadata(observed.classIdentity,metadata.materials,materialClasses,candidate->plannedClasses) ||
       !sameMetadata(observed.coverageIdentity,metadata.materials,materialCoverage,candidate->plannedMaterialCoverage))
      return false;
    if(mode_!=Mode::Indexed || candidate->scratch.empty()) return true;
    // The shared plan's most recent checked watermark avoids repeating the
    // same material-history walk for each slot. Missing history still scans
    // current coverage, and borrowed callers retain the full comparison path.
    const bool sparse=instances.changesSince(observed.instanceVersion,slot.changedInstances,instanceMaterialBytes);
    if(!sparse) slot.changedInstances.assign(1,{0,instances.size()});
    for(const auto range:slot.changedInstances)
      for(size_t i=range.first;i<range.first+range.count;++i)
        if(candidate->plannedCoverage[i]!=coverage(i)) return false;
    return true;
  };
  std::shared_ptr<const Inputs> inputs;
  std::shared_ptr<const Plan> chosen;
  if(latestPlan_ && matches(latestPlan_->inputs,latestObservation_)) {
    inputs=latestPlan_->inputs;
    if(latestPlan_->classified==classified) chosen=latestPlan_;
    else if(slot.planValid && slot.plan && slot.plan->inputs==inputs && slot.plan->classified==classified)
      chosen=slot.plan;
  } else if(slot.planValid && slot.plan && slot.plan!=latestPlan_ &&
            matches(slot.plan->inputs,slot.observation)) {
    inputs=slot.plan->inputs;
    if(slot.plan->classified==classified) chosen=slot.plan;
  }
  std::shared_ptr<Inputs> nextInputs;
  if(!inputs) {
    if(!conditions.empty()) {
      uint64_t count=0;
      for(const auto& draw:draws) if(draw.indexCount) count+=draw.instanceCount;
      if(count!=conditions.size()) throw std::invalid_argument("Invalid conditional camera work");
      ++slot.metadataScans;
      for(auto condition:conditions)
        if(condition!=UINT32_MAX && condition>=conditionFlags.range/4)
          throw std::invalid_argument("Camera condition outside status buffer");
    }
    nextInputs=std::make_shared<Inputs>(device_);
    auto& data=*nextInputs;
    data.conditionBytes=conditionFlags.range;data.instanceCount=instances.size();
    data.rebaseAllowed=rebaseAllowed;
    if(mode_==Mode::MeshEdges) {
      data.edgeCountBytes=edgeCountBytes;
      data.plannedEdgeIndices.assign(edgeCountIndices.begin(),edgeCountIndices.end());
    }
    auto& records=data.scratch;
    data.plannedConditions.assign(conditions.begin(),conditions.end());
    data.plannedDraws.assign(draws.begin(),draws.end());
    data.plannedClasses.assign(materialClasses.begin(),materialClasses.end());
    data.plannedMaterialCoverage.assign(materialCoverage.begin(),materialCoverage.end());
    const bool anyDraw=std::any_of(draws.begin(),draws.end(),[](const Draw& draw){return draw.indexCount!=0;});
    if(anyDraw && instances.size()>maxRange_/sizeof(Instance))
      throw std::runtime_error("Camera work exceeds device storage range");
    if(mode_==Mode::Indexed && anyDraw) {
      data.plannedCoverage.resize(instances.size());
      for(size_t i=0;i<instances.size();++i) data.plannedCoverage[i]=coverage(i);
    }
    // Indexed work may visit instances in any order: every record carries its
    // own instance and the opaque/cutout passes depend on depth, not order.
    // Group equal render state so blocks fill and batches stay few. Per-draw
    // values and the condition index travel with each instance.
    struct DrawFacts { uint32_t root{}; std::optional<int32_t> baseVertex; };
    struct Item { uint32_t draw{}, instance{}; size_t condition{}; Batch batch; };
    std::vector<DrawFacts> facts(draws.size());
    std::vector<Item> items;
    {
      size_t conditionIndex=0;
      for(size_t drawIndex=0;drawIndex<draws.size();++drawIndex) {
        const auto& draw=draws[drawIndex];
        if(mode_==Mode::MeshEdges && (uint64_t(edgeCountIndices[drawIndex])+1)*4>edgeCountBytes)
          throw std::invalid_argument("Mesh-edge count index outside GPU buffer");
        if(!draw.indexCount) continue;
        if(uint64_t(draw.firstInstance)+draw.instanceCount>instances.size())
          throw std::invalid_argument("Camera draw outside instance table");
        auto& fact=facts[drawIndex];
        fact.root=meshletMode_?geometryRoot(draw):0u;
        fact.baseVertex=rebaseAllowed
            ? rasterIndices_->baseVertex(draw.firstIndex,draw.indexCount)
            : std::optional<int32_t>{};
        bool registeredLod=false;
        for(uint32_t i=0;i<draw.instanceCount;++i) {
          const uint32_t instanceIndex=draw.firstInstance+i;
          Batch batch=mode_!=Mode::Indexed?Batch{}:Batch{bool(data.plannedCoverage[instanceIndex]),
              draw.cullBackFaces,draw.frontFaceClockwise};
          if(!materialClasses.empty()) batch.materialClass=materialClasses[instanceIndex];
          batch.rebasedIndices=fact.baseVertex.has_value();
          if(lodMode_ && !batch.opacity && !registeredLod) {registerLod(draw);registeredLod=true;}
          items.push_back({uint32_t(drawIndex),instanceIndex,conditionIndex++,batch});
        }
      }
      // Default "draw": group each draw's instances by state. Draw order is
      // kept, so coplanar ties between draws still resolve in plan order.
      // "1" sorts globally (fewest batches; ties may resolve differently) and
      // "0" keeps instance order.
      // Large scenes default to the global sort: plan-order batches there
      // reached 30k pipeline binds per pass and starved the GPU at submit.
      const char* sortSetting=std::getenv("OVR_CAMERA_STATE_SORT");
      const bool globalSort=sortSetting ? std::strcmp(sortSetting,"1")==0 : largeScene_;
      const bool drawSort=!globalSort && (!sortSetting || std::strcmp(sortSetting,"0")!=0);
      const auto stateKey=[](const Item& item) {
        const auto& v=item.batch;
        return std::tuple(v.materialClass,v.opacity,v.cull,v.clockwise,v.rebasedIndices);
      };
      if(mode_==Mode::Indexed && globalSort)
        std::stable_sort(items.begin(),items.end(),[&](const Item& a,const Item& b) {
          return stateKey(a)<stateKey(b);
        });
      else if(mode_==Mode::Indexed && drawSort)
        std::stable_sort(items.begin(),items.end(),[&](const Item& a,const Item& b) {
          return a.draw!=b.draw ? a.draw<b.draw : stateKey(a)<stateKey(b);
        });
    }
    uint32_t used=blockSize;
    for(const auto& item:items) {
      {
        const auto& draw=draws[item.draw];
        const size_t drawIndex=item.draw;
        const auto root=facts[drawIndex].root;
        const auto& baseVertex=facts[drawIndex].baseVertex;
        const uint32_t instanceIndex=item.instance;
        const size_t conditionIndex=item.condition;
        const Batch batch=item.batch;
        if(used==blockSize || data.blocks.back().materialClass!=batch.materialClass ||
           data.blocks.back().opacity!=batch.opacity || data.blocks.back().cull!=batch.cull ||
           data.blocks.back().clockwise!=batch.clockwise ||
           data.blocks.back().rebasedIndices!=batch.rebasedIndices) {
          if(data.blocks.size()>=maxGroups_) capacityFailure("Camera work exceeds dispatch block capacity");
          records.resize(data.blocks.size()*blockSize);
          if(rebaseAllowed)data.vertexOffsets.resize(records.size());
          data.blocks.push_back(batch);used=0;
          data.blocks.back().firstCommand=uint32_t(records.size());
          data.blocks.back().maxCommands=blockSize;
        }
        Record record;
        std::copy(draw.boundsMin.begin(),draw.boundsMin.end(),record.lower.begin());
        std::copy(draw.boundsMax.begin(),draw.boundsMax.end(),record.upper.begin());
        record.draw={draw.firstIndex,draw.indexCount,instanceIndex,mode_==Mode::MeshEdges?edgeCountIndices[drawIndex]:root};
        if(lodMode_ && !batch.opacity) {
          const uint64_t key=(uint64_t(draw.firstIndex)<<32)|draw.indexCount;
          if(!data.lodTargets.empty() && data.lodTargets.back().key==key &&
             data.lodTargets.back().first+data.lodTargets.back().count==records.size())
            ++data.lodTargets.back().count;
          else data.lodTargets.push_back({key,uint32_t(records.size()),1});
        }
        if(!conditions.empty() && conditions[conditionIndex]!=UINT32_MAX) {
          record.lower[3]=float(conditions[conditionIndex]+1);
          record.upper[3]=float(conditionFlags.range/sizeof(uint32_t));
        }
        records.push_back(record);++used;
        if(rebaseAllowed)data.vertexOffsets.push_back(baseVertex.value_or(0));
        // Accumulate only real records, not the block padding inserted above
        // or below. Retaining these estimates with Inputs makes slot adoption
        // and transform-only updates independent of instance count.
        auto& estimate=data.workEstimate;
        saturatingAdd(estimate.candidateIndices,draw.indexCount);
        saturatingAdd(estimate.candidateRecords,1);
        if(baseVertex) {
          saturatingAdd(estimate.rebasedIndices,draw.indexCount);
          saturatingAdd(estimate.rebasedRecords,1);
        }
        if(mode_==Mode::Indexed && occluderIndices_ &&
           draw.indexCount<=occluderIndices_) {
          saturatingAdd(estimate.seedIndices,draw.indexCount);
          saturatingAdd(estimate.seedRecords,1);
          if(!batch.opacity) {
            saturatingAdd(estimate.opaqueSeedIndices,draw.indexCount);
            saturatingAdd(estimate.opaqueSeedRecords,1);
          }
        }
      }
    }
    records.resize(data.blocks.size()*blockSize);
    if(rebaseAllowed)data.vertexOffsets.resize(records.size());
    // LOD record updates look targets up by geometry key.
    std::stable_sort(data.lodTargets.begin(),data.lodTargets.end(),
        [](const auto& a,const auto& b){return a.key<b.key;});
    if(records.size()>maxRange_/sizeof(Record))
      capacityFailure("Camera work exceeds device storage range");
    data.cullBlocks=uint32_t(std::count_if(data.blocks.begin(),data.blocks.end(),[](const Batch& b){return b.cull;}));
    if(!records.empty()) {
      const VkDeviceSize bytes=records.size()*sizeof(Record);
      if(deviceInputs_) {
        data.records=allocate(bytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,false);
        data.recordStaging=allocate(bytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,true,true);
        std::memcpy(data.recordStaging.mapped,records.data(),bytes);
      } else {
        data.records=allocate(bytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,true);
        std::memcpy(data.records.mapped,records.data(),bytes);
      }
    }
    inputs=nextInputs;
  }
  std::shared_ptr<Plan> next;
  if(!chosen) {
    next=std::make_shared<Plan>();
    auto& plan=*next;
    plan.inputs=inputs;plan.classified=classified;
    plan.blocks=inputs->blocks;plan.cullBlocks=inputs->cullBlocks;
    const uint64_t outputBlocks=plan.blocks.size()+(classified?2ull*plan.cullBlocks:0);
    if(outputBlocks>UINT32_MAX || outputBlocks>maxRange_/(2*sizeof(uint32_t)))
      capacityFailure("Oriented camera counts exceed storage range");
    plan.outputBlocks=uint32_t(outputBlocks);
    if(meshletMode_ && outputBlocks) {
      plan.commandRuns=uint32_t(std::min({uint64_t(commandRunLimit(largeScene_)),uint64_t(maxDraws_/blockSize),
          uint64_t(maxRange_/(outputBlocks*blockSize*sizeof(VkDrawIndexedIndirectCommand)))}));
      if(!plan.commandRuns) capacityFailure("Camera commands exceed device storage range");
      for(auto& batch:plan.blocks) {batch.firstCommand*=plan.commandRuns;batch.maxCommands*=plan.commandRuns;}
    }
    prepareBatches(plan);
    plan.auxiliaryBytes+=conditionFlags.range;
    if(plan.auxiliaryBytes>maxRange_) {
      if(rebaseAllowed)throw Unavailable("Conditional rebased camera metadata exceeds storage range");
      throw std::length_error("Conditional camera metadata exceeds storage range");
    }
    chosen=next;
  }
  const auto& plan=*chosen;
  const auto& records=plan.inputs->scratch;
  const bool changedPlan=!slot.planValid || slot.plan!=chosen;
  const bool adopted=!next && slot.plan!=chosen;
  const size_t commandCapacity=size_t(plan.outputBlocks)*blockSize*plan.commandRuns;
  size_t countBytes=size_t(plan.outputBlocks)*2*sizeof(uint32_t);
  if(commandCapacity>maxRange_/sizeof(VkDrawIndexedIndirectCommand) || countBytes>maxRange_)
    capacityFailure("Oriented camera commands exceed storage range");
  // Reserve only resources that actually grow. In particular, switching the
  // winding-plane layout must not replace record-count-sized history/LOD data.
  Buffer commands,counts,reasons,history,lods,compactCommands,reasonsStaging,lodsStaging;
  // Per-record LOD records followed by the shared level table.
  const size_t lodEntries=records.size()+lodTableCapacity();
  slot.parallelCompact=false;
  try {
    if(commandCapacity>slot.commandCapacity)
      commands=allocate(commandCapacity*sizeof(VkDrawIndexedIndirectCommand),
          VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_SRC_BIT,false);
    if(countBytes>slot.countCapacity)
      counts=allocate(countBytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_SRC_BIT,profile_);
    if(mode_==Mode::Indexed && plan.auxiliaryBytes>slot.auxiliaryCapacity) {
      reasons=allocate(plan.auxiliaryBytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,!deviceInputs_);
      if(deviceInputs_)reasonsStaging=allocate(plan.auxiliaryBytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,true,true);
    }
    if(occluderPipeline_ && records.size()>slot.historyCapacity)
      history=allocate(records.size()*sizeof(uint32_t),VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,false);
    if(lodMode_ && lodEntries>slot.lodCapacity) {
      lods=allocate(lodEntries*sizeof(LodRecord),VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,!deviceInputs_);
      if(deviceInputs_)lodsStaging=allocate(lodEntries*sizeof(LodRecord),VK_BUFFER_USAGE_TRANSFER_SRC_BIT,true,true);
    }
    // Reserve the baseline first. Optional scratch must not consume memory
    // needed by the mandatory final arena, history or metadata allocation.
    if(compactScatterPipeline_ && !slot.parallelUnavailable && !plan.batchGroups.empty() &&
        plan.outputBlocks<=maxRange_/(3*sizeof(uint32_t))) {
      const size_t parallelCountBytes=size_t(plan.outputBlocks)*3*sizeof(uint32_t);
      Buffer parallelCounts;
      try {
        if(commandCapacity>slot.compactCapacity)
          compactCommands=allocate(commandCapacity*sizeof(VkDrawIndexedIndirectCommand),VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,false);
        if(parallelCountBytes>slot.countCapacity)
          parallelCounts=allocate(parallelCountBytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_SRC_BIT,profile_);
        if(parallelCounts.handle) {release(counts);counts=parallelCounts;parallelCounts={};}
        slot.parallelCompact=true;
        countBytes=parallelCountBytes;
      } catch(const Unavailable&) {
        release(compactCommands);release(parallelCounts);slot.parallelUnavailable=true;
        // prepare() owns a retired slot. Its optional descriptors will no
        // longer be bound, so failed growth can reclaim the old arena too.
        release(slot.compactCommands);slot.compactCapacity=0;
      } catch(const std::bad_alloc&) {
        release(compactCommands);release(parallelCounts);slot.parallelUnavailable=true;
        release(slot.compactCommands);slot.compactCapacity=0;
      } catch(...) {
        release(compactCommands);release(parallelCounts);throw;
      }
    }
  } catch(...) {release(commands);release(counts);release(reasons);release(history);release(lods);release(compactCommands);release(reasonsStaging);release(lodsStaging);throw;}
  const auto replace=[&](Buffer& destination,Buffer& pending) {
    if(pending.handle) {release(destination);destination=pending;pending={};}
  };
  if(commands.handle) {replace(slot.commands,commands);slot.commandCapacity=commandCapacity;}
  if(compactCommands.handle) {replace(slot.compactCommands,compactCommands);slot.compactCapacity=commandCapacity;}
  if(counts.handle) {replace(slot.counts,counts);slot.countCapacity=countBytes;}
  if(reasons.handle) {replace(slot.scratchBuffer,reasons);replace(slot.scratchStaging,reasonsStaging);slot.auxiliaryCapacity=plan.auxiliaryBytes;slot.scratchDirty.clear();}
  if(history.handle) {replace(slot.seedHistory,history);slot.historyCapacity=records.size();}
  const bool lodsReplaced=lods.handle!=VK_NULL_HANDLE;
  if(lods.handle) {replace(slot.lodRecords,lods);replace(slot.lodRecordStaging,lodsStaging);slot.lodCapacity=lodEntries;slot.lodDirty.clear();}
  slot.conditionFlags=conditionFlags;slot.transformClasses=transformClasses;
  slot.lodAllowed=allowLod;slot.seedHistoryWritten=false;
  if(changedPlan) {
    slot.seedHistoryReady=false;
    uint32_t* scratch=scratchHost(slot);
    const auto written=[&](uint32_t first,size_t words) {
      if(deviceInputs_&&words)slot.scratchDirty.push_back({first,uint32_t(words)});
    };
    if(plan.vertexOffsetWords) {
      std::memcpy(scratch+plan.vertexOffsetWords,
                  plan.inputs->vertexOffsets.data(),plan.inputs->vertexOffsets.size()*sizeof(int32_t));
      written(plan.vertexOffsetWords,plan.inputs->vertexOffsets.size());
    }
    if(!plan.prefixGroups.empty()) {
      std::memcpy(scratch+plan.groupOffsetWords,
          plan.prefixGroups.data(),plan.prefixGroups.size()*sizeof(plan.prefixGroups[0]));
      written(plan.groupOffsetWords,plan.prefixGroups.size()*sizeof(plan.prefixGroups[0])/4);
    }
    if(classified && !plan.blocks.empty()) {
      auto* classes=scratch+plan.classStateOffsetWords;
      uint32_t reflected=uint32_t(plan.blocks.size());
      for(size_t i=0;i<plan.blocks.size();++i) classes[i]=plan.blocks[i].cull?reflected++:UINT32_MAX;
      written(plan.classStateOffsetWords,plan.blocks.size());
    }
  }
  prepareLodUpload(index);
  // A replaced buffer has no records yet, even when the plan is unchanged.
  prepareLodRecords(index,changedPlan||lodsReplaced,plan);
  if(!records.empty()) {
    VkDescriptorBufferInfo infos[]{
      {plan.inputs->records.handle,0,records.size()*sizeof(Record)},
      {instanceBuffer,0,instances.size()*sizeof(Instance)},
      {slot.commands.handle,0,commandCapacity*sizeof(VkDrawIndexedIndirectCommand)},
      {slot.counts.handle,0,countBytes},
      {mode_==Mode::MeshEdges?edgeCounts:slot.scratchBuffer.handle?slot.scratchBuffer.handle:plan.inputs->records.handle,0,
        mode_==Mode::MeshEdges?edgeCountBytes:slot.scratchBuffer.handle?plan.auxiliaryBytes:records.size()*sizeof(Record)},
      {slot.seedHistory.handle?slot.seedHistory.handle:plan.inputs->records.handle,0,records.size()*sizeof(uint32_t)},
      {geometryBuffer_.handle?geometryBuffer_.handle:plan.inputs->records.handle,0,
        geometryBuffer_.handle?VkDeviceSize(std::max(1u,geometryNodeCapacity_))*sizeof(Record):sizeof(Record)},
      {slot.lodRecords.handle?slot.lodRecords.handle:plan.inputs->records.handle,0,
        slot.lodRecords.handle?slot.lodCapacity*sizeof(LodRecord):sizeof(LodRecord)},
      classified?transformClasses.flags:VkDescriptorBufferInfo{plan.inputs->records.handle,0,4}};
    VkWriteDescriptorSet writes[9]{};
    for(uint32_t i=0;i<storageBindings_;++i) {
      writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=slot.set;writes[i].dstBinding=i;
      writes[i].descriptorCount=1;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;writes[i].pBufferInfo=&infos[i];
    }
    vkUpdateDescriptorSets(device_,storageBindings_,writes,0,nullptr);
    if(slot.parallelCompact) {
      infos[2].buffer=slot.compactCommands.handle;
      for(uint32_t i=0;i<storageBindings_;++i)writes[i].dstSet=slot.cullSet;
      vkUpdateDescriptorSets(device_,storageBindings_,writes,0,nullptr);
      const VkDescriptorBufferInfo compactInfos[]{
        infos[2],{slot.commands.handle,0,commandCapacity*sizeof(VkDrawIndexedIndirectCommand)},
        infos[3],infos[4]};
      for(uint32_t i=0;i<4;++i) {
        writes[i].dstSet=slot.compactSet;writes[i].pBufferInfo=&compactInfos[i];
      }
      vkUpdateDescriptorSets(device_,4,writes,0,nullptr);
    }
  }
  slot.plan=chosen;
  slot.inputUploadsRecorded=false;
  slot.observation.instanceVersion=instances.version();
  slot.observation.drawIdentity.remember(metadata.draws,draws);
  slot.observation.classIdentity.remember(metadata.materials,materialClasses);
  slot.observation.coverageIdentity.remember(metadata.materials,materialCoverage);
  slot.observation.conditionIdentity.remember(metadata.conditions,conditions);
  slot.planValid=true;
  if(next) {
    next->generation=++planStats_.builds;
    planStats_.recordUploads+=bool(nextInputs) && !records.empty();
  }
  if(adopted) ++planStats_.adoptions;
  latestPlan_=chosen;latestObservation_=slot.observation;
  if(changedPlan && std::getenv("OVR_PROFILE_NATIVE_PHASES")) {
    const auto& estimate=plan.inputs->workEstimate;
    uint32_t maxCompactBlocks = 0;
    for (const auto &group : plan.batchGroups)
      maxCompactBlocks = std::max(maxCompactBlocks, group[1]);
    const uint32_t maxBatchBlocks =
        std::max(uint32_t(!plan.batches.empty()), maxCompactBlocks);
    const size_t rebasedBatches=std::count_if(plan.batches.begin(),plan.batches.end(),
        [](const Batch& batch){return batch.rebasedIndices;});
    std::fprintf(stderr,"OVRCAMERAPLAN slot=%u gpu_classes=%u records=%zu blocks=%zu cull_blocks=%u output_blocks=%u runs=%u command_capacity=%zu indirect_bytes=%llu resident_indirect_bytes=%llu plan=%llu built=%u adopted=%u builds=%llu adoptions=%llu record_uploads=%llu new_inputs=%u candidate_indices=%llu candidate_records=%llu seed_indices=%llu seed_records=%llu opaque_seed_indices=%llu opaque_seed_records=%llu batches=%zu compact_groups=%zu max_batch_blocks=%u max_compact_blocks=%u parallel_compaction=%u compact_scratch_bytes=%llu rebased_indices=%llu rebased_records=%llu rebased_batches=%zu\n",
        index,unsigned(classified),records.size(),plan.blocks.size(),plan.cullBlocks,plan.outputBlocks,plan.commandRuns,
        commandCapacity,(unsigned long long)(commandCapacity*sizeof(VkDrawIndexedIndirectCommand)),
        (unsigned long long)(slot.commandCapacity*sizeof(VkDrawIndexedIndirectCommand)),
        (unsigned long long)plan.generation,unsigned(bool(next)),unsigned(adopted),
        (unsigned long long)planStats_.builds,(unsigned long long)planStats_.adoptions,(unsigned long long)planStats_.recordUploads,unsigned(bool(nextInputs)),
        (unsigned long long)estimate.candidateIndices,(unsigned long long)estimate.candidateRecords,
        (unsigned long long)estimate.seedIndices,(unsigned long long)estimate.seedRecords,
        (unsigned long long)estimate.opaqueSeedIndices,(unsigned long long)estimate.opaqueSeedRecords,
        plan.batches.size(), plan.batchGroups.size(), maxBatchBlocks, maxCompactBlocks,
        unsigned(slot.parallelCompact),
        static_cast<unsigned long long>(slot.compactCapacity*sizeof(VkDrawIndexedIndirectCommand)),
        static_cast<unsigned long long>(estimate.rebasedIndices),
        static_cast<unsigned long long>(estimate.rebasedRecords), rebasedBatches);
  }
  guard.complete=true;
} catch(const Unavailable&) {
  if(mode_!=Mode::Indexed || !rasterIndices_ || rasterIndices_->ranges.empty() ||
     (lod_ && allowLod))throw;
  // All unpublished inputs/pending allocations have unwound. Retired-slot
  // preparation may retry canonically; outstanding slots keep their own plans
  // and the renderer retains the companion buffer until geometry retirement.
  rasterIndices_.reset();latestPlan_.reset();latestObservation_={};
  prepare(index,draws,instances,instanceBuffer,edgeCounts,edgeCountBytes,
      edgeCountIndices,materialClasses,materialCoverage,allowLod,conditions,
      conditionFlags,metadata,transformClasses);
} catch(const std::bad_alloc&) {
  if(mode_!=Mode::Indexed || !rasterIndices_ || rasterIndices_->ranges.empty() ||
     (lod_ && allowLod))throw;
  rasterIndices_.reset();latestPlan_.reset();latestObservation_={};
  prepare(index,draws,instances,instanceBuffer,edgeCounts,edgeCountBytes,
      edgeCountIndices,materialClasses,materialCoverage,allowLod,conditions,
      conditionFlags,metadata,transformClasses);
}

void CameraWork::record(VkCommandBuffer command, unsigned index, const std::array<float,16> &matrix, bool occluders, VkDescriptorSet hierarchy, uint32_t width, uint32_t height,
                        VkQueryPool timestamps, uint32_t firstTimestamp) {
  const auto stamp = [&](uint32_t offset) {
    if (timestamps)
      vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,
                            timestamps, firstTimestamp + offset);
  };
  const auto emptyTimings = [&] {
    // The renderer reads its complete retired-slot range, including empty work.
    stamp(0); stamp(1); stamp(2);
  };
  auto &slot = slots_.at(index);
  if(!slot.plan) { emptyTimings(); return; }
  // Callers record the cull outside a render pass; the first record after
  // prepare() carries any pending device-local input uploads.
  recordInputUploads(command, slot);
  if(!slot.planValid) throw std::logic_error("Camera work requires successful preparation");
  const auto& plan=*slot.plan;
  if (plan.batches.empty()) { emptyTimings(); return; }
  if(occluders && !occluderPipeline_)throw std::logic_error("Missing camera occluder pipeline");
  if(hierarchy && (!occlusionPipeline_ || !width || !height))throw std::logic_error("Missing camera hierarchy");
  const bool classified=slot.transformClasses.flags.buffer!=VK_NULL_HANDLE;
  if(occluders && profile_)
    std::fprintf(stderr,"OVRCAMERASEEDS history=%u records=%zu\n",
        unsigned(slot.seedHistoryReady),plan.inputs->scratch.size());
  if((occluders && slot.seedHistoryReady) || lodMode_ || classified) {
    VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    b.srcStageMask=classified?VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT:VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.srcAccessMask=classified?VK_ACCESS_2_MEMORY_WRITE_BIT:VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.dstAccessMask=VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};d.memoryBarrierCount=1;d.pMemoryBarriers=&b;
    vkCmdPipelineBarrier2(command,&d);
  }
  if(hierarchy) {
    // The same command/count buffers were consumed by the occluder raster pass.
    VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    b.srcStageMask=VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.srcAccessMask=VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT|VK_ACCESS_2_SHADER_READ_BIT|VK_ACCESS_2_SHADER_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;b.dstAccessMask=VK_ACCESS_2_SHADER_WRITE_BIT;
    VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};d.memoryBarrierCount=1;d.pMemoryBarriers=&b;
    vkCmdPipelineBarrier2(command,&d);
  }
  if (slot.conditionFlags.buffer) {
    // Both seed and final drawing consume this frame's completed replacement
    // status. An original replaced by a different cut is not a safe occluder;
    // failed producers retain ordinary spatial/meshlet culling and seed work.
    // Copy into the unused tail of the existing auxiliary binding; no new
    // descriptor requirement, mapped reads, or CPU visibility decision.
    VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    b.srcStageMask=VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    b.srcAccessMask=VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_TRANSFER_BIT;
    b.dstAccessMask=VK_ACCESS_2_TRANSFER_READ_BIT|VK_ACCESS_2_TRANSFER_WRITE_BIT;
    VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};d.memoryBarrierCount=1;d.pMemoryBarriers=&b;
    vkCmdPipelineBarrier2(command,&d);
    const VkBufferCopy copy{slot.conditionFlags.offset,
        plan.auxiliaryBytes-slot.conditionFlags.range,slot.conditionFlags.range};
    vkCmdCopyBuffer(command,slot.conditionFlags.buffer,slot.scratchBuffer.handle,1,&copy);
    b.srcStageMask=VK_PIPELINE_STAGE_2_TRANSFER_BIT;b.srcAccessMask=VK_ACCESS_2_TRANSFER_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.dstAccessMask=VK_ACCESS_2_SHADER_READ_BIT|VK_ACCESS_2_SHADER_WRITE_BIT;
    vkCmdPipelineBarrier2(command,&d);
  }
  auto layout=hierarchy?occlusionLayout_:computeLayout_;
  const auto pipeline=classified?(hierarchy?classOcclusionPipeline_:occluders?classOccluderPipeline_:classPipeline_):
      (hierarchy?occlusionPipeline_:occluders?occluderPipeline_:pipeline_);
  vkCmdBindPipeline(command,VK_PIPELINE_BIND_POINT_COMPUTE,pipeline);
  VkDescriptorSet sets[]{slot.parallelCompact?slot.cullSet:slot.set,hierarchy};
  vkCmdBindDescriptorSets(command,VK_PIPELINE_BIND_POINT_COMPUTE,layout,0,hierarchy?2:1,sets,0,nullptr);
  vkCmdPushConstants(command,layout,VK_SHADER_STAGE_COMPUTE_BIT,0,64,matrix.data());
  if(meshletMode_ || occluderPipeline_ || classified) {
    const uint32_t work[]{width,height,uint32_t(slot.seedHistoryReady) | (uint32_t(slot.lodAllowed) << 1),plan.commandRuns};
    vkCmdPushConstants(command,layout,VK_SHADER_STAGE_COMPUTE_BIT,64,16,work);
  }
  if(classified) {
    const uint32_t classes[]{uint32_t(slot.transformClasses.cullCollapsed),slot.transformClasses.firstGpuInstance,
                            plan.classStateOffsetWords,plan.cullBlocks};
    vkCmdPushConstants(command,layout,VK_SHADER_STAGE_COMPUTE_BIT,80,sizeof(classes),classes);
  }
  // Match the renderer's existing pass-timestamp policy. These optional query
  // writes add no barriers or waits; compaction's existing dependency belongs
  // to its interval, while setup/final publication stay in the aggregate.
  stamp(0);
  vkCmdDispatch(command, uint32_t(plan.blocks.size()), 1, 1);
  stamp(1);
  recordCompaction(command,slot);
  stamp(2);
  if(hierarchy)slot.seedHistoryWritten=true;
  VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  barrier.dstStageMask = VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT | VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT;
  barrier.dstAccessMask = VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
  if (profile_) {
    barrier.dstStageMask |= VK_PIPELINE_STAGE_2_HOST_BIT;
    barrier.dstAccessMask |= VK_ACCESS_2_HOST_READ_BIT;
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1; dependency.pMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(command, &dependency);
}
void CameraWork::submitted(unsigned index) {
  submitLodUpload(index);
  auto& slot=slots_.at(index);
  if(slot.seedHistoryWritten)slot.seedHistoryReady=true;
  // The copies recorded for this submission have been enqueued.
  if(slot.recordsPending)slot.recordsPending->recordsUploaded=true;
  slot.recordsPending=nullptr;
  if(slot.inputUploadsRecorded){slot.lodDirty.clear();slot.scratchDirty.clear();}
  slot.inputUploadsRecorded=false;
}
void CameraWork::recordInputUploads(VkCommandBuffer command, Slot& slot) {
  if(!deviceInputs_||!slot.plan||slot.inputUploadsRecorded)return;
  slot.inputUploadsRecorded=true;
  bool copied=false;
  const auto& inputs=*slot.plan->inputs;
  if(!inputs.recordsUploaded && inputs.recordStaging.handle) {
    const VkBufferCopy copy{0,0,VkDeviceSize(inputs.scratch.size())*sizeof(Record)};
    vkCmdCopyBuffer(command,inputs.recordStaging.handle,inputs.records.handle,1,&copy);
    slot.recordsPending=&inputs;copied=true;
  }
  const auto upload=[&](const std::vector<std::array<uint32_t,2>>& ranges,VkBuffer source,
                        VkBuffer destination,VkDeviceSize unit) {
    if(ranges.empty()||!source||!destination)return;
    // Copy regions must not overlap: sort, then merge touching ranges.
    auto sorted=ranges;
    std::sort(sorted.begin(),sorted.end());
    std::vector<VkBufferCopy> copies;
    copies.reserve(sorted.size());
    for(const auto& [first,count]:sorted) {
      const VkDeviceSize offset=VkDeviceSize(first)*unit,bytes=VkDeviceSize(count)*unit;
      if(!copies.empty() && offset<=copies.back().srcOffset+copies.back().size) {
        copies.back().size=std::max(copies.back().size,offset+bytes-copies.back().srcOffset);
        continue;
      }
      copies.push_back({offset,offset,bytes});
    }
    vkCmdCopyBuffer(command,source,destination,uint32_t(copies.size()),copies.data());
    copied=true;
  };
  upload(slot.scratchDirty,slot.scratchStaging.handle,slot.scratchBuffer.handle,4);
  upload(slot.lodDirty,slot.lodRecordStaging.handle,slot.lodRecords.handle,sizeof(LodRecord));
  if(!copied)return;
  VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  barrier.srcStageMask=VK_PIPELINE_STAGE_2_COPY_BIT;
  barrier.srcAccessMask=VK_ACCESS_2_TRANSFER_WRITE_BIT;
  barrier.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT|VK_PIPELINE_STAGE_2_COPY_BIT;
  barrier.dstAccessMask=VK_ACCESS_2_SHADER_READ_BIT|VK_ACCESS_2_SHADER_WRITE_BIT|VK_ACCESS_2_TRANSFER_WRITE_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount=1;dependency.pMemoryBarriers=&barrier;
  vkCmdPipelineBarrier2(command,&dependency);
}
void CameraWork::report(unsigned index) const {
  if (!profile_) return;
  const auto &slot = slots_.at(index);
  if(!slot.plan) return;
  const auto& plan=*slot.plan;
  if(plan.inputs->scratch.empty()) return;
  uint64_t input = 0, surviving = 0;
  for (const auto &record : plan.inputs->scratch) input += record.draw[1] != 0;
  const auto *counts = static_cast<const uint32_t *>(slot.counts.mapped);
  uint64_t nonemptyBlocks=0, stateRuns=0, activeRuns=0;
  bool activeRun=false;
  const size_t bins=slot.transformClasses.flags.buffer?3:1;
  const size_t blockCount=plan.outputBlocks;
  Batch previous{};
  size_t i=0;
  for(size_t bin=0;bin<bins;++bin) for(auto batch:plan.blocks) {
    if(bin && !batch.cull)continue;
    surviving += counts[i];
    nonemptyBlocks += counts[i]!=0;
    if(bin==1)batch.clockwise=!batch.clockwise;
    if(bin==2)batch.cull=false;
    const bool newRun=i==0 || batch.opacity!=previous.opacity ||
        batch.cull!=previous.cull || batch.clockwise!=previous.clockwise ||
        batch.materialClass!=previous.materialClass ||
        batch.rebasedIndices!=previous.rebasedIndices;
    if(newRun){activeRuns+=activeRun;++stateRuns;activeRun=false;}
    activeRun|=counts[i]!=0;
    previous=batch;++i;
  }
  activeRuns+=activeRun;
  uint64_t submitted=0;
  for(const auto& batch:plan.batches)submitted+=counts[batch.countIndex];
  if(submitted!=surviving)throw std::runtime_error("Compacted camera batch counts differ from visibility output");
  std::fprintf(stderr,"OVRCAMERABATCH blocks=%zu nonempty=%llu state-runs=%llu active-runs=%llu submitted-batches=%zu\n",
      blockCount,(unsigned long long)nonemptyBlocks,
      (unsigned long long)stateRuns,(unsigned long long)activeRuns,plan.batches.size());
  std::fprintf(stderr, "%s input=%llu surviving=%llu blocks=%zu capacity=%zu\n",
    mode_ != Mode::Indexed ? "OVRWIREWORK" : "OVRCAMERAWORK",
    (unsigned long long)input, (unsigned long long)surviving, blockCount, plan.inputs->scratch.size());
  if(meshletMode_)
    std::fprintf(stderr,"OVRGEOMETRYWORK nodes=%zu records=%zu command-capacity=%zu commands=%llu\n",
        geometryNodes_.size(),plan.inputs->scratch.size(),size_t(plan.outputBlocks)*blockSize*plan.commandRuns,(unsigned long long)surviving);
  if(mode_==Mode::Indexed && slot.scratchBuffer.mapped) {
    // Read the diagnostic buffer once in bulk. Do not repeatedly traverse
    // mapped BAR memory while aggregating geometry and rejection causes.
    const size_t stride=meshletMode_?3:1;
    std::vector<uint32_t> reasons(plan.inputs->scratch.size()*stride);
    std::memcpy(reasons.data(),slot.scratchBuffer.mapped,reasons.size()*sizeof(uint32_t));
    if (lodMode_) {
      // Diagnostic only: one bulk read after the submission fence. Shipping
      // scheduling never reads visibility or LOD selection back to the CPU.
      std::vector<LodRecord> lodRecords(plan.inputs->scratch.size());
      std::memcpy(lodRecords.data(),slot.lodRecords.mapped,lodRecords.size()*sizeof(LodRecord));
      uint64_t selected=0, originalIndices=0, emittedIndices=0;
      constexpr const char* lodNames[]{"invisible","no-candidate","disabled","invalid",
          "clip-crossing","projected-error","selected","material-coverage"};
      std::array<uint64_t,std::size(lodNames)> lodCounts{},lodOriginal{},lodEmitted{};
      struct LodGeometry { uint64_t records{},original{},candidate{},emitted{}; };
      std::unordered_map<uint64_t,LodGeometry> lodGeometry;
      for (size_t i=0;i<lodRecords.size();++i) if (reasons[i*stride+1]) {
        auto cause=(reasons[i*stride]>>12)&15u;
        if(cause>=7u)throw std::runtime_error("Invalid LOD selection reason");
        // These inputs deliberately have no LOD target. Distinguish them from
        // pending/rejected preparation using the retained frame's batch plan.
        if(cause==1u && plan.blocks[i/blockSize].opacity)cause=7u;
        ++lodCounts[cause];lodOriginal[cause]+=plan.inputs->scratch[i].draw[1];
        lodEmitted[cause]+=reasons[i*stride+2];
        auto& geometry=lodGeometry[(uint64_t(plan.inputs->scratch[i].draw[0])<<32)|plan.inputs->scratch[i].draw[1]];
        ++geometry.records;geometry.original+=plan.inputs->scratch[i].draw[1];
        geometry.candidate+=lodRecords[i].count&~lodChainBit;
        geometry.emitted+=reasons[i*stride+2];
      }
      const auto lodSelected=[&](const LodRecord& r){
        return (r.count&lodChainBit)?(r.rootAndHistory&7u)!=0u:(r.rootAndHistory&1u)!=0u;};
      for (size_t i=0;i<lodRecords.size();++i) if (lodSelected(lodRecords[i]) && reasons[i*stride+1]) {
        ++selected; originalIndices+=plan.inputs->scratch[i].draw[1];
        emittedIndices+=reasons[i*stride+2];
      }
      std::fprintf(stderr,"OVRLODWORK selected=%llu original-indices=%llu emitted-indices=%llu\n",
          (unsigned long long)selected,(unsigned long long)originalIndices,(unsigned long long)emittedIndices);
      for(size_t i=0;i<std::size(lodNames);++i)
        std::fprintf(stderr,"OVRLODREASON reason=%s records=%llu original-indices=%llu emitted-indices=%llu\n",
            lodNames[i],(unsigned long long)lodCounts[i],(unsigned long long)lodOriginal[i],(unsigned long long)lodEmitted[i]);
      std::vector<std::pair<uint64_t,LodGeometry>> ranked(lodGeometry.begin(),lodGeometry.end());
      std::sort(ranked.begin(),ranked.end(),[](const auto& a,const auto& b){
        return a.second.emitted!=b.second.emitted?a.second.emitted>b.second.emitted:a.first<b.first;});
      for(size_t i=0;i<std::min(size_t(10),ranked.size());++i) {
        const auto& [key,g]=ranked[i];
        std::fprintf(stderr,"OVRLODGEOMETRY rank=%zu first-index=%u index-count=%u records=%llu original-indices=%llu candidate-indices=%llu emitted-indices=%llu\n",
            i,uint32_t(key>>32),uint32_t(key),(unsigned long long)g.records,
            (unsigned long long)g.original,(unsigned long long)g.candidate,(unsigned long long)g.emitted);
      }
    }
    constexpr const char* names[]{"padding","frustum","frustum-visible","invalid",
        "eye-crossing","depth-visible","occluded","not-seed","far-crossing","near-crossing","uncovered","hierarchy-rejected","replaced",
        "small-feature"};
    std::array<uint64_t,std::size(names)> counts{},indices{};
    std::unordered_map<uint64_t,std::pair<uint64_t,uint64_t>> geometry;
    uint64_t expected=0, budgetStops=0, rangeOverflows=0, limitedIndices=0;
    for(size_t i=0;i<plan.inputs->scratch.size();++i) {
      const auto diagnostic=reasons[i*stride];
      const auto reason=diagnostic&255u;
      if(meshletMode_) {
        budgetStops+=(diagnostic&256u)!=0;
        rangeOverflows+=(diagnostic&512u)!=0;
        if(diagnostic&768u)limitedIndices+=reasons[i*stride+2];
      }
      if(reason>=counts.size())throw std::runtime_error("Invalid camera-work diagnostic reason");
      const auto& draw=plan.inputs->scratch[i].draw;
      ++counts[reason];indices[reason]+=draw[1];
      if(reason==2 || reason==3 || reason==4 || reason==5 || reason==8 || reason==9 || reason==10) {
        expected+=meshletMode_?reasons[i*stride+1]:1;
        auto& emitted=geometry[(uint64_t(draw[0])<<32)|draw[1]];
        ++emitted.first;emitted.second+=meshletMode_?reasons[i*stride+2]:draw[1];
      }
    }
    if(expected!=surviving)throw std::runtime_error("Camera-work reasons differ from emitted commands");
    if(meshletMode_)
      std::fprintf(stderr,"OVRGEOMETRYLIMIT budget-stops=%llu range-overflows=%llu emitted-indices=%llu\n",
          (unsigned long long)budgetStops,(unsigned long long)rangeOverflows,(unsigned long long)limitedIndices);
    for(size_t i=1;i<counts.size();++i)
      std::fprintf(stderr,"OVRCAMERAREASON reason=%s records=%llu indices=%llu\n",names[i],
          (unsigned long long)counts[i],(unsigned long long)indices[i]);
    std::vector<std::pair<uint64_t,std::pair<uint64_t,uint64_t>>> sorted(geometry.begin(),geometry.end());
    std::sort(sorted.begin(),sorted.end(),[](auto a,auto b){return a.second.second!=b.second.second?a.second.second>b.second.second:a.first<b.first;});
    for(size_t i=0;i<std::min(size_t(10),sorted.size());++i) {
      const auto [key,expanded]=sorted[i];
      std::fprintf(stderr,"OVRCAMERAGEOMETRY rank=%zu first-index=%u index-count=%u instances=%llu indices=%llu\n",
          i,uint32_t(key>>32),uint32_t(key),(unsigned long long)expanded.first,(unsigned long long)expanded.second);
    }
  }
}
} // namespace ovr::detail
