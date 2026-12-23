// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "compact_diffuse.h"
#include "compact_diffuse_classify.h"
#include "compact_diffuse_compose.h"
#include "compact_diffuse_evaluate.h"
#include "compact_diffuse_resolve.h"
#include "core/extent_resource_cache.h"
#include "core/wall_profile.h"
#include "material_resolve_vert.h"
#include <array>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
constexpr uint64_t workBytes(uint32_t width, uint32_t height) {
  // Four uint32 header fields, then at most four two-word records per 2x2 cell.
  return 4 * sizeof(uint32_t) + ((uint64_t(width) + 1) / 2) *
                                    ((uint64_t(height) + 1) / 2) * 4 *
                                    (2 * sizeof(uint32_t));
}
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Compact diffuse Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer command, VkPipelineStageFlags2 src,
             VkAccessFlags2 read, VkPipelineStageFlags2 dst,
             VkAccessFlags2 write) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = src;
  memory.srcAccessMask = read;
  memory.dstStageMask = dst;
  memory.dstAccessMask = write;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(command, &dependency);
}
// compact_diffuse_control.glsl
struct Control {
  float previousViewProjection[16];
  float eyeDelta[4];
  uint32_t options;
};
static_assert(sizeof(Control) == 84);
constexpr VkFormat kHistoryFormats[2]{VK_FORMAT_R32G32_UINT,
                                      VK_FORMAT_R32G32B32A32_UINT};
} // namespace
struct CompactDiffuse::Impl {
  struct Image {
    VkImage image{};
    VkImageView view{};
    VkDeviceMemory memory{};
  };
  struct Targets {
    VkDevice device;
    // Work map, then irradiance and source history for parities 0 and 1.
    std::array<Image, 5> images{};
    bool historyLayout{};
    // Committed history: written by the last submitted frame at `parity`.
    bool historyValid{};
    unsigned parity{};
    std::array<float, 16> viewProjection{};
    std::array<double, 3> eye{};
    uint64_t key{};
    VkBuffer work{};
    VkDeviceMemory workMemory{};
    VkDeviceSize allocationBytes{};
    explicit Targets(VkDevice device) : device(device) {}
    uint64_t bytes() const noexcept { return allocationBytes; }
    ~Targets() {
      for (auto &image : images) {
        if (image.view)
          vkDestroyImageView(device, image.view, nullptr);
        if (image.image)
          vkDestroyImage(device, image.image, nullptr);
        if (image.memory)
          vkFreeMemory(device, image.memory, nullptr);
      }
      if (work)
        vkDestroyBuffer(device, work, nullptr);
      if (workMemory)
        vkFreeMemory(device, workMemory, nullptr);
    }
  };
  VkPhysicalDevice physical{};
  VkDevice device{};
  VkDescriptorSetLayout setLayout{};
  VkPipelineLayout layout{};
  VkDescriptorPool pool{};
  // Set k reads history parity k and writes parity k ^ 1.
  std::array<VkDescriptorSet, 2> sets{};
  VkPipeline classify{}, evaluate{}, resolve{}, compose{};
  bool historySupported{};
  // The frame recorded by evaluate(), committed by submitted().
  struct Pending {
    Targets *targets{};
    bool history{};
    unsigned parity{};
    std::array<float, 16> viewProjection{};
    std::array<double, 3> eye{};
    uint64_t key{};
  } pending;
  ExtentResourceCache<Targets> targets{64ull << 20};
  uint32_t width{}, height{};
  uint32_t forceFine{};
  PFN_vkCmdBeginDebugUtilsLabelEXT beginLabel{};
  PFN_vkCmdEndDebugUtilsLabelEXT endLabel{};
  void begin(VkCommandBuffer command, const char *name) {
    if (beginLabel && endLabel) {
      VkDebugUtilsLabelEXT label{VK_STRUCTURE_TYPE_DEBUG_UTILS_LABEL_EXT};
      label.pLabelName = name;
      beginLabel(command, &label);
    }
  }
  void end(VkCommandBuffer command) {
    if (beginLabel && endLabel)
      endLabel(command);
  }
  Impl(VkPhysicalDevice, VkDevice, VkDescriptorSetLayout, VkDescriptorSetLayout,
       VkPipelineCache);
  ~Impl();
  uint32_t memoryType(uint32_t bits) {
    VkPhysicalDeviceMemoryProperties properties;
    vkGetPhysicalDeviceMemoryProperties(physical, &properties);
    for (uint32_t i = 0; i < properties.memoryTypeCount; ++i)
      if ((bits & (1u << i)) && (properties.memoryTypes[i].propertyFlags &
                                 VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))
        return i;
    throw std::runtime_error("No compact diffuse image memory");
  }
  void destroy() {
    targets.clear();
    for (auto pipeline : {classify, evaluate, resolve, compose})
      if (pipeline)
        vkDestroyPipeline(device, pipeline, nullptr);
    if (layout)
      vkDestroyPipelineLayout(device, layout, nullptr);
    if (pool)
      vkDestroyDescriptorPool(device, pool, nullptr);
    if (setLayout)
      vkDestroyDescriptorSetLayout(device, setLayout, nullptr);
  }
  void prepare(uint32_t, uint32_t);
};
CompactDiffuse::Impl::Impl(VkPhysicalDevice p, VkDevice d,
                           VkDescriptorSetLayout lighting,
                           VkDescriptorSetLayout materials,
                           VkPipelineCache cache)
    : physical(p), device(d) {
  WallProfile profile("compact-diffuse-init", 0);
  VkShaderModule modules[5]{};
  try {
    if (const char *profile = std::getenv("OVR_PROFILE_GPU_LABELS");
        profile && std::string(profile) == "1") {
      beginLabel = reinterpret_cast<PFN_vkCmdBeginDebugUtilsLabelEXT>(
          vkGetDeviceProcAddr(device, "vkCmdBeginDebugUtilsLabelEXT"));
      endLabel = reinterpret_cast<PFN_vkCmdEndDebugUtilsLabelEXT>(
          vkGetDeviceProcAddr(device, "vkCmdEndDebugUtilsLabelEXT"));
    }
    constexpr VkShaderStageFlags shaderStages =
        VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutBinding bindings[6]{
        {0, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, shaderStages, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, shaderStages, nullptr}};
    for (uint32_t i = 2; i < 6; ++i)
      bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, shaderStages, nullptr};
    VkDescriptorSetLayoutCreateInfo description{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    description.bindingCount = 6;
    description.pBindings = bindings;
    check(
        vkCreateDescriptorSetLayout(device, &description, nullptr, &setLayout));
    const VkDescriptorSetLayout sets[]{lighting, materials, setLayout};
    VkPipelineLayoutCreateInfo pl{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pl.setLayoutCount = 3;
    pl.pSetLayouts = sets;
    const VkPushConstantRange push{
        VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
        sizeof(Control)};
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device, &pl, nullptr, &layout));
    VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 10},
                                 {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2}};
    VkDescriptorPoolCreateInfo dp{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    dp.maxSets = 2;
    dp.poolSizeCount = 2;
    dp.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device, &dp, nullptr, &pool));
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool;
    const VkDescriptorSetLayout layouts[]{setLayout, setLayout};
    allocate.descriptorSetCount = 2;
    allocate.pSetLayouts = layouts;
    check(vkAllocateDescriptorSets(device, &allocate, this->sets.data()));
    historySupported = true;
    for (auto format : kHistoryFormats) {
      VkImageFormatProperties properties;
      historySupported =
          historySupported &&
          vkGetPhysicalDeviceImageFormatProperties(
              physical, format, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
              VK_IMAGE_USAGE_STORAGE_BIT, 0, &properties) == VK_SUCCESS;
    }
    if (!historySupported)
      throw std::runtime_error("Compact diffuse history formats unsupported");
    const std::array<const uint32_t *, 5> code{
        compact_diffuse_classify_spv, compact_diffuse_evaluate_spv,
        compact_diffuse_resolve_spv, material_resolve_vert_spv,
        compact_diffuse_compose_spv};
    const std::array<size_t, 5> bytes{sizeof(compact_diffuse_classify_spv),
                                      sizeof(compact_diffuse_evaluate_spv),
                                      sizeof(compact_diffuse_resolve_spv),
                                      sizeof(material_resolve_vert_spv),
                                      sizeof(compact_diffuse_compose_spv)};
    for (unsigned i = 0; i < 5; ++i) {
      VkShaderModuleCreateInfo module{
          VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      module.codeSize = bytes[i];
      module.pCode = code[i];
      check(vkCreateShaderModule(device, &module, nullptr, &modules[i]));
    }
    profile.mark("resources");
    const std::array<VkPipeline *, 3> computes{&classify, &evaluate, &resolve};
    const std::array<const char *, 3> names{
        "classify-pipeline", "evaluate-pipeline", "resolve-pipeline"};
    for (unsigned i = 0; i < 3; ++i) {
      VkComputePipelineCreateInfo pipeline{
          VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      pipeline.layout = layout;
      pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      pipeline.stage.module = modules[i];
      pipeline.stage.pName = "main";
      check(vkCreateComputePipelines(device, cache, 1, &pipeline, nullptr,
                                     computes[i]));
      profile.mark(names[i]);
    }
    VkPipelineShaderStageCreateInfo stages[2]{};
    for (unsigned i = 0; i < 2; ++i) {
      stages[i] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage =
          i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module = modules[i + 3];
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
    raster.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo samples{
        VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    samples.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineColorBlendAttachmentState attachment{};
    attachment.colorWriteMask = 0xf;
    VkPipelineColorBlendStateCreateInfo blend{
        VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 1;
    blend.pAttachments = &attachment;
    const VkDynamicState states[]{VK_DYNAMIC_STATE_VIEWPORT,
                                  VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{
        VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = 2;
    dynamic.pDynamicStates = states;
    const VkFormat output = VK_FORMAT_R8G8B8A8_UNORM;
    VkPipelineRenderingCreateInfo rendering{
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount = 1;
    rendering.pColorAttachmentFormats = &output;
    VkGraphicsPipelineCreateInfo pipeline{
        VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    pipeline.pNext = &rendering;
    pipeline.stageCount = 2;
    pipeline.pStages = stages;
    pipeline.pVertexInputState = &vertex;
    pipeline.pInputAssemblyState = &assembly;
    pipeline.pViewportState = &viewport;
    pipeline.pRasterizationState = &raster;
    pipeline.pMultisampleState = &samples;
    pipeline.pColorBlendState = &blend;
    pipeline.pDynamicState = &dynamic;
    pipeline.layout = layout;
    check(vkCreateGraphicsPipelines(device, cache, 1, &pipeline, nullptr,
                                    &compose));
    profile.mark("compose-pipeline");
    if (const char *mode = std::getenv("OVR_DIFFUSE_COMPACT");
        mode && std::string(mode) == "fine")
      forceFine = 1;
    if (const char *mode = std::getenv("OVR_DIFFUSE_COMPACT");
        mode && std::string(mode) == "mask")
      forceFine = 2;
  } catch (...) {
    for (auto module : modules)
      if (module)
        vkDestroyShaderModule(device, module, nullptr);
    destroy();
    throw;
  }
  for (auto module : modules)
    vkDestroyShaderModule(device, module, nullptr);
}
CompactDiffuse::Impl::~Impl() { destroy(); }
void CompactDiffuse::Impl::prepare(uint32_t w, uint32_t h) {
  if (width == w && height == h)
    return;
  auto &storage = targets.acquire(w, h, [&] {
    auto next = std::make_unique<Targets>(device);
    for (unsigned i = 0; i < 5; ++i) {
      auto &target = next->images[i];
      VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
      image.imageType = VK_IMAGE_TYPE_2D;
      image.format = i == 0 ? VK_FORMAT_R32_UINT : kHistoryFormats[(i - 1) & 1];
      image.extent = i == 0 ? VkExtent3D{(w + 1) / 2, (h + 1) / 2, 1}
                            : VkExtent3D{w, h, 1};
      image.mipLevels = image.arrayLayers = 1;
      image.samples = VK_SAMPLE_COUNT_1_BIT;
      image.tiling = VK_IMAGE_TILING_OPTIMAL;
      image.usage = VK_IMAGE_USAGE_STORAGE_BIT;
      check(vkCreateImage(device, &image, nullptr, &target.image));
      VkMemoryRequirements requirements;
      vkGetImageMemoryRequirements(device, target.image, &requirements);
      VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      allocate.allocationSize = requirements.size;
      next->allocationBytes += requirements.size;
      allocate.memoryTypeIndex = memoryType(requirements.memoryTypeBits);
      check(vkAllocateMemory(device, &allocate, nullptr, &target.memory));
      check(vkBindImageMemory(device, target.image, target.memory, 0));
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image = target.image;
      view.viewType = VK_IMAGE_VIEW_TYPE_2D;
      view.format = image.format;
      view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      check(vkCreateImageView(device, &view, nullptr, &target.view));
    }
    const VkDeviceSize size = workBytes(w, h);
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical, &properties);
    // Task indices leave bits 30 and 31 for the history and coarse flags.
    if (size > properties.limits.maxStorageBufferRange ||
        uint64_t(w) * h >= 0x40000000ull)
      throw std::runtime_error("Compact diffuse queue exceeds device limit");
    VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    buffer.size = size;
    buffer.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                   VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                   VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT;
    check(vkCreateBuffer(device, &buffer, nullptr, &next->work));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device, next->work, &requirements);
    VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocate.allocationSize = requirements.size;
    next->allocationBytes += requirements.size;
    allocate.memoryTypeIndex = memoryType(requirements.memoryTypeBits);
    check(vkAllocateMemory(device, &allocate, nullptr, &next->workMemory));
    check(vkBindBufferMemory(device, next->work, next->workMemory, 0));
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,
                   "OVR diffuse-work width=%u height=%u queue-bytes=%llu "
                   "allocation-bytes=%llu\n",
                   w, h, static_cast<unsigned long long>(size),
                   static_cast<unsigned long long>(next->bytes()));
    return next;
  });
  const auto size = workBytes(w, h);
  VkDescriptorBufferInfo info{storage.work, 0, size};
  for (unsigned parity = 0; parity < 2; ++parity) {
    // Binding 0: work map; 2-3: history read (parity); 4-5: output (other).
    const unsigned images[]{0, 0, 1 + 2 * parity, 2 + 2 * parity,
                            1 + 2 * (parity ^ 1), 2 + 2 * (parity ^ 1)};
    VkDescriptorImageInfo imageInfos[6]{};
    VkWriteDescriptorSet writes[6]{};
    for (unsigned i = 0; i < 6; ++i) {
      writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[i].dstSet = sets[parity];
      writes[i].dstBinding = i;
      writes[i].descriptorCount = 1;
      if (i == 1) {
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i].pBufferInfo = &info;
      } else {
        imageInfos[i] = {{}, storage.images[images[i]].view,
                         VK_IMAGE_LAYOUT_GENERAL};
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        writes[i].pImageInfo = &imageInfos[i];
      }
    }
    vkUpdateDescriptorSets(device, 6, writes, 0, nullptr);
  }
  width = w;
  height = h;
}

CompactDiffuse::CompactDiffuse(VkPhysicalDevice p, VkDevice d,
                               VkDescriptorSetLayout l, VkDescriptorSetLayout m,
                               VkPipelineCache c)
    : impl_(std::make_unique<Impl>(p, d, l, m, c)) {}
CompactDiffuse::~CompactDiffuse() = default;
bool CompactDiffuse::supported(VkPhysicalDevice physical, uint32_t width,
                               uint32_t height) noexcept {
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  VkImageFormatProperties format;
  const uint64_t pixels = uint64_t(width) * height;
  if (!width || !height || pixels >= 0x40000000ull)
    return false;
  for (auto history : kHistoryFormats) {
    VkImageFormatProperties properties;
    if (vkGetPhysicalDeviceImageFormatProperties(
            physical, history, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
            VK_IMAGE_USAGE_STORAGE_BIT, 0, &properties) != VK_SUCCESS ||
        width > properties.maxExtent.width ||
        height > properties.maxExtent.height)
      return false;
  }
  const uint64_t bytes = workBytes(width, height);
  return properties.limits.maxPerStageDescriptorStorageBuffers >= 5 &&
         properties.limits.maxPerStageDescriptorStorageImages >= 7 &&
         properties.limits.maxBoundDescriptorSets >= 3 &&
         bytes <= properties.limits.maxStorageBufferRange &&
         vkGetPhysicalDeviceImageFormatProperties(
             physical, VK_FORMAT_R32_UINT, VK_IMAGE_TYPE_2D,
             VK_IMAGE_TILING_OPTIMAL, VK_IMAGE_USAGE_STORAGE_BIT, 0,
             &format) == VK_SUCCESS &&
         (width + 1) / 2 <= format.maxExtent.width &&
         (height + 1) / 2 <= format.maxExtent.height;
}
void CompactDiffuse::prepare(uint32_t w, uint32_t h) { impl_->prepare(w, h); }
void CompactDiffuse::evaluate(VkCommandBuffer command, VkDescriptorSet lighting,
                              VkDescriptorSet materials, const History &history) {
  auto &p = *impl_;
  auto &targets = p.targets.current();
  // History is read only when the last submitted frame of this extent wrote it
  // under the same lighting key; otherwise every block is evaluated.
  const bool useHistory = history.enabled && targets.historyValid &&
                          targets.key == history.key;
  Control control{};
  std::memcpy(control.previousViewProjection, targets.viewProjection.data(),
              sizeof(control.previousViewProjection));
  for (unsigned c = 0; c < 3; ++c)
    control.eyeDelta[c] = float(history.eye[c] - targets.eye[c]);
  control.eyeDelta[3] = history.distance;
  control.options = p.forceFine | (useHistory ? 4u : 0u);
  const unsigned parity = targets.parity;
  p.pending = {&targets, history.enabled, parity, history.viewProjection,
               history.eye, history.key};
  p.begin(command, "Diffuse work classification");
  // Earlier submissions read and wrote the work queue, the map and history.
  barrier(
      command,
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
          VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
      VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
          VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT,
      VK_PIPELINE_STAGE_2_TRANSFER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
      VK_ACCESS_2_TRANSFER_WRITE_BIT | VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  std::array<VkImageMemoryBarrier2, 5> barriers{};
  // The work map is rewritten every frame; history images keep their contents
  // after their first transition.
  const unsigned imageCount = targets.historyLayout ? 1 : 5;
  for (unsigned i = 0; i < imageCount; ++i) {
    auto &b = barriers[i];
    b = {VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    b.srcStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                     VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    b.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    b.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = targets.images[i].image;
    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  }
  targets.historyLayout = true;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount = imageCount;
  dependency.pImageMemoryBarriers = barriers.data();
  vkCmdPipelineBarrier2(command, &dependency);
  const uint32_t zero[]{0, 1, 1, 0};
  vkCmdUpdateBuffer(command, targets.work, 0, sizeof(zero), zero);
  barrier(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
          VK_ACCESS_2_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  const VkDescriptorSet sets[]{lighting, materials, p.sets[parity]};
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0,
                          3, sets, 0, nullptr);
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, p.classify);
  vkCmdPushConstants(command, p.layout,
                     VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                     0, sizeof(control), &control);
  vkCmdDispatch(command, (p.width + 15) / 16, (p.height + 15) / 16, 1);
  p.end(command);
  barrier(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
              VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
  p.begin(command, "Compacted diffuse integration");
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, p.evaluate);
  vkCmdDispatchIndirect(command, targets.work, 0);
  p.end(command);
  barrier(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
  p.begin(command, "Diffuse irradiance resolve");
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, p.resolve);
  vkCmdDispatch(command, (p.width + 7) / 8, (p.height + 7) / 8, 1);
  p.end(command);
  barrier(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
}
void CompactDiffuse::draw(VkCommandBuffer command, VkDescriptorSet lighting,
                          VkDescriptorSet materials) {
  auto &p = *impl_;
  const unsigned parity = p.pending.targets ? p.pending.parity : 0;
  const VkDescriptorSet sets[]{lighting, materials, p.sets[parity]};
  p.begin(command, "Diffuse material composition");
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 0,
                          3, sets, 0, nullptr);
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, p.compose);
  Control control{};
  control.options = p.forceFine;
  vkCmdPushConstants(command, p.layout,
                     VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                     0, sizeof(control), &control);
  VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                      1};
  VkRect2D scissor{{0, 0}, {p.width, p.height}};
  vkCmdSetViewport(command, 0, 1, &viewport);
  vkCmdSetScissor(command, 0, 1, &scissor);
  vkCmdDraw(command, 3, 1, 0, 0);
  p.end(command);
}
void CompactDiffuse::submitted() noexcept {
  auto &pending = impl_->pending;
  if (!pending.targets)
    return;
  // The enqueued frame wrote history parity ^ 1 for its own camera.
  auto &targets = *pending.targets;
  targets.historyValid = pending.history;
  targets.parity = pending.parity ^ 1;
  targets.viewProjection = pending.viewProjection;
  targets.eye = pending.eye;
  targets.key = pending.key;
  pending.targets = nullptr;
}
} // namespace ovr::detail
