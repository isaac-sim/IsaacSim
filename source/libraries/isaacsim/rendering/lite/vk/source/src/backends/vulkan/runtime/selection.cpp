// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::prepareSelectionPrograms(
    const std::shared_ptr<MaterialSnapshot> &materials) -> void {
  auto &variants = materialPipelines(materials);
  if (materials && materials->programs) {
    for (auto &program : materials->programs->classes) {
      if (program.selectionVertex.empty())
        throw std::runtime_error("Material selection program was not prepared");
      if (!program.selection)
        createPipelines(true, false, false, false, {}, false, false, false, 7,
                        true, &program);
    }
  } else if (!variants.selectionIdPipelines[1])
    createPipelines(variants, true, false, false, false, {}, false, false,
                    false, 7);
}

auto VulkanBackend::Impl::validateOutlines(const SelectionOutlines &settings,
                                           size_t instances, bool depthOnly)
    -> bool {
  if (settings.groups.empty())
    return false;
  if (depthOnly || settings.groups.size() != instances || settings.width > 15 ||
      settings.fillMode > 3)
    throw std::invalid_argument("Invalid selection outline settings");
  bool active = false;
  for (auto group : settings.groups) {
    if (group > 255)
      throw std::invalid_argument("Invalid selection outline group");
    active |= group != 0;
  }
  std::array<bool, 256> seen{};
  for (const auto &style : settings.styles) {
    if (!style.group || style.group > 255 || seen[style.group])
      throw std::invalid_argument("Invalid or repeated selection style");
    seen[style.group] = true;
    for (const auto &color : {style.outline, style.fill})
      for (float value : color)
        if (!std::isfinite(value))
          throw std::invalid_argument("Nonfinite selection style");
  }
  return active;
}

auto VulkanBackend::Impl::destroyOutlines(OutlineResources &o) -> void {
  destroy(o.ids);
  destroy(o.depth);
  destroy(o.mask);
  destroy(o.horizontal);
  if (o.pool)
    vkDestroyDescriptorPool(device, o.pool, nullptr);
  o = {};
}

auto VulkanBackend::Impl::prepareOutlines(Slot &slot, bool capture, bool gpu)
    -> void {
  VkPhysicalDeviceProperties props;
  vkGetPhysicalDeviceProperties(physical, &props);
  const VkDeviceSize pixels = VkDeviceSize(outputWidth) * outputHeight;
  if (pixels * 8 > props.limits.maxStorageBufferRange)
    throw std::invalid_argument("Selection mask exceeds device storage range");
  if (!outlinePass)
    outlinePass = std::make_unique<detail::SelectionOutline>(
        device, props.limits.maxComputeWorkGroupCount[0],
        props.limits.maxComputeWorkGroupCount[1]);
  prepareSelectionPrograms(slot.materials);
  auto &o = slot.outline;
  if (o.width != outputWidth || o.height != outputHeight) {
    OutlineResources next;
    try {
      image(next.ids, VK_FORMAT_R32G32_UINT,
            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT, outputWidth, outputHeight);
      image(next.depth, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
            VK_IMAGE_ASPECT_DEPTH_BIT, outputWidth, outputHeight);
      buffer(next.mask, pixels * 8,
             VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
             false);
      buffer(next.horizontal, pixels * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
             false);
      VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 6};
      VkDescriptorPoolCreateInfo pool{
          VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
      pool.maxSets = 2;
      pool.poolSizeCount = 1;
      pool.pPoolSizes = &size;
      check(vkCreateDescriptorPool(device, &pool, nullptr, &next.pool));
      const VkDescriptorSetLayout layouts[]{outlinePass->layout(),
                                            outlinePass->layout()};
      VkDescriptorSetAllocateInfo alloc{
          VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      alloc.descriptorPool = next.pool;
      alloc.descriptorSetCount = 2;
      alloc.pSetLayouts = layouts;
      check(vkAllocateDescriptorSets(device, &alloc, next.sets));
      next.width = outputWidth;
      next.height = outputHeight;
    } catch (...) {
      destroyOutlines(next);
      throw;
    }
    destroyOutlines(o);
    o = next;
  }
  for (unsigned target = 0; target < 2; ++target) {
    if (target ? !gpu : !capture)
      continue;
    const VkDescriptorBufferInfo buffers[] = {
        {o.mask.handle, 0, pixels * 8},
        {o.horizontal.handle, 0, pixels * 4},
        {target ? slot.gpuColor.handle : slot.readback.handle, 0, pixels * 4}};
    for (uint32_t binding = 0; binding < 3; ++binding) {
      VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      write.dstSet = o.sets[target];
      write.dstBinding = binding;
      write.descriptorCount = 1;
      write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      write.pBufferInfo = &buffers[binding];
      vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
  }
}

auto VulkanBackend::Impl::selectionBounds(const Draw &draw,
                                          const std::array<float, 16> &transform,
                                          const std::array<float, 16> &camera,
                                          uint32_t width, uint32_t height) const
    -> std::optional<VkRect2D> {
  const WorldBounds world(draw, transform);
  if (!world.valid)
    return std::nullopt;
  double center[4]{}, radius[4]{};
  for (unsigned row = 0; row < 4; ++row)
    for (unsigned column = 0; column < 4; ++column) {
      const double coefficient = camera[column * 4 + row];
      center[row] += coefficient * world.center[column];
      radius[row] += std::abs(coefficient) * world.radius[column];
    }
  const double wMin = center[3] - radius[3], wMax = center[3] + radius[3];
  if (!(wMin > 0) || !std::isfinite(wMax))
    return std::nullopt;
  auto ndcRange = [&](unsigned axis) {
    const double lo = center[axis] - radius[axis],
                 hi = center[axis] + radius[axis];
    const std::array<double, 4> values{lo / wMin, lo / wMax, hi / wMin,
                                       hi / wMax};
    return std::pair{*std::min_element(values.begin(), values.end()),
                     *std::max_element(values.begin(), values.end())};
  };
  const auto [xMin, xMax] = ndcRange(0);
  const auto [yMin, yMax] = ndcRange(1);
  if (!std::isfinite(xMin) || !std::isfinite(xMax) || !std::isfinite(yMin) ||
      !std::isfinite(yMax))
    return std::nullopt;
  const auto clampX = [&](double value) {
    return int32_t(std::clamp(value, 0.0, double(width)));
  };
  const auto clampY = [&](double value) {
    return int32_t(std::clamp(value, 0.0, double(height)));
  };
  // Two pixels cover raster edge rules and interval rounding at both ends.
  const int32_t left = clampX(std::floor((xMin + 1) * .5 * width) - 2);
  const int32_t right = clampX(std::ceil((xMax + 1) * .5 * width) + 2);
  const int32_t top = clampY(std::floor((1 - yMax) * .5 * height) - 2);
  const int32_t bottom = clampY(std::ceil((1 - yMin) * .5 * height) + 2);
  return VkRect2D{{left, top},
                  {uint32_t(std::max(0, right - left)),
                   uint32_t(std::max(0, bottom - top))}};
}

auto VulkanBackend::Impl::selectionOverlaps(VkRect2D a, VkRect2D b) -> bool {
  return a.offset.x < int64_t(b.offset.x) + b.extent.width &&
         b.offset.x < int64_t(a.offset.x) + a.extent.width &&
         a.offset.y < int64_t(b.offset.y) + b.extent.height &&
         b.offset.y < int64_t(a.offset.y) + a.extent.height;
}

auto VulkanBackend::Impl::recordOutlines(Slot &slot,
                                         const FrameRequest &request,
                                         InstanceView instances,
                                         std::span<const Draw> draws,
                                         bool capture, bool gpu,
                                         VkQueryPool profileQueries,
                                         uint32_t profileRasterQuery) -> void {
  auto &o = slot.outline;
  const auto cmd = slot.cmd;
  const auto &settings = request.selection;
  VkRect2D scissor{{0, 0}, {outputWidth, outputHeight}};
  const char *boundSetting = std::getenv("OVR_SELECTION_BOUNDS");
  if (!boundSetting || std::strcmp(boundSetting, "0") != 0) {
    VkRect2D selected{};
    bool complete = true, initialized = false;
    for (const auto &draw : draws) {
      for (uint32_t j = 0; j < draw.instanceCount; ++j) {
        const uint32_t i = draw.firstInstance + j;
        if (!settings.groups[i])
          continue;
        const auto bounds =
            selectionBounds(draw, instances.transform(i), request.viewProjection,
                            outputWidth, outputHeight);
        if (!bounds) {
          complete = false;
          break;
        }
        if (!initialized) {
          selected = *bounds;
          initialized = true;
        } else {
          const int64_t right =
              std::max(int64_t(selected.offset.x) + selected.extent.width,
                       int64_t(bounds->offset.x) + bounds->extent.width);
          const int64_t bottom =
              std::max(int64_t(selected.offset.y) + selected.extent.height,
                       int64_t(bounds->offset.y) + bounds->extent.height);
          selected.offset.x = std::min(selected.offset.x, bounds->offset.x);
          selected.offset.y = std::min(selected.offset.y, bounds->offset.y);
          selected.extent = {uint32_t(right - selected.offset.x),
                             uint32_t(bottom - selected.offset.y)};
        }
      }
      if (!complete)
        break;
    }
    if (complete && initialized && selected.extent.width &&
        selected.extent.height)
      scissor = selected;
  }
  barrier(cmd, o.ids.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  barrier(cmd, o.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  VkRenderingAttachmentInfo color{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  color.imageView = o.ids.view;
  color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  color.clearValue.color.uint32[0] = color.clearValue.color.uint32[1] =
      UINT32_MAX;
  VkRenderingAttachmentInfo depth{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  depth.imageView = o.depth.view;
  depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  depth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
  depth.clearValue.depthStencil = {0, 0};
  // The full render area still clears background IDs outside the scissor.
  VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  rendering.renderArea.extent = {outputWidth, outputHeight};
  rendering.layerCount = 1;
  rendering.colorAttachmentCount = 1;
  rendering.pColorAttachments = &color;
  rendering.pDepthAttachment = &depth;
  vkCmdBeginRendering(cmd, &rendering);
  VkViewport viewport{
      0, float(outputHeight), float(outputWidth), -float(outputHeight), 0, 1};
  vkCmdSetViewport(cmd, 0, 1, &viewport);
  vkCmdSetScissor(cmd, 0, 1, &scissor);
  vkCmdSetDepthBias(cmd, 0, 0, 0);
  const auto snapshot = slot.materials;
  const auto materials = snapshot && snapshot->programs ? snapshot : nullptr;
  const auto sourceTextures = snapshot ? snapshot->set : textureSet;
  const auto coverageLayout = materials ? materialLayout : layout;
  VkPipeline boundPipeline =
      materials ? VK_NULL_HANDLE
                : materialPipelines(snapshot).selectionIdPipelines[1];
  if (boundPipeline)
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, boundPipeline);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, coverageLayout,
                          1, 1, &sourceTextures, 0, nullptr);
  if (indexCount) {
    bindSceneVertices(cmd, slot.instances.handle, slot.instanceUpdates.size());
    vkCmdBindIndexBuffer(cmd, indices.handle, 0, VK_INDEX_TYPE_UINT32);
    vkCmdPushConstants(cmd, coverageLayout, graphicsPushStages, 0, 64,
                       request.viewProjection.data());
    const uint32_t rasterControl = 0; // Per-instance winding is already corrected below.
    vkCmdPushConstants(cmd, coverageLayout, graphicsPushStages, 76, 4, &rasterControl);
    uint32_t drawn = 0, culled = 0;
    for (const auto &draw : draws) {
      vkCmdSetCullMode(cmd, draw.cullBackFaces ? VK_CULL_MODE_BACK_BIT
                                               : VK_CULL_MODE_NONE);
      for (uint32_t j = 0; j < draw.instanceCount; ++j) {
        const uint32_t i = draw.firstInstance + j, group = settings.groups[i];
        if (settings.xray && !group)
          continue;
        if (scissor.extent.width != outputWidth ||
            scissor.extent.height != outputHeight) {
          const auto bounds =
              selectionBounds(draw, instances.transform(i), request.viewProjection,
                              outputWidth, outputHeight);
          if (bounds && !selectionOverlaps(*bounds, scissor)) {
            ++culled;
            continue;
          }
        }
        if (materials) {
          const auto pipeline = materials->programs
                                    ->classes[materials->programs->rasterLit
                                                  ? 0
                                                  : materials->classes[i]]
                                    .selection;
          if (pipeline != boundPipeline) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
            boundPipeline = pipeline;
          }
        }
        const auto &m = instances.transform(i);
        const double det =
            double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
            double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
            double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
        vkCmdSetFrontFace(cmd, (draw.frontFaceClockwise ^ (det < 0))
                                   ? VK_FRONT_FACE_CLOCKWISE
                                   : VK_FRONT_FACE_COUNTER_CLOCKWISE);
        vkCmdPushConstants(cmd, coverageLayout, graphicsPushStages, 64, 4,
                           &group);
        vkCmdDrawIndexed(cmd, draw.indexCount, 1, draw.firstIndex, 0, i);
        ++drawn;
      }
    }
    if (std::getenv("OVR_PROFILE_SELECTION_INPUT"))
      std::fprintf(stderr,
                   "OVRSELECTIONBOUNDS width=%u height=%u drawn=%u culled=%u\n",
                   scissor.extent.width, scissor.extent.height, drawn, culled);
  }
  vkCmdEndRendering(cmd);
  barrier(cmd, o.ids.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT,
          VK_ACCESS_2_TRANSFER_READ_BIT);
  VkBufferImageCopy copy{};
  copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
  copy.imageExtent = {outputWidth, outputHeight, 1};
  vkCmdCopyImageToBuffer(cmd, o.ids.handle,
                         VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, o.mask.handle, 1,
                         &copy);
  VkMemoryBarrier2 ready{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  ready.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  ready.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
  ready.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  ready.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                        VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &ready;
  vkCmdPipelineBarrier2(cmd, &dependency);
  if (profileQueries)
    vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,
                         profileQueries, profileRasterQuery);
  std::array<bool, 256> active{};
  for (auto group : settings.groups)
    active[group] = true;
  std::array<SelectionStyle, 256> styles{};
  for (const auto &style : settings.styles)
    styles[style.group] = style;
  for (unsigned target = 0; target < 2; ++target) {
    if (target ? !gpu : !capture)
      continue;
    for (uint32_t group = 1; group < 256; ++group)
      if (active[group])
        outlinePass->record(cmd, o.sets[target], {outputWidth, outputHeight},
                            group, settings.width, settings.fillMode,
                            styles[group].outline, styles[group].fill);
  }
  if (gpu && slot.gpuColor.externalBuffer()) {
    VkBufferMemoryBarrier2 release{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    release.buffer = slot.gpuColor.handle;
    release.size = VK_WHOLE_SIZE;
    release.srcQueueFamilyIndex = family;
    release.dstQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
    release.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    release.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dep.bufferMemoryBarrierCount = 1;
    dep.pBufferMemoryBarriers = &release;
    vkCmdPipelineBarrier2(cmd, &dep);
  }
}

std::vector<SelectionHit> VulkanBackend::select(const SelectionRequest &input) {
  auto request = input;
  request.viewProjection = detail::reverseCameraDepth(input.viewProjection);
  auto &p = *impl;
  const auto snapshot = p.materialSnapshot;
  const auto materials = snapshot && snapshot->programs ? snapshot : nullptr;
  const auto sourceTextures = snapshot ? snapshot->set : p.textureSet;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  detail::SelectionScene scene(request, p.indexCount, p.textureCount);
  if (snapshot && p.indexCount &&
      snapshot->classes.size() != scene.instances.size())
    throw std::invalid_argument(
        "Material mapping differs from selection instances");
  const auto cameraInverse = inverse(request.viewProjection);
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(p.physical, &properties);
  if (request.width > properties.limits.maxImageDimension2D ||
      request.height > properties.limits.maxImageDimension2D ||
      detail::SelectionQuery::resultBytes(uint32_t(scene.instances.size())) >
          properties.limits.maxStorageBufferRange)
    throw std::invalid_argument("Selection request exceeds device limits");
  if (!request.rectangle.width || !request.rectangle.height || !p.indexCount)
    return {};
  auto &s = p.selection;
  if (!p.selectionQuery)
    p.selectionQuery = std::make_unique<detail::SelectionQuery>(
        p.device, properties.limits.maxComputeWorkGroupCount[0],
        properties.limits.maxComputeWorkGroupCount[1]);
  p.prepareSelectionPrograms(snapshot);
  if (!s.command) {
    VkCommandBufferAllocateInfo a{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    a.commandPool = p.pool;
    a.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    a.commandBufferCount = 1;
    check(vkAllocateCommandBuffers(p.device, &a, &s.command));
  }
  if (!s.fence) {
    VkFenceCreateInfo f{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    check(vkCreateFence(p.device, &f, nullptr, &s.fence));
  }
  if (!s.pool) {
    VkDescriptorPoolSize sizes[] = {
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 1;
    pool.poolSizeCount = 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(p.device, &pool, nullptr, &s.pool));
  }
  if (!s.set) {
    auto layout = p.selectionQuery->layout();
    VkDescriptorSetAllocateInfo a{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    a.descriptorPool = s.pool;
    a.descriptorSetCount = 1;
    a.pSetLayouts = &layout;
    check(vkAllocateDescriptorSets(p.device, &a, &s.set));
  }
  if (s.width != request.width || s.height != request.height) {
    Image ids, depth;
    try {
      p.image(ids, VK_FORMAT_R32G32_UINT,
              VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
              VK_IMAGE_ASPECT_COLOR_BIT, request.width, request.height);
      p.image(depth, VK_FORMAT_D32_SFLOAT,
              VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                  VK_IMAGE_USAGE_SAMPLED_BIT,
              VK_IMAGE_ASPECT_DEPTH_BIT, request.width, request.height);
    } catch (...) {
      p.destroy(ids);
      p.destroy(depth);
      throw;
    }
    p.destroy(s.ids);
    p.destroy(s.depth);
    s.ids = ids;
    s.depth = depth;
    s.width = request.width;
    s.height = request.height;
  }
  const uint32_t count = uint32_t(scene.instances.size());
  if (s.capacity < count) {
    // Allocate into temporaries so a recoverable allocation failure leaves the
    // previous completed query resources usable.
    Buffer instances, eligible, representatives, results;
    try {
      p.buffer(instances, VkDeviceSize(count) * sizeof(Instance),
               VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true);
      p.buffer(eligible, VkDeviceSize(count) * 4,
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
      p.buffer(representatives, VkDeviceSize(count) * 4,
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
      p.buffer(results, detail::SelectionQuery::resultBytes(count),
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, true);
    } catch (...) {
      p.destroy(instances);
      p.destroy(eligible);
      p.destroy(representatives);
      p.destroy(results);
      throw;
    }
    p.destroy(s.instances);
    p.destroy(s.eligible);
    p.destroy(s.representatives);
    p.destroy(s.results);
    s.instances = instances;
    s.eligible = eligible;
    s.representatives = representatives;
    s.results = results;
    s.capacity = count;
  }
  detail::packInstanceTable(s.instances.mapped, scene.instances);
  if (request.eligible.empty())
    std::fill_n(static_cast<uint32_t *>(s.eligible.mapped), count, 1u);
  else
    std::memcpy(s.eligible.mapped, request.eligible.data(),
                request.eligible.size_bytes());
  const VkDescriptorImageInfo images[] = {
      {p.depthSampler, s.ids.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {p.depthSampler, s.depth.view, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL}};
  const VkDescriptorBufferInfo buffers[] = {
      {s.eligible.handle, 0, VkDeviceSize(count) * 4},
      {s.representatives.handle, 0, VkDeviceSize(count) * 4},
      {s.results.handle, 0, detail::SelectionQuery::resultBytes(count)}};
  for (uint32_t i = 0; i < 5; ++i) {
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = s.set;
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = i < 2 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                             : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    if (i < 2)
      w.pImageInfo = &images[i];
    else
      w.pBufferInfo = &buffers[i - 2];
    vkUpdateDescriptorSets(p.device, 1, &w, 0, nullptr);
  }
  const auto cmd = s.command;
  check(vkResetCommandBuffer(cmd, 0));
  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  check(vkBeginCommandBuffer(cmd, &begin));
  if (snapshot)
    snapshot->storage->recordUpload(cmd);
  p.barrier(cmd, s.ids.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  p.barrier(cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  VkRenderingAttachmentInfo ids{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  ids.imageView = s.ids.view;
  ids.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  ids.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  ids.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  ids.clearValue.color.uint32[0] = ids.clearValue.color.uint32[1] = UINT32_MAX;
  VkRenderingAttachmentInfo depth{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  depth.imageView = s.depth.view;
  depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  depth.clearValue.depthStencil = {0, 0};
  const auto &rectangle = request.rectangle;
  VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  rendering.renderArea = {{int32_t(rectangle.x), int32_t(rectangle.y)},
                          {rectangle.width, rectangle.height}};
  rendering.layerCount = 1;
  rendering.colorAttachmentCount = 1;
  rendering.pColorAttachments = &ids;
  rendering.pDepthAttachment = &depth;
  vkCmdBeginRendering(cmd, &rendering);
  VkViewport viewport{
      0, float(request.height), float(request.width), -float(request.height), 0,
      1};
  vkCmdSetViewport(cmd, 0, 1, &viewport);
  vkCmdSetScissor(cmd, 0, 1, &rendering.renderArea);
  vkCmdSetDepthBias(cmd, 0, 0, 0);
  const auto selectionLayout = materials ? p.materialLayout : p.layout;
  VkPipeline boundSelectionPipeline =
      materials ? VK_NULL_HANDLE
                : p.materialPipelines(snapshot).selectionIdPipelines[1];
  if (boundSelectionPipeline)
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                      boundSelectionPipeline);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selectionLayout,
                          1, 1, &sourceTextures, 0, nullptr);
  p.bindSceneVertices(cmd, s.instances.handle, scene.instances.size());
  vkCmdBindIndexBuffer(cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
  vkCmdPushConstants(cmd, selectionLayout, graphicsPushStages, 0, 64,
                     request.viewProjection.data());
  const uint32_t rasterControl = 0; // Per-instance winding is already corrected below.
  vkCmdPushConstants(cmd, selectionLayout, graphicsPushStages, 76, 4, &rasterControl);
  for (const auto &draw : scene.draws) {
    if (!draw.indexCount)
      continue;
    vkCmdPushConstants(cmd, selectionLayout, graphicsPushStages, 64, 4,
                       &draw.firstIndex);
    vkCmdSetCullMode(cmd, draw.cullBackFaces ? VK_CULL_MODE_BACK_BIT
                                             : VK_CULL_MODE_NONE);
    for (uint32_t i = 0; i < draw.instanceCount; ++i) {
      const uint32_t instance = draw.firstInstance + i;
      if (materials) {
        const auto pipeline = materials->programs
                                  ->classes[materials->programs->rasterLit
                                                ? 0
                                                : materials->classes[instance]]
                                  .selection;
        if (pipeline != boundSelectionPipeline) {
          vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
          boundSelectionPipeline = pipeline;
        }
      }
      const auto &m = scene.instances.transform(instance);
      const double det =
          double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
          double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
          double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
      vkCmdSetFrontFace(cmd, (draw.frontFaceClockwise ^ (det < 0))
                                 ? VK_FRONT_FACE_CLOCKWISE
                                 : VK_FRONT_FACE_COUNTER_CLOCKWISE);
      vkCmdDrawIndexed(cmd, draw.indexCount, 1, draw.firstIndex, 0, instance);
    }
  }
  vkCmdEndRendering(cmd);
  p.barrier(cmd, s.ids.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  p.barrier(cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  p.selectionQuery->record(
      cmd, s.set, {request.width, request.height},
      {rectangle.x, rectangle.y, rectangle.width, rectangle.height}, count,
      count, cameraInverse);
  check(vkEndCommandBuffer(cmd));
  check(vkResetFences(p.device, 1, &s.fence));
  VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  submit.commandBufferCount = 1;
  submit.pCommandBuffers = &cmd;
  auto status = p.submitQueue(submit, s.fence);
  if (status == VK_SUCCESS && snapshot)
    snapshot->storage->submitted();
  if (status == VK_SUCCESS)
    status = vkWaitForFences(p.device, 1, &s.fence, VK_TRUE, UINT64_MAX);
  if (status != VK_SUCCESS) {
    p.failed = true;
    p.waitDeviceIdle();
    check(status);
  }
  if (snapshot)
    snapshot->storage->retireUpload();
  const auto header = static_cast<const uint32_t *>(s.results.mapped);
  if (header[0] > count || header[1])
    throw std::runtime_error("Selection result overflow");
  const auto hits =
      reinterpret_cast<const detail::SelectionQuery::Hit *>(header + 4);
  std::vector<SelectionHit> result;
  result.reserve(header[0]);
  for (uint32_t i = 0; i < header[0]; ++i) {
    const auto &h = hits[i];
    result.push_back({h.identity[0],
                      h.identity[1],
                      h.identity[2],
                      h.identity[3],
                      {h.position[0], h.position[1], h.position[2]},
                      1.f - h.position[3]});
  }
  std::sort(result.begin(), result.end(), [](const auto &a, const auto &b) {
    return a.instance < b.instance;
  });
  return result;
}

} // namespace ovr
