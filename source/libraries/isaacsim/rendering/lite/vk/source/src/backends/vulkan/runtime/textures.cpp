// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

namespace ovr {

void VulkanBackend::reserveTextureUploadBytes(size_t bytes) {
  auto &p = *impl;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  if (bytes > 96u * 1024u * 1024u)
    throw std::invalid_argument(
        "Texture upload reservation exceeds the bounded window");
  if (bytes <= p.textureUploadStagingCapacity)
    return;
  p.retireTextureUpload();
  Buffer replacement;
  try {
    p.buffer(replacement, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true);
  } catch (...) {
    p.destroy(replacement);
    throw;
  }
  p.destroy(p.textureUploadStaging);
  p.textureUploadStaging = replacement;
  p.textureUploadStagingCapacity = bytes;
}
void VulkanBackend::uploadTextures(std::span<const Texture> input) {
  uploadTexturesImpl(input, {}, detail::TextureCoverageChange::Unknown);
}
void VulkanBackend::uploadTexturesWithReuse(
    std::span<const Texture> input, std::span<const uint32_t> previousIndices,
    detail::TextureCoverageChange coverage) {
  uploadTexturesImpl(input, previousIndices, coverage);
}
void VulkanBackend::uploadTexturesImpl(
    std::span<const Texture> input, std::span<const uint32_t> previousIndices,
    detail::TextureCoverageChange coverage) {
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  auto now = [profile] {
    return profile ? std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count()
                   : 0.;
  };
  const double started = now();
  double imageAllocationMs = 0, hostCopyMs = 0, imageRecordingMs = 0;
  ImageCreationTimings imageCreationTimings;
  double descriptorReady = 0;
  auto &p = *impl;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  if (input.size() > p.textureLimit)
    throw std::invalid_argument("Texture array exceeds device limit");
  if (!previousIndices.empty() && previousIndices.size() != input.size())
    throw std::invalid_argument("Texture reuse map size differs from table");
  auto uploaded = std::make_shared<TextureResources>(p.device);
  uploaded->srgb.reserve(input.size());
  uploaded->shapes.reserve(input.size());
  for (const auto &texture : input)
    uploaded->srgb.push_back(texture.srgb);
  const auto source = input;
  std::vector<std::array<uint32_t, 2>> dimensions;
  dimensions.reserve(input.size());
  for (const auto &texture : input)
    dimensions.push_back({texture.width, texture.height});
  VkPhysicalDeviceProperties props;
  vkGetPhysicalDeviceProperties(p.physical, &props);
  VkDeviceSize total = 0, largestTransfer = 0;
  size_t newImageCount = 0;
  for (size_t index = 0; index < source.size(); ++index) {
    const auto &texture = source[index];
    const uint32_t previous = previousIndices.empty() ? UINT32_MAX : previousIndices[index];
    // A reused image may omit its bytes: the resident image supplies them and its shape.
    const bool omitted = previous != UINT32_MAX && texture.rgba.empty() && texture.mips.empty();
    if (!texture.bytesPerPixel() || !texture.width || !texture.height ||
        texture.width > props.limits.maxImageDimension2D ||
        texture.height > props.limits.maxImageDimension2D ||
        (!omitted &&
         uint64_t(texture.width) * texture.height * texture.bytesPerPixel() != texture.rgba.size()))
      throw std::invalid_argument("Invalid texture dimensions or byte count");
    size_t mipBytes = 0;
    for (uint32_t w = texture.width, h = texture.height; w > 1 || h > 1;) {
      w = std::max(1u, w / 2);
      h = std::max(1u, h / 2);
      mipBytes += size_t(w) * h * texture.bytesPerPixel();
    }
    if (!texture.mips.empty() && texture.mips.size() != mipBytes)
      throw std::invalid_argument("Incomplete precomputed texture mip chain");
    if (texture.format != TextureFormat::Rgba8 && texture.srgb)
      throw std::invalid_argument("Floating point textures must be linear");
    TextureShape shape{texture.width, texture.height, texture.format, texture.srgb,
                       texture.mips.size()};
    if (previous != UINT32_MAX) {
      if (!p.textureResources || previous >= p.textureResources->shapes.size() ||
          previous >= p.textureResources->images.size())
        throw std::invalid_argument("Texture reuse source differs from resident image");
      const auto &resident = p.textureResources->shapes[previous];
      if (omitted) shape.mipBytes = resident.mipBytes;
      if (!(resident == shape))
        throw std::invalid_argument(
            "Texture reuse source differs from resident image");
      uploaded->shapes.push_back(shape);
      continue;
    }
    uploaded->shapes.push_back(shape);
    ++newImageCount;
    const VkDeviceSize bytes = texture.rgba.size() + texture.mips.size();
    if (bytes < texture.rgba.size() || bytes > std::numeric_limits<VkDeviceSize>::max() - 15 ||
        total > std::numeric_limits<VkDeviceSize>::max() - 15 - bytes)
      throw std::invalid_argument("Texture staging size overflows");
    total = (total + 15) & ~VkDeviceSize(15);
    total += bytes;
    largestTransfer = std::max(largestTransfer, bytes);
    VkFormatProperties format;
    vkGetPhysicalDeviceFormatProperties(
        p.physical,
        texture.format == TextureFormat::Rgba32Float
            ? VK_FORMAT_R32G32B32A32_SFLOAT
        : texture.format == TextureFormat::Rgba16Float
            ? VK_FORMAT_R16G16B16A16_SFLOAT
        : texture.srgb ? VK_FORMAT_R8G8B8A8_SRGB
                       : VK_FORMAT_R8G8B8A8_UNORM,
        &format);
    VkFormatFeatureFlags required =
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
    if (texture.mips.empty())
      required |=
          VK_FORMAT_FEATURE_BLIT_SRC_BIT | VK_FORMAT_FEATURE_BLIT_DST_BIT;
    if ((format.optimalTilingFeatures & required) != required)
      throw std::runtime_error(
          "Texture format cannot generate filtered mipmaps");
  }
  const double validated = now();
  p.retireTextureUpload();
  const double previousRetired = now();
  if (coverage != detail::TextureCoverageChange::Unchanged &&
      coverage != detail::TextureCoverageChange::Unreferenced &&
      p.areaVisibility)
    p.areaVisibility->invalidate();
  if (coverage != detail::TextureCoverageChange::Unreferenced &&
      p.surfaceHistory)
    p.surfaceHistory->invalidate();
  if (coverage == detail::TextureCoverageChange::Unknown)
    p.shadowScene.invalidate();
  if (coverage != detail::TextureCoverageChange::Unreferenced &&
      p.diffuseIrradiance)
    p.diffuseIrradiance->invalidate();
  if (coverage != detail::TextureCoverageChange::Unchanged &&
      coverage != detail::TextureCoverageChange::Unreferenced &&
      p.diffuseReceivers)
    p.diffuseReceivers->invalidate();
  const double invalidated = now();
  std::vector<std::shared_ptr<OwnedTextureImage>> images(source.size());
  auto &staging = p.textureUploadStaging;
  bool reusedStaging = false;
  VkCommandBuffer cmd{};
  auto &transferFence = p.textureUploadFence;
  VkDescriptorPool pool{};
  VkDescriptorSet set{};
  VkDeviceSize stagingBytes = 0;
  double transferWaitMs = 0;
  size_t transferBatches = 0;
  // Bound memory retained by a later table that reuses just one image from a
  // block. Tiny uploads use a smaller block; single images stay dedicated.
  constexpr VkDeviceSize maxTextureBlockBytes = 16u * 1024u * 1024u;
  const VkDeviceSize textureBlockBytes =
      newImageCount < 2 ? 0
      : total >= maxTextureBlockBytes / 2
          ? maxTextureBlockBytes
          : std::max<VkDeviceSize>(1024u * 1024u, total * 2);
  std::vector<std::shared_ptr<TextureMemoryBlock>> textureBlocks;
  size_t pooledImages = 0, dedicatedImages = 0;
  VkDeviceSize pooledBytes = 0, pooledRequiredBytes = 0, dedicatedBytes = 0;
  try {
    if (total) {
      // Keep the mapped upload window bounded even for a large texture table.
      // One texture and its authored mip chain stay in the same submission.
      // A larger bounded window lets many material updates transfer in one
      // in-flight submission, ordered before the next draw on this queue.
      constexpr VkDeviceSize maxTextureStagingBytes = 96u * 1024u * 1024u;
      stagingBytes = std::min<VkDeviceSize>(
          total,
          std::max<VkDeviceSize>(largestTransfer, maxTextureStagingBytes));
      reusedStaging =
          staging.handle && p.textureUploadStagingCapacity >= stagingBytes;
      if (!reusedStaging) {
        Buffer replacement;
        p.buffer(replacement, stagingBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                 true);
        p.destroy(staging);
        staging = replacement;
        p.textureUploadStagingCapacity = stagingBytes;
      }
      VkCommandBufferAllocateInfo ai{
          VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
      ai.commandPool = p.pool;
      ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
      ai.commandBufferCount = 1;
      check(vkAllocateCommandBuffers(p.device, &ai, &cmd));
      VkCommandBufferBeginInfo begin{
          VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
      begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
      check(vkBeginCommandBuffer(cmd, &begin));
    }
    const double stagingReady = now();
    VkDeviceSize offset = 0;
    auto submitBatch = [&](bool more) {
      const double begin = now();
      check(vkEndCommandBuffer(cmd));
      VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
      submit.commandBufferCount = 1;
      submit.pCommandBuffers = &cmd;
      if (!transferFence) {
        VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        check(vkCreateFence(p.device, &fence, nullptr, &transferFence));
      } else
        check(vkResetFences(p.device, 1, &transferFence));
      check(p.submitQueue(submit, transferFence));
      // Only wait when the next batch needs this staging window and command
      // buffer. The final submission stays ordered before later draws on our
      // single queue, so publication need not block the CPU for completion.
      if (more)
        check(
            vkWaitForFences(p.device, 1, &transferFence, VK_TRUE, UINT64_MAX));
      ++transferBatches;
      if (more) {
        check(vkResetCommandBuffer(cmd, 0));
        VkCommandBufferBeginInfo restart{
            VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        restart.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        check(vkBeginCommandBuffer(cmd, &restart));
      }
      transferWaitMs += now() - begin;
      offset = 0;
    };
    std::vector<VkDescriptorImageInfo> infos;
    if(!source.empty())infos.reserve(source.size()+OVR_MATERIAL_NATIVE_SAMPLERS);
    infos.resize(source.size());
    for (size_t i = 0; i < source.size(); ++i) {
      const auto &t = source[i];
      // Policy (0,0) clamps U and V at every mip, including anisotropic taps.
      const auto imageSampler = t.udimTile ? p.materialSamplers[0] : p.sampler;
      const uint32_t previous =
          previousIndices.empty() ? UINT32_MAX : previousIndices[i];
      if (previous != UINT32_MAX) {
        images[i] = p.textureResources->images[previous];
        infos[i] = {imageSampler, images[i]->image.view,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        continue;
      }
      const VkDeviceSize bytes = t.rgba.size() + t.mips.size();
      if (offset && ((offset + 15) & ~VkDeviceSize(15)) > stagingBytes - bytes)
        submitBatch(true);
      offset = (offset + 15) & ~VkDeviceSize(15);
      uint32_t levels = std::bit_width(std::max(t.width, t.height));
      const double imageBegin = now();
      auto owned = std::make_shared<OwnedTextureImage>(p.device);
      images[i] = owned;
      auto &image = owned->image;
      const VkFormat imageFormat = t.format == TextureFormat::Rgba32Float
                                       ? VK_FORMAT_R32G32B32A32_SFLOAT
                                   : t.format == TextureFormat::Rgba16Float
                                       ? VK_FORMAT_R16G16B16A16_SFLOAT
                                   : t.srgb ? VK_FORMAT_R8G8B8A8_SRGB
                                            : VK_FORMAT_R8G8B8A8_UNORM;
      VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
      ci.imageType = VK_IMAGE_TYPE_2D;
      ci.format = imageFormat;
      ci.extent = {t.width, t.height, 1};
      ci.mipLevels = levels;
      ci.arrayLayers = 1;
      ci.samples = VK_SAMPLE_COUNT_1_BIT;
      ci.tiling = VK_IMAGE_TILING_OPTIMAL;
      ci.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                 VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
      check(vkCreateImage(p.device, &ci, nullptr, &image.handle));
      const double created = now();
      VkMemoryDedicatedRequirements dedicated{
          VK_STRUCTURE_TYPE_MEMORY_DEDICATED_REQUIREMENTS};
      VkMemoryRequirements2 requirements{
          VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2};
      requirements.pNext = &dedicated;
      VkImageMemoryRequirementsInfo2 request{
          VK_STRUCTURE_TYPE_IMAGE_MEMORY_REQUIREMENTS_INFO_2};
      request.image = image.handle;
      vkGetImageMemoryRequirements2(p.device, &request, &requirements);
      const auto &req = requirements.memoryRequirements;
      const uint32_t memoryType =
          p.memoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
      image.allocationBytes = req.size;
      const double requirementsReady = now();
      VkDeviceMemory memory{};
      VkDeviceSize imageOffset = 0;
      bool needsDedicated = !textureBlockBytes ||
                            dedicated.requiresDedicatedAllocation ||
                            req.size >= textureBlockBytes / 2;
      if (!needsDedicated) {
        std::shared_ptr<TextureMemoryBlock> block;
        for (auto it = textureBlocks.rbegin(); it != textureBlocks.rend();
             ++it) {
          if ((*it)->memoryType != memoryType)
            continue;
          const auto used = (*it)->used;
          const auto aligned =
              used + (req.alignment - used % req.alignment) % req.alignment;
          if (aligned <= textureBlockBytes &&
              req.size <= textureBlockBytes - aligned) {
            block = *it;
            imageOffset = aligned;
            break;
          }
        }
        if (!block) {
          auto fresh = std::make_shared<TextureMemoryBlock>();
          fresh->device = p.device;
          fresh->memoryType = memoryType;
          VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
          ai.allocationSize = textureBlockBytes;
          ai.memoryTypeIndex = memoryType;
          VkDeviceMemory allocation{};
          const VkResult allocated =
              vkAllocateMemory(p.device, &ai, nullptr, &allocation);
          if (allocated == VK_SUCCESS) {
            fresh->memory = allocation;
            block = std::move(fresh);
            textureBlocks.push_back(block);
            pooledBytes += textureBlockBytes;
          } else if (allocated == VK_ERROR_OUT_OF_DEVICE_MEMORY) {
            needsDedicated = true;
          } else
            check(allocated);
        }
        if (block) {
          block->used = imageOffset + req.size;
          owned->block = std::move(block);
          memory = owned->block->memory;
          ++pooledImages;
          pooledRequiredBytes += req.size;
        }
      }
      if (needsDedicated) {
        VkMemoryDedicatedAllocateInfo dedicatedInfo{
            VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
        dedicatedInfo.image = image.handle;
        VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        ai.pNext = &dedicatedInfo;
        ai.allocationSize = req.size;
        ai.memoryTypeIndex = memoryType;
        check(vkAllocateMemory(p.device, &ai, nullptr, &image.memory));
        memory = image.memory;
        ++dedicatedImages;
        dedicatedBytes += req.size;
      }
      const double allocated = now();
      check(vkBindImageMemory(p.device, image.handle, memory, imageOffset));
      const double bound = now();
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image = image.handle;
      view.viewType = VK_IMAGE_VIEW_TYPE_2D;
      view.format = imageFormat;
      view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, levels, 0, 1};
      check(vkCreateImageView(p.device, &view, nullptr, &image.view));
      const double viewed = now();
      imageCreationTimings.createMs += created - imageBegin;
      imageCreationTimings.requirementsMs += requirementsReady - created;
      imageCreationTimings.allocateMs += allocated - requirementsReady;
      imageCreationTimings.bindMs += bound - allocated;
      imageCreationTimings.viewMs += viewed - bound;
      const double imageReady = now();
      std::memcpy(static_cast<uint8_t *>(staging.mapped) + offset,
                  t.rgba.data(), t.rgba.size());
      const double copied = now();
      imageAllocationMs += imageReady - imageBegin;
      hostCopyMs += copied - imageReady;
      p.barrier(cmd, image.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                VK_PIPELINE_STAGE_2_NONE, 0, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                VK_ACCESS_2_TRANSFER_WRITE_BIT, 0, levels);
      VkBufferImageCopy copy{};
      copy.bufferOffset = offset;
      copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
      copy.imageExtent = {t.width, t.height, 1};
      vkCmdCopyBufferToImage(cmd, staging.handle, image.handle,
                             VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
      offset += t.rgba.size();
      infos[i] = {imageSampler, image.view,
                  VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
      if (!t.mips.empty()) {
        std::memcpy(static_cast<uint8_t *>(staging.mapped) + offset,
                    t.mips.data(), t.mips.size());
        std::vector<VkBufferImageCopy> copies;
        copies.reserve(levels - 1);
        for (uint32_t level = 1; level < levels; ++level) {
          VkBufferImageCopy mip{};
          mip.bufferOffset = offset;
          mip.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level, 0, 1};
          mip.imageExtent = {std::max(1u, t.width >> level),
                             std::max(1u, t.height >> level), 1};
          copies.push_back(mip);
          offset += size_t(mip.imageExtent.width) * mip.imageExtent.height *
                    t.bytesPerPixel();
        }
        vkCmdCopyBufferToImage(cmd, staging.handle, image.handle,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                               uint32_t(copies.size()), copies.data());
        p.barrier(cmd, image.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                  VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                  VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                  VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                  VK_ACCESS_2_TRANSFER_WRITE_BIT,
                  VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                  VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, 0, levels);
        continue;
      }
      for (uint32_t level = 1; level < levels; ++level) {
        p.barrier(cmd, image.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                  VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                  VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                  VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                  VK_ACCESS_2_TRANSFER_WRITE_BIT,
                  VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                  VK_ACCESS_2_TRANSFER_READ_BIT, level - 1);
        VkImageBlit blit{};
        blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level - 1, 0, 1};
        blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level, 0, 1};
        blit.srcOffsets[1] = {int32_t(std::max(1u, t.width >> (level - 1))),
                              int32_t(std::max(1u, t.height >> (level - 1))),
                              1};
        blit.dstOffsets[1] = {int32_t(std::max(1u, t.width >> level)),
                              int32_t(std::max(1u, t.height >> level)), 1};
        vkCmdBlitImage(cmd, image.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                       image.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1,
                       &blit, VK_FILTER_LINEAR);
      }
      if (levels > 1)
        p.barrier(cmd, image.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                  VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                  VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                  VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                  VK_ACCESS_2_TRANSFER_READ_BIT,
                  VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                  VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, 0, levels - 1);
      p.barrier(cmd, image.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                VK_ACCESS_2_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, levels - 1);
    }
    const double recorded = now();
    imageRecordingMs = recorded - stagingReady - imageAllocationMs -
                       hostCopyMs - transferWaitMs;
    if (cmd)
      submitBatch(false);
    const double submitted = now();
    if (!infos.empty()) {
      const auto view=infos.front().imageView;
      for (auto policy : p.materialSamplers)
        infos.push_back({policy, view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL});
    }
    const VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
         std::max(1u, uint32_t(infos.size()))}};
    VkDescriptorPoolCreateInfo pci{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1;
    pci.poolSizeCount = 2;
    pci.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(p.device, &pci, nullptr, &pool));
    uint32_t count = std::max(1u, uint32_t(infos.size()));
    VkDescriptorSetVariableDescriptorCountAllocateInfo variable{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_VARIABLE_DESCRIPTOR_COUNT_ALLOCATE_INFO};
    variable.descriptorSetCount = 1;
    variable.pDescriptorCounts = &count;
    VkDescriptorSetAllocateInfo dai{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    dai.pNext = &variable;
    dai.descriptorPool = pool;
    dai.descriptorSetCount = 1;
    dai.pSetLayouts = &p.textureLayout;
    check(vkAllocateDescriptorSets(p.device, &dai, &set));
    const VkDescriptorBufferInfo arena{p.fallbackMaterials.handle, 0,
                                       8 * sizeof(uint32_t)};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = set;
    write.dstBinding = 0;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.pBufferInfo = &arena;
    vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
    write.dstBinding = 3;
    write.descriptorCount = count;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = infos.data();
    if (!source.empty())
      vkUpdateDescriptorSets(p.device, 1, &write, 0, nullptr);
    descriptorReady = now();
    if (profile)
      std::fprintf(
          stderr,
          "OVR texture-upload count=%zu reused=%zu base-bytes=%llu "
          "staging-bytes=%llu staging-reused=%d batches=%zu async-final=%d "
          "validate=%.3f pending-wait=%.3f invalidate=%.3f staging=%.3f "
          "image-alloc=%.3f host-copy=%.3f record=%.3f submit-wait=%.3f "
          "descriptors=%.3f ms\n",
          source.size(),
          std::count_if(previousIndices.begin(), previousIndices.end(),
                        [](uint32_t index) { return index != UINT32_MAX; }),
          (unsigned long long)total, (unsigned long long)stagingBytes,
          int(reusedStaging), transferBatches, int(bool(cmd)),
          validated - started, previousRetired - validated,
          invalidated - previousRetired, stagingReady - invalidated,
          imageAllocationMs, hostCopyMs, imageRecordingMs, transferWaitMs,
          descriptorReady - submitted);
    if (profile)
      std::fprintf(stderr,
                   "OVR texture-image create=%.3f requirements=%.3f "
                   "allocate=%.3f bind=%.3f view=%.3f pooled=%zu dedicated=%zu "
                   "blocks=%zu block-bytes=%llu pooled-required-bytes=%llu "
                   "dedicated-bytes=%llu ms\n",
                   imageCreationTimings.createMs,
                   imageCreationTimings.requirementsMs,
                   imageCreationTimings.allocateMs, imageCreationTimings.bindMs,
                   imageCreationTimings.viewMs, pooledImages, dedicatedImages,
                   textureBlocks.size(), (unsigned long long)pooledBytes,
                   (unsigned long long)pooledRequiredBytes,
                   (unsigned long long)dedicatedBytes);
  } catch (...) {
    if (cmd) {
      p.waitDeviceIdle();
      vkFreeCommandBuffers(p.device, p.pool, 1, &cmd);
    }
    images.clear();
    if (pool)
      vkDestroyDescriptorPool(p.device, pool, nullptr);
    throw;
  }
  uploaded->images = std::move(images);
  uploaded->pool = pool;
  uploaded->set = set;
  if (cmd) {
    p.pendingTextureUploadCommand = cmd;
    p.pendingTextureUploadResources = uploaded;
  }
  p.textureResources = std::move(uploaded);
  p.textureSet = set;
  p.textureCount = uint32_t(input.size());
  p.textureDimensions = std::move(dimensions);
  if (coverage != detail::TextureCoverageChange::Unreferenced) {
    p.environmentField.samplingReady = false;
    if (p.environmentProbes)
      p.environmentProbes->invalidate();
  }
}

} // namespace ovr
