// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::prepareDepthCapture(
    const DepthCaptureRequest &request, const detail::DepthCaptureScene &scene,
    CaptureBuffers &scratch, const std::shared_ptr<MaterialSnapshot> &materials)
    -> CapturePlan {
  CapturePlan plan;
  const auto layers = uint32_t(request.viewProjections.size());
  auto &variants = materialPipelines(materials);
  auto &pipelines = variants.captureDepthPipelines;
  if (materials && materials->programs) {
    for (const auto &item : scene.draws) {
      auto &program =
          materials->programs
              ->classes[materials->programs->rasterLit ? 0
                                                       : item.materialClass];
      if (program.depthVertex.empty())
        throw std::runtime_error("Material depth program was not prepared");
      if (!program.captureDepth)
        createPublicDepthPipeline(variants, true, &program);
    }
  } else {
    if (!pipelines.opaque)
      createPublicDepthPipeline(variants, false);
    if (!pipelines.opacity &&
        std::any_of(scene.draws.begin(), scene.draws.end(),
                    [](const auto &item) { return item.opacity; }))
      createPublicDepthPipeline(variants, true);
  }
  if (scratch.instanceCapacity < scene.instances.size()) {
    Buffer next;
    const size_t capacity =
        std::max(scene.instances.size(), scratch.instanceCapacity * 2);
    buffer(next, capacity * sizeof(Instance), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
           true);
    destroy(scratch.instances);
    scratch.instances = next;
    scratch.instanceCapacity = capacity;
  }
  detail::packInstanceTable(scratch.instances.mapped, scene.instances);
  auto &bounds = plan.bounds;
  bounds.reserve(scene.draws.size());
  for (const auto &item : scene.draws)
    bounds.emplace_back(item.draw, scene.instances.transform(item.draw.firstInstance));
  auto &commands = plan.commands;
  auto &batches = plan.batches;
  auto &layerBatches = plan.layerBatches;
  layerBatches.resize(layers);
  // Bound temporary command storage; large or unsupported requests retain the
  // direct path. Draw order, visibility culling and instance indices are
  // unchanged.
  constexpr size_t indirectBudget = 32u * 1024 * 1024;
  const bool indirect = plan.indirect =
      maxCaptureIndirectDraws &&
      scene.draws.size() <=
          indirectBudget / sizeof(VkDrawIndexedIndirectCommand) / layers;
  if (indirect) {
    commands.reserve(scene.draws.size() * layers);
    for (uint32_t layer = 0; layer < layers; ++layer) {
      const Frustum frustum(request.viewProjections[layer]);
      auto &range = layerBatches[layer];
      range[0] = batches.size();
      scene.visit(
          [&](size_t index) { return frustum.outside(bounds[index]); },
          [&](const detail::DepthCaptureScene::Item &item) {
            const auto &draw = item.draw;
            if (batches.size() == range[0] ||
                batches.back().opacity != item.opacity ||
                batches.back().materialClass != item.materialClass ||
                batches.back().cull != draw.cullBackFaces ||
                batches.back().clockwise != draw.frontFaceClockwise ||
                batches.back().count == maxCaptureIndirectDraws)
              batches.push_back({uint32_t(commands.size()), 0, item.opacity,
                                 draw.cullBackFaces, draw.frontFaceClockwise,
                                 item.materialClass});
            commands.push_back({draw.indexCount, draw.instanceCount,
                                draw.firstIndex, 0, draw.firstInstance});
            ++batches.back().count;
          });
      range[1] = batches.size();
    }
    const size_t bytes = commands.size() * sizeof(VkDrawIndexedIndirectCommand);
    if (bytes > scratch.indirectCapacity) {
      Buffer next;
      const size_t capacity = std::min<size_t>(
          indirectBudget, std::max(bytes, scratch.indirectCapacity * 2));
      buffer(next, capacity,
             VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
             true);
      destroy(scratch.indirect);
      scratch.indirect = next;
      scratch.indirectCapacity = capacity;
    }
    if (bytes)
      std::memcpy(scratch.indirect.mapped, commands.data(), bytes);
  }
  return plan;
}

auto VulkanBackend::Impl::recordDepthCapture(
    VkCommandBuffer cmd, DepthTarget &target,
    const DepthCaptureRequest &request, const detail::DepthCaptureScene &scene,
    const CaptureBuffers &scratch, const CapturePlan &plan,
    const DepthTarget *seed, std::span<const VkRect2D> regions,
    const std::shared_ptr<MaterialSnapshot> &materials) -> void {
  const auto &pipelines = materialPipelines(materials).captureDepthPipelines;
  if (indexCount) {
    bindSceneVertices(cmd, scratch.instances.handle, scene.instances.size());
    vkCmdBindIndexBuffer(cmd, indices.handle, 0, VK_INDEX_TYPE_UINT32);
    const auto captureLayout =
        materials && materials->programs ? materialLayout : layout;
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, captureLayout,
                            1, 1, materials ? &materials->set : &textureSet, 0,
                            nullptr);
  }
  recordCaptureTarget(cmd, target, request, seed, regions, [&](uint32_t layer) {
    const auto captureLayout =
        materials && materials->programs ? materialLayout : layout;
    const auto &matrix = request.viewProjections[layer];
    vkCmdPushConstants(cmd, captureLayout, graphicsPushStages, 0,
                       sizeof(matrix), matrix.data());
    const Frustum frustum(matrix);
    VkPipeline current{};
    if (plan.indirect) {
      const auto range = plan.layerBatches[layer];
      for (size_t i = range[0]; i < range[1]; ++i) {
        const auto &batch = plan.batches[i];
        const auto pipeline = materials && materials->programs
                                  ? materials->programs
                                        ->classes[materials->programs->rasterLit
                                                      ? 0
                                                      : batch.materialClass]
                                        .captureDepth
                              : batch.opacity ? pipelines.opacity
                                              : pipelines.opaque;
        if (pipeline != current) {
          vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
          current = pipeline;
        }
        vkCmdSetCullMode(cmd, batch.cull ? VK_CULL_MODE_BACK_BIT
                                         : VK_CULL_MODE_NONE);
        vkCmdSetFrontFace(cmd, batch.clockwise
                                   ? VK_FRONT_FACE_CLOCKWISE
                                   : VK_FRONT_FACE_COUNTER_CLOCKWISE);
        vkCmdDrawIndexedIndirect(
            cmd, scratch.indirect.handle,
            VkDeviceSize(batch.first) * sizeof(VkDrawIndexedIndirectCommand),
            batch.count, sizeof(VkDrawIndexedIndirectCommand));
      }
    } else
      scene.visit(
          [&](size_t index) { return frustum.outside(plan.bounds[index]); },
          [&](const detail::DepthCaptureScene::Item &item) {
            const auto pipeline =
                materials && materials->programs
                    ? materials->programs
                          ->classes[materials->programs->rasterLit
                                        ? 0
                                        : item.materialClass]
                          .captureDepth
                : item.opacity ? pipelines.opacity
                               : pipelines.opaque;
            if (pipeline != current) {
              vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
              current = pipeline;
            }
            const auto &draw = item.draw;
            vkCmdSetCullMode(cmd, draw.cullBackFaces ? VK_CULL_MODE_BACK_BIT
                                                     : VK_CULL_MODE_NONE);
            vkCmdSetFrontFace(cmd, draw.frontFaceClockwise
                                       ? VK_FRONT_FACE_CLOCKWISE
                                       : VK_FRONT_FACE_COUNTER_CLOCKWISE);
            vkCmdDrawIndexed(cmd, draw.indexCount, draw.instanceCount,
                             draw.firstIndex, 0, draw.firstInstance);
          });
  });
}

DepthCapture VulkanBackend::captureDepth(const DepthCaptureRequest &request) {
  auto &p = *impl;
  const auto materials = p.materialSnapshot;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  detail::DepthCaptureScene scene(
      request, p.indexCount, p.textureCount,
      materials ? std::span<const uint32_t>(materials->classes)
                : std::span<const uint32_t>{},
      materials ? std::span<const uint8_t>(materials->blending)
                : std::span<const uint8_t>{});
  if (materials && p.indexCount &&
      materials->classes.size() != scene.instances.size())
    throw std::invalid_argument(
        "Material mapping differs from capture instances");
  auto &scratch = p.depthCapture;
  // The preceding capture completes before returning. Dedicated scratch never
  // reuses a main frame slot or invalidates a caller's pending frame token.
  if (!scratch.command) {
    VkCommandBufferAllocateInfo allocate{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    allocate.commandPool = p.pool;
    allocate.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocate.commandBufferCount = 1;
    check(vkAllocateCommandBuffers(p.device, &allocate, &scratch.command));
  }
  if (!scratch.fence) {
    VkFenceCreateInfo create{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    check(vkCreateFence(p.device, &create, nullptr, &scratch.fence));
  }
  if (p.timestampBits && !scratch.queries) {
    VkQueryPoolCreateInfo create{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    create.queryType = VK_QUERY_TYPE_TIMESTAMP;
    create.queryCount = 2;
    check(vkCreateQueryPool(p.device, &create, nullptr, &scratch.queries));
  }
  auto output = std::shared_ptr<VulkanDepthStorage>(
      new VulkanDepthStorage, [owner = impl](VulkanDepthStorage *storage) {
        owner->recycleDepthTarget(std::move(storage->target));
        delete storage;
      });
  const uint32_t layers = uint32_t(request.viewProjections.size());
  output->target = p.takeDepthTarget(request.width, request.height, layers);
  auto &target = output->target;
  if (!target.image.handle) {
    p.image(target.image, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
            VK_IMAGE_ASPECT_DEPTH_BIT, request.width, request.height, 1,
            VK_SAMPLE_COUNT_1_BIT, layers);
    target.layers.resize(layers);
    for (uint32_t layer = 0; layer < layers; ++layer) {
      VkImageViewCreateInfo create{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      create.image = target.image.handle;
      create.viewType = VK_IMAGE_VIEW_TYPE_2D;
      create.format = VK_FORMAT_D32_SFLOAT;
      create.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, layer, 1};
      check(
          vkCreateImageView(p.device, &create, nullptr, &target.layers[layer]));
    }
  }
  output->readback = [owner = impl, image = target.image, w = request.width,
                      h = request.height,
                      layers](std::span<float> destination) {
    owner->readDepth(image, w, h, layers, destination);
  };
  const auto plan = p.prepareDepthCapture(request, scene, scratch, materials);
  const auto cmd = scratch.command;
  check(vkResetCommandBuffer(cmd, 0));
  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  check(vkBeginCommandBuffer(cmd, &begin));
  if (scratch.queries) {
    vkCmdResetQueryPool(cmd, scratch.queries, 0, 2);
    vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT,
                         scratch.queries, 0);
  }
  if (materials)
    materials->storage->recordUpload(cmd);
  p.recordDepthCapture(cmd, target, request, scene, scratch, plan, nullptr, {},
                       materials);
  if (scratch.queries)
    vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT,
                         scratch.queries, 1);
  check(vkEndCommandBuffer(cmd));
  check(vkResetFences(p.device, 1, &scratch.fence));
  VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  submit.commandBufferCount = 1;
  submit.pCommandBuffers = &scratch.command;
  auto status = p.submitQueue(submit, scratch.fence);
  if (status == VK_SUCCESS && materials)
    materials->storage->submitted();
  if (status == VK_SUCCESS)
    status = vkWaitForFences(p.device, 1, &scratch.fence, VK_TRUE, UINT64_MAX);
  if (status != VK_SUCCESS) {
    p.failed = true;
    p.waitDeviceIdle();
    check(status);
  }
  if (materials)
    materials->storage->retireUpload();
  double gpuMs = 0;
  if (scratch.queries) {
    uint64_t times[2];
    check(vkGetQueryPoolResults(p.device, scratch.queries, 0, 2, sizeof(times),
                                times, sizeof(uint64_t),
                                VK_QUERY_RESULT_64_BIT));
    const uint64_t mask = p.timestampBits == 64
                              ? UINT64_MAX
                              : ((uint64_t(1) << p.timestampBits) - 1);
    gpuMs = double((times[1] - times[0]) & mask) * p.timestampPeriod / 1e6;
  }
  target.ready = true;
  return {request.width, request.height, layers, gpuMs, std::move(output)};
}

} // namespace ovr
