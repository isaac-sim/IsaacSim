// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "frame_recording.h"

namespace ovr {
void VulkanBackend::Impl::FrameRecording::begin() {
  check(vkBeginCommandBuffer(s.cmd, &bi));
  // Before any other compute binding: its private layout disturbs no set a
  // later pass relies on (shadow_range.cpp, guide H54).
  if (!depthOnly)
    p.recordShadowRanges(s, shadows);
  if (p.queries) {
    vkCmdResetQueryPool(s.cmd, p.queries, queryBase, p.timestampsPerFrame);
    // Include instance transfers/composition and retained work-table uploads
    // in the ordinary frame result, not just the later rendering passes.
    vkCmdWriteTimestamp2(
        s.cmd, VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, p.queries,
        queryBase +
            (p.timestampsPerFrame == Impl::profileTimestampCount ? 42 : 0));
  }
  s.rasterPassMask = 0;
  s.aoDepthCurrent = false;
  if (p.rasterQueries) {
    vkCmdResetQueryPool(s.cmd, p.rasterQueries, slot * p.rasterQueriesPerFrame(),
                       p.rasterQueriesPerFrame());
    if (!p.profileRasterPasses)
      vkCmdBeginQuery(s.cmd, p.rasterQueries, slot, 0);
  }
  if (p.diffuseReceivers)
    p.diffuseReceivers->prepareImage(s.cmd);
  if (p.diffuseReceiverResolve)
    p.diffuseReceiverResolve->prepareImages(s.cmd);
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 2,
                          1, &s.environmentSet, 0, nullptr);
  if (rayActive || p.diffuseIrradiance) {
    const auto raySet = p.softwareScene ? p.softwareScene->descriptors(slot)
                                        : p.rayScene->descriptors(slot);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 3,
                            1, &raySet, 0, nullptr);
  }
  // All graphics pipelines share these Vulkan 1.3 dynamic states. The shadow
  // viewport has positive height; color/AO use negative height for top-down
  // output.
  vkCmdSetDepthBias(s.cmd, 0, 0, 0);
  // Optional profiler regions annotate the ordinary queued frame. They add
  // no timestamps, barriers, submissions or waits.
}

} // namespace ovr
