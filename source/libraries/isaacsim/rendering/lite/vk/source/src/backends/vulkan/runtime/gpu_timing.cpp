// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "renderer_state.h"
#include <algorithm>
#include <cstdio>

namespace ovr {
void VulkanBackend::Impl::readGpuTimings(uint32_t slot) {
  auto &p = *this;
  auto &s = slots[slot];
  if (!s.serial || s.gpuTimingSerial == s.serial)
    return;
  // Reported here so the provider's slot-reuse path (which never calls
  // waitView) prints it too; needs OVR_PROFILE_GPU_PASSES as well.
    if (s.diffuseIrradianceActive && p.diffuseIrradiance->profiling()) {
      const auto stats = p.diffuseIrradiance->snapshot(slot, true);
      // Probes holding a traced connectivity map (diffuse_connectivity_map.glsl).
      unsigned maps = 0;
      for (const auto &probe : stats.probes)
        maps += probe.connectivityState[0] != 0;
      std::fprintf(
          stderr,
          "OVRGIDEPENDENCIES serial=%llu changed=%u affected=%u captures=%u "
          "queries=%u hits=%u pending=%u probes=%u primary=%u source=%u "
          "grid=%u,%u,%u origin=%.9g,%.9g,%.9g spacing=%.9g,%.9g,%.9g "
          "cell_queries=%u cell_fallback=%u cell_objects=%u cell_hits=%u maps=%u\n",
          static_cast<unsigned long long>(s.serial), stats.dependencies[0],
          stats.dependencies[1], stats.work[0], stats.work[1], stats.work[2],
          stats.schedule[1],
          stats.counts[0] * stats.counts[1] * stats.counts[2],
          stats.dependencies[2], stats.dependencies[3],
          stats.counts[0], stats.counts[1], stats.counts[2],
          stats.origin[0], stats.origin[1], stats.origin[2],
          stats.spacing[0], stats.spacing[1], stats.spacing[2],
          stats.cellQueries[0], stats.cellQueries[1], stats.cellQueries[2],
          stats.cellQueries[3], maps);
    }
  // The caller has already observed this submission's fence (or device idle).
  // Queries are read once, before their slot can be reset for another frame.
  uint64_t times[Impl::profileTimestampCount]{};
  uint64_t mask = 0;
  // A queue without timestamp support can still render and retain frames.
  // Zero is the existing "timing unavailable" value in the frame result.
  s.gpuMilliseconds = 0;
  if (p.queries) {
    check(vkGetQueryPoolResults(
        p.device, p.queries, slot * p.timestampsPerFrame,
        p.timestampsPerFrame, sizeof(uint64_t) * p.timestampsPerFrame, times,
        sizeof(uint64_t), VK_QUERY_RESULT_64_BIT));
    mask = p.timestampBits == 64 ? UINT64_MAX
                                 : ((uint64_t(1) << p.timestampBits) - 1);
    const bool profiled = p.timestampsPerFrame == Impl::profileTimestampCount;
    s.gpuMilliseconds =
        double((times[profiled ? 22 : 1] - times[profiled ? 42 : 0]) & mask) *
        p.timestampPeriod / 1e6;
  }
  if (p.queries && p.timestampsPerFrame == Impl::profileTimestampCount) {
    const auto interval = [&](uint32_t end) {
      return double((times[end] - times[end - 1]) & mask) *
             p.timestampPeriod / 1e6;
    };
    const double coverageMilliseconds = double((times[71]-times[59])&mask)*p.timestampPeriod/1e6;
    const double probeMilliseconds =
        double((times[21] - times[20]) & mask) * p.timestampPeriod / 1e6;
    const double diffuseVisibilityMilliseconds =
        double((times[29] - times[28]) & mask) * p.timestampPeriod / 1e6;
    std::fprintf(
        stderr,
        "OVRGPUPASSES serial=%llu width=%u height=%u output_width=%u "
        "output_height=%u shadow=%.6f "
        "receiver=%.6f sky=%.6f visibility=%.6f ao-prepass=%.6f "
        "ssao=%.6f blur=%.6f color-depth=%.6f surface-motion=%.6f "
        "material-prepare=%.6f "
        "environment-visibility=%.6f "
        "visibility-classify=%.6f visibility-evaluate=%.6f "
        "surface-history=%.6f direct-lighting=%.6f color=%.6f "
        "capture=%.6f total=%.6f "
        "environment-field=%.6f environment-sampling=%.6f "
        "environment-source=%.6f clusters=%.6f shadow-maps=%.6f "
        "environment-probes=%.6f "
        "scene-acceleration=%.6f diffuse-update=%.6f "
        "diffuse-schedule=%.6f diffuse-evaluate=%.6f "
        "diffuse-primary=%.6f diffuse-source=%.6f diffuse-integrate=%.6f "
        "diffuse-visibility=%.6f selection-raster-copy=%.6f "
        "selection-outline=%.6f selection-total=%.6f "
        "diffuse-material=%.6f diffuse-lighting=%.6f "
        "camera-seed=%.6f camera-hierarchy=%.6f camera-cull=%.6f "
        "instance-upload=%.6f camera-seed-cull=%.6f camera-seed-compact=%.6f "
        "camera-main-cull=%.6f camera-main-compact=%.6f "
        "regional-selection=%.6f regional-occlusion=%.6f "
        "diffuse-material-ordinary=%.6f diffuse-material-regional=%.6f "
        "diffuse-material-finish=%.6f regional-admission=%.6f regional-traversal=%.6f "
        "regional-commands=%.6f mesh-commands=%.6f regional-diagnostics=%.6f "
        "coverage-preparation=%.6f coverage-upload=%.6f coverage-exclusion=%.6f "
        "coverage-initialize=%.6f coverage-requests=%.6f coverage-acquire=%.6f "
        "coverage-capture=%.6f coverage-layers=%.6f coverage-resolve=%.6f "
        "coverage-work=%.6f coverage-light-field=%.6f coverage-mask=%.6f coverage-diagnostics=%.6f\n",
        static_cast<unsigned long long>(s.serial), p.width, p.height,
        p.outputWidth, p.outputHeight,
        double((times[5] - times[0]) & mask) * p.timestampPeriod / 1e6 - coverageMilliseconds,
        interval(6) - double((times[41] - times[38]) & mask) *
                          p.timestampPeriod / 1e6,
        double((times[34] - times[33]) & mask) * p.timestampPeriod / 1e6,
        interval(7), interval(8), interval(9), interval(10), interval(11),
        interval(12), interval(13), interval(14), interval(15), interval(16),
        interval(17), interval(18),
        interval(19) - diffuseVisibilityMilliseconds,
        double((times[22] - times[19]) & mask) * p.timestampPeriod / 1e6,
        s.gpuMilliseconds, interval(1), interval(2), interval(3),
        interval(4) - probeMilliseconds, interval(5) - coverageMilliseconds, probeMilliseconds,
        double((times[23] - times[0]) & mask) * p.timestampPeriod / 1e6,
        // The GI update runs after the shadow pass (stamps 73 .. 24).
        double((times[24] - times[73]) & mask) * p.timestampPeriod / 1e6,
        double((times[25] - times[73]) & mask) * p.timestampPeriod / 1e6,
        double((times[24] - times[25]) & mask) * p.timestampPeriod / 1e6,
        double((times[26] - times[25]) & mask) * p.timestampPeriod / 1e6,
        double((times[27] - times[26]) & mask) * p.timestampPeriod / 1e6,
        p.diffuseIrradianceOptions &&
                p.diffuseIrradianceOptions->stagedUpdates
            ? double((times[24] - times[27]) & mask) * p.timestampPeriod / 1e6
            : 0,
        diffuseVisibilityMilliseconds,
        double((times[31] - times[30]) & mask) * p.timestampPeriod / 1e6,
        double((times[32] - times[31]) & mask) * p.timestampPeriod / 1e6,
        double((times[32] - times[30]) & mask) * p.timestampPeriod / 1e6,
        double((times[36] - times[35]) & mask) * p.timestampPeriod / 1e6,
        double((times[37] - times[36]) & mask) * p.timestampPeriod / 1e6,
        interval(39), interval(40), interval(41),
        double((times[72] - times[42]) & mask) * p.timestampPeriod / 1e6,
        interval(44), interval(45), interval(47), interval(48),
        double((times[58] - times[54]) & mask) * p.timestampPeriod / 1e6,
        interval(57),
        s.diffuseMaterialTiming
            ? double((times[52] - times[35]) & mask) * p.timestampPeriod / 1e6 : 0,
        s.diffuseMaterialTiming ? interval(53) : 0,
        s.diffuseMaterialTiming
            ? double((times[36] - times[53]) & mask) * p.timestampPeriod / 1e6 : 0,
        interval(55), interval(56), interval(58), interval(50), interval(51),
        double((times[70]-times[59])&mask)*p.timestampPeriod/1e6,
        interval(60),interval(61),interval(62),interval(63),interval(64),
        interval(65),interval(66),interval(67),interval(68),interval(69),interval(70),interval(71));
  }
  if (p.queries && p.timestampsPerFrame == Impl::profileTimestampCount) {
    const auto span = [&](uint32_t from, uint32_t to) {
      return double((times[to] - times[from]) & mask) * p.timestampPeriod / 1e6;
    };
    // The "capture" tail of OVRGPUPASSES (19..22), split at 74..76.
    std::fprintf(stderr,
                 "OVRGPUTAIL serial=%llu color-tail=%.6f visible-depth=%.6f edge-aa=%.6f "
                 "output=%.6f\n",
                 static_cast<unsigned long long>(s.serial), span(19, 74), span(74, 75),
                 span(75, 76), span(76, 22));
  }
  if (p.rasterQueries) {
    // Values are returned in increasing statistic-bit order. Read only after
    // the ordinary frame fence; instrumentation adds no GPU/CPU round trip.
    using Counts = std::array<uint64_t, 6>;
    std::array<Counts, RasterPassCount> parts{};
    for (uint32_t index = 0; index < p.rasterQueriesPerFrame(); ++index) {
      if (p.profileRasterPasses && !(s.rasterPassMask & (1u << index))) continue;
      auto& work = parts[index];
      check(vkGetQueryPoolResults(p.device, p.rasterQueries,
          slot * p.rasterQueriesPerFrame() + index, 1,
          sizeof(work), work.data(), sizeof(work), VK_QUERY_RESULT_64_BIT));
    }
    const auto print = [&](const char *name, const Counts &work) {
#ifdef OVR_VULKAN_MESH
      if (p.meshMaxGroups) {
        std::fprintf(
            stderr,
            "OVRMESHRASTER pass=%s serial=%llu fragment-invocations=%llu "
            "mesh-invocations-valid=%u mesh-invocations=%llu\n",
            name ? name : "frame", static_cast<unsigned long long>(s.serial),
            static_cast<unsigned long long>(work[0]),
            unsigned(p.meshQuerySupported),
            static_cast<unsigned long long>(p.meshQuerySupported ? work[1]
                                                                 : 0));
        return;
      }
#endif
      if (p.profileRasterPasses)
        std::fprintf(stderr, "OVRRASTERPASS pass=%s ", name);
      else
        std::fprintf(stderr, "OVRRASTERWORK ");
      std::fprintf(stderr, "serial=%llu vertices=%llu primitives=%llu "
        "vertex-invocations=%llu clip-invocations=%llu clip-primitives=%llu "
        "fragment-invocations=%llu\n",
        static_cast<unsigned long long>(s.serial),
        static_cast<unsigned long long>(work[0]), static_cast<unsigned long long>(work[1]),
        static_cast<unsigned long long>(work[2]), static_cast<unsigned long long>(work[3]),
        static_cast<unsigned long long>(work[4]), static_cast<unsigned long long>(work[5]));
    };
    if (p.profileRasterPasses) {
      constexpr const char* names[]{"camera-seed", "surface-identity", "color-prefix",
          "color-ordinary-material", "color-regional-material", "color-tail"};
      static_assert(std::size(names) == RasterPassCount);
      for (uint32_t index = 0; index < ColorPrefixPass; ++index)
        if (s.rasterPassMask & (1u << index)) print(names[index], parts[index]);
      Counts color{};
      // Explicit zero rows distinguish inactive scopes from missing results.
      // The legacy aggregate covers the same draws without nesting queries.
      for (uint32_t index = ColorPrefixPass; index < RasterPassCount; ++index) {
        print(names[index], parts[index]);
        for (size_t field = 0; field < color.size(); ++field)
          color[field] += parts[index][field];
      }
      print("color", color);
    } else {
      print(nullptr, parts[0]);
    }
  }
  s.gpuTimingSerial = s.serial;
}

void VulkanBackend::Impl::flushGpuTimings() {
  if (timestampsPerFrame != profileTimestampCount && !rasterQueries)
    return;
  // Resize/teardown already wait for GPU completion. Preserve serial ordering
  // when the ring wraps, including its last frames with no consumer readback.
  std::array<std::pair<uint64_t, uint32_t>, frameCount> pending{};
  for (uint32_t i = 0; i < frameCount; ++i)
    pending[i] = {slots[i].serial, i};
  std::sort(pending.begin(), pending.end());
  for (const auto &[serial, slot] : pending)
    if (serial)
      readGpuTimings(slot);
}
} // namespace ovr
