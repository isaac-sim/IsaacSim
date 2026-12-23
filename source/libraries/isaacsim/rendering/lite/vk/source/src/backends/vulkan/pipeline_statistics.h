// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdio>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Opt-in compile statistics. Never affects the normal submission path; callers
// enable the extension/feature and capture flag only for diagnostic runs.
inline void printPipelineStatistics(VkDevice device, VkPipeline pipeline,
                                    const char *role, bool area, bool shadows,
                                    bool opacity) {
  auto properties = reinterpret_cast<PFN_vkGetPipelineExecutablePropertiesKHR>(
      vkGetDeviceProcAddr(device, "vkGetPipelineExecutablePropertiesKHR"));
  auto statistics = reinterpret_cast<PFN_vkGetPipelineExecutableStatisticsKHR>(
      vkGetDeviceProcAddr(device, "vkGetPipelineExecutableStatisticsKHR"));
  if (!properties || !statistics)
    return;
  VkPipelineInfoKHR info{VK_STRUCTURE_TYPE_PIPELINE_INFO_KHR};
  info.pipeline = pipeline;
  uint32_t count = 0;
  if (properties(device, &info, &count, nullptr) != VK_SUCCESS)
    return;
  std::vector<VkPipelineExecutablePropertiesKHR> executables(
      count, {VK_STRUCTURE_TYPE_PIPELINE_EXECUTABLE_PROPERTIES_KHR});
  if (properties(device, &info, &count, executables.data()) != VK_SUCCESS)
    return;
  for (uint32_t i = 0; i < count; ++i) {
    VkPipelineExecutableInfoKHR executable{
        VK_STRUCTURE_TYPE_PIPELINE_EXECUTABLE_INFO_KHR};
    executable.pipeline = pipeline;
    executable.executableIndex = i;
    uint32_t n = 0;
    if (statistics(device, &executable, &n, nullptr) != VK_SUCCESS)
      continue;
    std::vector<VkPipelineExecutableStatisticKHR> values(
        n, {VK_STRUCTURE_TYPE_PIPELINE_EXECUTABLE_STATISTIC_KHR});
    if (statistics(device, &executable, &n, values.data()) != VK_SUCCESS)
      continue;
    for (uint32_t j = 0; j < n; ++j) {
      const auto &value = values[j];
      char formatted[64];
      switch (value.format) {
      case VK_PIPELINE_EXECUTABLE_STATISTIC_FORMAT_BOOL32_KHR:
        std::snprintf(formatted, sizeof(formatted), "%u", value.value.b32);
        break;
      case VK_PIPELINE_EXECUTABLE_STATISTIC_FORMAT_INT64_KHR:
        std::snprintf(formatted, sizeof(formatted), "%lld", (long long)value.value.i64);
        break;
      case VK_PIPELINE_EXECUTABLE_STATISTIC_FORMAT_UINT64_KHR:
        std::snprintf(formatted, sizeof(formatted), "%llu", (unsigned long long)value.value.u64);
        break;
      case VK_PIPELINE_EXECUTABLE_STATISTIC_FORMAT_FLOAT64_KHR:
        std::snprintf(formatted, sizeof(formatted), "%.17g", value.value.f64);
        break;
      default:
        std::snprintf(formatted, sizeof(formatted), "unknown");
        break;
      }
      // One stdio operation keeps each record intact when material preparation
      // and the render thread report different pipelines concurrently.
      std::fprintf(stderr,
          "OVRPIPELINE role=%s area=%d shadows=%d opacity=%d "
          "executable=%u stages=%u name=\"%s\" statistic=\"%s\" value=%s description=\"%s\"\n",
          role, area, shadows, opacity, i, executables[i].stages,
          executables[i].name, value.name, formatted, value.description);
    }
  }
}
} // namespace ovr::detail
