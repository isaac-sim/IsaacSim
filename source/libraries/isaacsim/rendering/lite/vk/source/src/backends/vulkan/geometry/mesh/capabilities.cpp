// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "capabilities.h"
#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace ovr::detail {
MeshCapabilities MeshCapabilities::query(VkPhysicalDevice device) {
  MeshCapabilities result;
  uint32_t count{};
  auto status =
      vkEnumerateDeviceExtensionProperties(device, nullptr, &count, nullptr);
  if (status != VK_SUCCESS)
    throw std::runtime_error("Cannot enumerate mesh shader extensions");
  std::vector<VkExtensionProperties> extensions(count);
  status = vkEnumerateDeviceExtensionProperties(device, nullptr, &count,
                                                extensions.data());
  if (status != VK_SUCCESS)
    throw std::runtime_error("Cannot read mesh shader extensions");
  result.extension =
      std::any_of(extensions.begin(), extensions.end(), [](const auto &e) {
        return std::strcmp(e.extensionName,
                           VK_EXT_MESH_SHADER_EXTENSION_NAME) == 0;
      });
  if (!result.extension)
    return result;
  VkPhysicalDeviceFeatures2 features{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
  features.pNext = &result.features;
  vkGetPhysicalDeviceFeatures2(device, &features);
  VkPhysicalDeviceProperties2 properties{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext = &result.properties;
  vkGetPhysicalDeviceProperties2(device, &properties);
  result.maxBoundDescriptorSets =
      properties.properties.limits.maxBoundDescriptorSets;
  return result;
}

std::string_view MeshCapabilities::unavailable(uint32_t lanes,
                                               bool primitiveCoverage) const {
  if (!extension || !features.meshShader)
    return "VK_EXT_mesh_shader meshShader unavailable";
  const auto &p = properties;
  if (!lanes || lanes > p.maxMeshWorkGroupInvocations ||
      lanes > p.maxMeshWorkGroupSize[0])
    return "Mesh workgroup size unsupported";
  if (p.maxMeshOutputVertices < 128 || p.maxMeshOutputPrimitives < 128)
    return "Regional cluster exceeds mesh output limits";
  if (!p.maxMeshWorkGroupTotalCount || !p.maxMeshWorkGroupCount[0])
    return "No mesh dispatch capacity";
  if (maxBoundDescriptorSets < 6)
    return "Mesh surface requires six descriptor sets";
  if (!p.meshOutputPerVertexGranularity || !p.meshOutputPerPrimitiveGranularity)
    return "Invalid mesh output granularity";
  const auto rounded = [](uint32_t granularity) {
    return (uint64_t(128) + granularity - 1) / granularity * granularity;
  };
  const auto output = rounded(p.meshOutputPerVertexGranularity) * 32 +
                      rounded(p.meshOutputPerPrimitiveGranularity) *
                          (primitiveCoverage ? 64 : 48);
  const uint32_t shared = primitiveCoverage ? 2560 : 128;
  if (p.maxMeshOutputComponents < 32 || output > p.maxMeshOutputMemorySize ||
      output > p.maxMeshPayloadAndOutputMemorySize ||
      p.maxMeshSharedMemorySize < shared ||
      p.maxMeshPayloadAndSharedMemorySize < shared)
    return "Mesh surface exceeds output/shared storage limits";
  return {};
}

MeshCommands MeshCommands::load(VkDevice device) {
  MeshCommands result;
  result.draw = reinterpret_cast<PFN_vkCmdDrawMeshTasksEXT>(
      vkGetDeviceProcAddr(device, "vkCmdDrawMeshTasksEXT"));
  result.indirect = reinterpret_cast<PFN_vkCmdDrawMeshTasksIndirectEXT>(
      vkGetDeviceProcAddr(device, "vkCmdDrawMeshTasksIndirectEXT"));
  result.indirectCount =
      reinterpret_cast<PFN_vkCmdDrawMeshTasksIndirectCountEXT>(
          vkGetDeviceProcAddr(device, "vkCmdDrawMeshTasksIndirectCountEXT"));
  if (!result.draw || !result.indirect || !result.indirectCount)
    throw std::runtime_error(
        "Enabled mesh shader device lacks EXT entry points");
  return result;
}
} // namespace ovr::detail
