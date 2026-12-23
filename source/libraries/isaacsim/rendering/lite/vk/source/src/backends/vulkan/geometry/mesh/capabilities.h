// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <string_view>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Optional acceleration of the same published regional geometry. Querying this
// object never enables features or changes the portable device requirements.
struct MeshCapabilities {
  bool extension{};
  VkPhysicalDeviceMeshShaderFeaturesEXT features{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MESH_SHADER_FEATURES_EXT};
  VkPhysicalDeviceMeshShaderPropertiesEXT properties{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MESH_SHADER_PROPERTIES_EXT};
  uint32_t maxBoundDescriptorSets{};
  static MeshCapabilities query(VkPhysicalDevice);
  // Empty means the fixed 128-vertex/128-triangle surface variant fits. These
  // conservative storage bounds include the coverage variant, not just IDs.
  std::string_view unavailable(uint32_t lanes = 32,
                               bool primitiveCoverage = false) const;
};

struct MeshCommands {
  PFN_vkCmdDrawMeshTasksEXT draw{};
  PFN_vkCmdDrawMeshTasksIndirectEXT indirect{};
  PFN_vkCmdDrawMeshTasksIndirectCountEXT indirectCount{};
  // Call only after enabling meshShader and VK_EXT_mesh_shader on this device.
  // Using indirectCount also requires the device's drawIndirectCount feature.
  static MeshCommands load(VkDevice);
};
} // namespace ovr::detail
