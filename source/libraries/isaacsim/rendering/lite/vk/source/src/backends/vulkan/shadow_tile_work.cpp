// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "shadow_tile_work.h"
#include "shadow_tile_sat_comp.h"
#include "shadow_tile_classify_comp.h"
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Shadow tile work Vulkan error " +
                             std::to_string(result));
}
} // namespace
ShadowTileWork::ShadowTileWork(VkDevice device, VkPipelineLayout layout,
                               bool boundedVisibility)
    : device_(device) {
  if (!device || !layout)
    throw std::invalid_argument("Invalid shadow tile work layout inputs");
  VkShaderModule module{};
  try {
    const auto create = [&](const uint32_t *code, size_t bytes,
                            VkPipeline &result,
                            const VkSpecializationInfo *specialization = nullptr) {
      VkShaderModuleCreateInfo shader{
          VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      shader.codeSize = bytes;
      shader.pCode = code;
      check(vkCreateShaderModule(device_, &shader, nullptr, &module));
      VkComputePipelineCreateInfo pipeline{
          VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      pipeline.layout = layout;
      pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      pipeline.stage.module = module;
      pipeline.stage.pName = "main";
      pipeline.stage.pSpecializationInfo = specialization;
      check(vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &pipeline,
                                     nullptr, &result));
      vkDestroyShaderModule(device_, module, nullptr);
      module = {};
    };
    create(shadow_tile_sat_comp_spv, sizeof(shadow_tile_sat_comp_spv),
           satPipeline_);
    const VkBool32 bounded = boundedVisibility ? VK_TRUE : VK_FALSE;
    const VkSpecializationMapEntry entry{7, 0, sizeof(bounded)};
    const VkSpecializationInfo specialization{1, &entry, sizeof(bounded),
                                               &bounded};
    create(shadow_tile_classify_comp_spv, sizeof(shadow_tile_classify_comp_spv),
           classifyPipeline_, &specialization);
  } catch (...) {
    if (module)
      vkDestroyShaderModule(device_, module, nullptr);
    destroy();
    throw;
  }
}
void ShadowTileWork::destroy() {
  if (classifyPipeline_)
    vkDestroyPipeline(device_, classifyPipeline_, nullptr);
  if (satPipeline_)
    vkDestroyPipeline(device_, satPipeline_, nullptr);
  classifyPipeline_ = {};
  satPipeline_ = {};
}
ShadowTileWork::~ShadowTileWork() { destroy(); }
} // namespace ovr::detail
