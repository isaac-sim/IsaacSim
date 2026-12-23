// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "capture.h"
#include "footprint_work.h"

namespace ovr::detail {
// Fast Diffuse source ranges selected by CoverageFootprintWork. Shares ordinary
// material/lighting descriptors, writes reversed camera depth and linear HDR,
// and supports both authored winding directions within one GPU command stream.
class CoverageSourceRaster {
public:
  enum Binding { Instances, Prototypes, Commands, Control, BindingCount };
  struct Limits {uint32_t instances{},nodes{},sources{},drawsPerBatch{65535};};
  // Device must enable Vulkan 1.1 shaderDrawParameters, Vulkan 1.2
  // drawIndirectCount and core multiDrawIndirect/drawIndirectFirstInstance,
  // as the ordinary GPU camera path does. Single-sample source rendering only.
  // UNDEFINED second color selects display-only; otherwise it receives linear HDR.
  CoverageSourceRaster(VkPhysicalDevice,VkDevice,VkPipelineCache,
      VkDescriptorSetLayout lighting,VkDescriptorSetLayout materials,
      std::array<VkFormat,2> colors,bool splitVertices,bool commonMaterials);
  ~CoverageSourceRaster();
  CoverageSourceRaster(const CoverageSourceRaster&)=delete;
  // Three retired descriptor slots; allocations and source snapshot are owned
  // by the caller until retirement. Instances uses the exact packed-table range.
  // Prototypes and source-node IDs share a material-specific hierarchy namespace.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,
               CoverageCapture::Geometry,Limits);
  // In matching dynamic rendering with viewport/scissor set. All producer work
  // and barriers finish before entry. No CPU count readback or allocation.
  // Camera uses the public forward-depth convention, like CoverageRaster.
  void draw(VkCommandBuffer,unsigned,VkDescriptorSet lighting,VkDescriptorSet materials,
            std::span<const float,16> viewProjection) const;
private:
  void destroy();
  struct Frame {
    std::array<VkDescriptorBufferInfo,BindingCount> buffers{};
    CoverageCapture::Geometry geometry{};Limits limits{};bool ready{};
  };
  VkDevice device_{};VkPhysicalDeviceLimits limits_{};bool split_{};
  VkDescriptorSetLayout descriptors_{};VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};VkPipeline pipeline_{};
  std::array<VkDescriptorSet,3> sets_{};std::array<Frame,3> frames_{};
};
} // namespace ovr::detail
