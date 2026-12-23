// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "source_plan.h"
#include "residency.h"
#include "geometry_residency.h"
#include "composition.h"
#include "source_mask.h"

namespace ovr::detail {
// Normal-frame ownership for the experimental diffuse representation. One
// material family and immutable geometry namespace per owner. The renderer
// retires slots before preparation and drains geometry users before reset.
class CoverageScene {
public:
  struct Input {
    CoverageSourcePlan::Input plan;
    std::shared_ptr<const void> sourceOwner;
    VkDescriptorBufferInfo instances{};
    VkDescriptorSet materials{};
    VkDescriptorBufferInfo lights{};
    uint32_t lightCount{},rectangleCount{};
    VkDescriptorBufferInfo lighting{},clusters{},clusterCounts{},clusterIndices{};
    uint32_t cells{},lightIndices{};
    CoverageComposition::Image sourceColor{},sourceDepth{};
    CoverageCapture::Geometry geometry{};
    std::shared_ptr<const void> regionalIdentity;
    std::span<const uint32_t> regionalMap;
    VkDescriptorBufferInfo regionalCandidates{}, regionalScratch{};
    uint32_t regionalCount{}, regionalFlagsFirst{};
    VkDescriptorBufferInfo regionalControl{};
    uint32_t regionalRequests{}, regionalRequestSourcesFirst{};
    // Retained local bounds only. plan.drawsOwner also identifies this span.
    std::span<const Draw> transparent;
    uint32_t width{},height{};
    bool linearColor{};
  };
  CoverageScene(VkPhysicalDevice,VkDevice,VkPipelineCache,VkDescriptorSetLayout materials,
                VkDescriptorSetLayout lighting,bool split,bool common,
                AllocateGeometry,AllocateGeometryImage,std::shared_ptr<CoverageGeometryResidency>,bool profile=false);
  ~CoverageScene();
  bool prepare(unsigned,std::span<const Draw>,InstanceView,const Input&);
  static constexpr uint32_t queryCount=13;
  // Optional timestamps include preparation and separate diagnostic overhead.
  void record(VkCommandBuffer,unsigned,const CoverageViewRequests::Camera&,
              VkQueryPool=VK_NULL_HANDLE,uint32_t queryBase=0);
  void recordFlags(VkCommandBuffer,unsigned,bool retainedSeed=false) const;
  void recordSelectionMask(VkCommandBuffer,unsigned) const;
  bool decisionsReused(unsigned) const;
  void draw(VkCommandBuffer,unsigned,VkDescriptorSet,std::span<const float,16>) const;
  // After source drawing and source-image transitions. Output remains sampled;
  // the caller retains the ordinary depth image in its expected attachment state.
  void compose(VkCommandBuffer,unsigned,VkDescriptorSet,VkImageView output);
  VkImage linearImage(unsigned) const;
  void submitted(unsigned,uint64_t serial=0);
  // abort only after discarding the unsubmitted command buffer; retire only
  // after the ordinary slot fence. Neither operation waits internally.
  void abort(unsigned);
  void retire(unsigned);
  std::span<const uint32_t> conditions(unsigned) const;
  std::shared_ptr<const void> conditionIdentity(unsigned) const;
  VkDescriptorBufferInfo flags(unsigned) const;
  VkDescriptorBufferInfo candidates(unsigned) const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
