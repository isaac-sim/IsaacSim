// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "renderer_state.h"
#include "geometry/coverage/scene.h"
#include "geometry/regional_scene.h"

namespace ovr {
void VulkanBackend::Impl::resetCoverage() {
  // Geometry replacement/destruction already retired every queue user.
  for(auto& s:slots)s.coverage=nullptr;
  for(auto& scene:coverageScenes)scene.reset();
  coverageGeometry.reset();coverageSources.reset();
  coverageTextures.reset();coverageImages.clear();coverageUnavailable={};
}
void VulkanBackend::Impl::retireCoverage(unsigned slot) {
  for(auto& scene:coverageScenes)if(scene)scene->retire(slot);
  slots[slot].coverage=nullptr;
}
bool VulkanBackend::Impl::prepareCoverage(unsigned slot,std::span<const Draw> draws,InstanceView instances,
    const std::shared_ptr<MaterialSnapshot>& material,bool linear) {
  const bool common=material && material->common;
  if(!coverageRequested || (material && !common) || coverageUnavailable[common] ||
      !textureResources || !coverageSources || instances.empty() || instances.size()>(1u<<20))return false;
  auto& scene=coverageScenes[common];
  if(!scene)try {
    detail::AllocateGeometry allocate=[this](VkDeviceSize bytes,VkBufferUsageFlags usage,bool mapped) {
      auto owned=std::shared_ptr<Buffer>(new Buffer,[this](Buffer* b){destroy(*b);delete b;});
      try {buffer(*owned,bytes,usage,mapped);}catch(const VulkanError& e) {
        if(e.result==VK_ERROR_OUT_OF_HOST_MEMORY || e.result==VK_ERROR_OUT_OF_DEVICE_MEMORY)return detail::GeometryAllocation{};
        throw;
      }
      return detail::GeometryAllocation{owned,{owned->handle,0,bytes},owned->mapped};
    };
    if(!coverageGeometry) {
      coverageGeometry=std::make_shared<detail::CoverageGeometryResidency>(physical,allocate,detail::CoverageGeometryResidency::Limits{});
      coverageGeometry->reset(coverageSources);
    }
    scene=std::make_unique<detail::CoverageScene>(physical,device,pipelineCache?pipelineCache->handle():VK_NULL_HANDLE,
      textureLayout,lightingLayout,splitVertices,common,allocate,
      [this](const VkImageCreateInfo& info) {
        auto owned=std::shared_ptr<Image>(new Image,[this](Image* i){destroy(*i);delete i;});
        try {image(*owned,info.format,info.usage,info.format==VK_FORMAT_D32_SFLOAT?VK_IMAGE_ASPECT_DEPTH_BIT:VK_IMAGE_ASPECT_COLOR_BIT,
                   info.extent.width,info.extent.height,info.mipLevels,info.samples,info.arrayLayers,info.flags);}
        catch(const VulkanError& e) {
          if(e.result==VK_ERROR_OUT_OF_HOST_MEMORY || e.result==VK_ERROR_OUT_OF_DEVICE_MEMORY)return detail::GeometryImageAllocation{};
          throw;
        }
        return detail::GeometryImageAllocation{owned,owned->handle,owned->view,owned->allocationBytes};
      },coverageGeometry,profileCull || profileRegional);
    if(pipelineCache)pipelineCache->markDirty();
  } catch(const detail::ComputeProgram::Unavailable&) {coverageUnavailable[common]=true;return false;}
    catch(const std::bad_alloc&) {return false;}
  const auto textures=material?material->textures:textureResources;
  if(coverageTextures!=textures) {
    coverageImages.clear();coverageImages.reserve(textures->images.size());
    for(const auto& image:textures->images)coverageImages.push_back(image);
    coverageTextures=textures;
  }
  auto& s=slots[slot];
  detail::CoverageScene::Input input;
  input.plan={1,indexCount,common?detail::CoverageSourcePlan::MaterialModel::Common:detail::CoverageSourcePlan::MaterialModel::Legacy,
    material?material->dependencies:nullptr,coverageImages,textures,drawPlanState.identity()};
  input.sourceOwner=material?std::shared_ptr<const void>(material):std::shared_ptr<const void>(textures);
  input.instances={s.instances.handle,0,instances.size()*sizeof(Instance)};
  input.materials=common?material->set:textureSet;
  input.geometry={vertices.handle,indices.handle,0,splitVertices?vertexCount*24:0,0};
  input.transparent=transparentCandidates;input.width=width;input.height=height;
  input.linearColor=linear;
  input.lights={s.lights.handle,0,std::max(size_t(1),lights.records.size())*sizeof(detail::LightRecord)};
  input.lightCount=uint32_t(lights.records.size());input.rectangleCount=lights.rectangles;
  input.lighting={s.lighting.handle,0,sizeof(FrameLighting)};
  input.clusters={s.clusterParams.handle,0,sizeof(detail::ClusterParams)};
  input.cells=uint32_t(s.clusterCapacity);input.lightIndices=uint32_t(s.clusterEntries);
  input.clusterCounts={s.clusterCounts.handle,0,(VkDeviceSize(input.cells)*8+(input.cells+255)/256+3)*4};
  input.clusterIndices={s.clusterIndices.handle,0,VkDeviceSize(input.lightIndices)*4};
  input.sourceColor={hdrSceneColor->image(slot),{depthSampler,hdrSceneColor->view(slot),VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
    width,height,VK_FORMAT_R16G16B16A16_SFLOAT};
  input.sourceDepth={s.depth.handle,{depthSampler,s.depth.view,VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},width,height,VK_FORMAT_D32_SFLOAT};
  if(s.regionalActive) {
    input.regionalIdentity=regionalScene->identity();input.regionalMap=regionalScene->conditions();
    input.regionalCandidates=regionalScene->admissionCandidates(slot);
    input.regionalScratch=regionalScene->admissionScratch(slot);
    input.regionalCount=uint32_t(regionalScene->sourceCount());
    input.regionalFlagsFirst=detail::RegionalAdmission::HeaderWords;
    input.regionalControl=regionalScene->selectionControl(slot);
    input.regionalRequests=regionalScene->requestCapacity(slot);
    input.regionalRequestSourcesFirst=regionalScene->admissionLayout(slot).requestSourcesFirst;
  }
  if(!scene->prepare(slot,draws,instances,input))return false;
  s.coverage=scene.get();
  if(s.regionalActive)regionalScene->overrideAdmissionCandidates(slot,scene->candidates(slot));
  return true;
}
} // namespace ovr
