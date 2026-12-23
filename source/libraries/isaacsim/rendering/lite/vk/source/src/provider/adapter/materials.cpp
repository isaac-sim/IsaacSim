// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

#include <algorithm>
#include <cmath>

auto ovgl_renderer::applyMaterial(ovr::Instance &instance, int mesh) const -> void {
    const int materialIndex=scene.meshes[mesh].material_index;
    if(!diffuseProvisionalMaterials.empty() && diffuseProvisionalMaterials.at(materialIndex)) {
      const auto transform=instance.transform;
      instance=ovr::Instance{};
      instance.transform=transform;
      instance.tint={.62f,.62f,.62f,1};
      for(int c=0;c<3;++c)
        instance.sortCenter[c]=.5f*scene.meshes[mesh].local_bounds_min[c]+
                               .5f*scene.meshes[mesh].local_bounds_max[c];
      return;
    }
    const auto &material = materials.at(materialIndex);
    const bool mdl=mdlMaterials.at(materialIndex);
    float specularWeight=mdl ? material.specular_color[0] : .5f;
    if (!mdl && !material.use_specular_workflow) {
      // Preview Surface and the supported MaterialX metalness terminals author
      // dielectric IOR. Translate it once when building the retained instance;
      // the shared shader consumes F0 = .08 * specularWeight. Keep the MDL
      // distiller's already translated weight and the separate specular workflow.
      const double ior=material.ior;
      if (!std::isfinite(ior) || ior<=0)
        throw std::invalid_argument("Material IOR must be finite and positive");
      const double reflectance=(ior-1)/(ior+1);
      specularWeight=float(reflectance*reflectance/.08);
    }
    instance.pbr={specularWeight, material.clearcoat, material.clearcoat_roughness,
                  material.tex_indices[7]>=0 ? float(textureRemap.at(material.tex_indices[7])) : -1.f};
    // z: 1 lit, 2 lit with MDL's layering (the Vulkan colour shader's grazing reflectance; others
    // test z < .5).
    instance.surface = {material.roughness, material.metallic, mdl ? 2.f : 1.f,
                        material.normal_scale};
    if (material.tex_indices[1] >= 0) {
      instance.normalTexture = normalRemap.at(material.tex_indices[1]);
      instance.normalMipVariance =
          normalVariance.at(material.tex_indices[1]) ? 1.f : 0.f;
    }
    if (material.tex_indices[0] >= 0)
      instance.baseTexture = textureRemap.at(material.tex_indices[0]);
    if (material.tex_indices[2] >= 0)
      instance.roughnessTexture = textureRemap.at(material.tex_indices[2]);
    if (material.tex_indices[3] >= 0)
      instance.metallicTexture = textureRemap.at(material.tex_indices[3]);
    if (material.tex_indices[4] >= 0)
      instance.emissiveTexture = textureRemap.at(material.tex_indices[4]);
    instance.occlusion = material.occlusion;
    instance.opacity = material.opacity;
    // Raster Lite has no refraction: a transmissive material (OmniGlass) blends as the coverage it
    // does not transmit, so a clear pane shows what lies behind it (and, being translucent, writes
    // no camera depth) instead of an opaque grey surface. MDL programs own their opacity.
    if (!mdl && material.transmission_weight > 0)
        instance.opacity *= 1 - std::clamp(material.transmission_weight, 0.f, 1.f);
    instance.opacityThreshold = material.opacity_threshold;
    instance.opacityChannel = material.opacity_texture_channel;
    instance.tint[3] = material.base_color[3];
    if(material.tex_indices[0]>=0 || !material.use_vertex_color)
      std::copy_n(material.base_color,3,instance.tint.begin());
    if (material.tex_indices[6] >= 0)
      instance.opacityTexture = textureRemap.at(material.tex_indices[6]);
    for (int c = 0; c < 3; ++c)
      instance.sortCenter[c] = .5f * scene.meshes[mesh].local_bounds_min[c] +
                               .5f * scene.meshes[mesh].local_bounds_max[c];
    if (material.tex_indices[5] >= 0)
      instance.occlusionTexture = textureRemap.at(material.tex_indices[5]);
    instance.textureParams = {
        float(material.roughness_texture_channel),
        float(material.metallic_texture_channel),
        material.roughness_tex_scale != 0 ? material.roughness_tex_scale : 1,
        material.roughness_tex_bias};
    // A metallic map blended with its constant (OmniPBR metallic_texture_influence): the channel
    // carries the scale in thousandths above 4 (ovr::detail::metallicTextureChannel) and surface.y,
    // unused beside a map, the bias.
    if (instance.metallicTexture >= 0 && material.metallic_tex_scale > 0 &&
        material.metallic_tex_scale < 1) {
        instance.textureParams[1] += 4 * std::round(material.metallic_tex_scale * 1000);
        instance.surface[1] = material.metallic_tex_bias;
    }
    float emissionSquared = 0;
    for (int c = 0; c < 3; ++c)
      emissionSquared += material.emissive_color[c] * material.emissive_color[c];
    // GL uses the texture directly when the unscaled constant is near zero.
    const bool textureOnly =
        !mdl && instance.emissiveTexture >= 0 && emissionSquared < .001f;
    for (int c = 0; c < 3; ++c)
      instance.emission[c] =
          (textureOnly ? 1.f : material.emissive_color[c]) *
          material.emissive_color[3];
    const bool flipU = material.mdl_uv_transform[0] < 0;
    // Source normal maps use the authored UV tangent frame. Undo the upload's
    // unconditional V reversal as well as material-coordinate reflections.
    // Baked MDL pixels already reverse normal Y and retain their existing path.
    const bool flipV =
        (material.mdl_uv_transform[1] < 0) == (material.v_flip != 0);
    // Above the reflection bits: the material's texture wrap modes (GpuMaterialParams::uv_wrap),
    // which backends that sample per instance apply (WebGPU mesh.frag).
    instance.emission[3] =
        mdl ? 0.f : float(int(flipU) + 2 * int(flipV) + 4 * (material.uv_wrap & 15));
#ifdef OVR_BUILD_MDL
    if (directMaterialScene && directMaterialScene->hasProgram(uint32_t(materialIndex))) {
      // The retained program owns color and opacity. Instance fields still
      // carry the independently authored cutout threshold.
      instance.tint={1,1,1,1};
      instance.opacity=1;
      instance.baseTexture=instance.opacityTexture=-1;
    }
#endif
  }

auto ovgl_renderer::replaceMaterial(ovr::Instance &instance, int mesh) const -> void {
    // A late material can omit textures present in the provisional material.
    // Build every material field from its defaults while retaining the live
    // transform; applyMaterial only writes slots that the material uses.
    const auto transform=instance.transform;
    instance=ovr::Instance{};
    instance.transform=transform;
    applyMaterial(instance,mesh);
  }

#ifdef OVR_BUILD_MDL
auto ovgl_renderer::publishMaterialRecords() -> void {
    if (!directMaterialScene) return;
    std::vector<uint32_t> indices;
    indices.reserve(instanceMeshes.size());
    for (auto mesh:instanceMeshes)
      indices.push_back(uint32_t(scene.meshes[mesh].material_index));
    if (indices.empty()) indices.push_back(0); // Backend's implicit identity instance.
    if (indices==publishedMaterialIndices) return;
    const auto records=directMaterialScene->instances(indices);
    const auto &batch=directMaterialScene->batch();
    auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
    if (!backend) throw std::runtime_error("Material program backend unavailable");
    const ovr::detail::MaterialRecordInput input{std::as_bytes(std::span(batch.arguments)),
        std::as_bytes(std::span(batch.resources)),records.argumentWords,
        records.shaderClasses,records.blending,records.uvTransforms,records.needsCoverage};
    if(directMaterialScene->commonRecords()) backend->setCommonMaterialRecords(input);
    else backend->setMaterialRecords(input);
    publishedMaterialIndices=std::move(indices);
  }
#endif

#ifdef OVR_BUILD_MDL
auto ovgl_renderer::wantsDiffusePrograms() const -> bool {
    if(renderEffects.shading!=ovr::ShadingMode::Diffuse &&
       renderEffects.shading!=ovr::ShadingMode::FlatDiffuse)return false;
    const auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
    return backend && backend->wantsDeferredDiffusePrograms();
  }
auto ovgl_renderer::wantsAoPrograms() const -> bool {
    // Match applyRenderEffects: minimal/direct-only profiles do not evaluate AO
    // even when the user's retained AO toggle is enabled.
    return ovr::detail::usesEnvironmentLighting(renderEffects) && effectiveAoEnabled() &&
           aoSettings[0]>0 && aoSettings[3]>0;
  }
#endif

#ifdef OVR_BUILD_MDL
auto ovgl_renderer::ensureMaterialPrograms(bool selection, bool depth) -> void {
    if(!directMaterialScene || directMaterialScene->commonRecords())return;
    auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
    if (!backend) throw std::runtime_error("Material program backend unavailable");
    depth |= backend->wantsCameraDepthPrograms() && wantsDiffusePrograms();
    const bool prepareDiffuse=!directDiffuseProgram && wantsDiffusePrograms();
    const bool prepareAo=!directAoProgram && wantsAoPrograms();
    if((!selection || directSelectionProgram) && (!depth || directDepthProgram) &&
       !prepareDiffuse && !prepareAo)return;
    if (directLitMaterials) {
      if ((selection && !directSelectionProgram) || (depth && !directDepthProgram) || prepareDiffuse)
        throw std::logic_error("Raster Lit authoring and depth programs were not prepared");
      auto compiled=materialPrograms.rasterLit(directMaterialScene->rasterDispatchSource(),
          directLitShadows, backend->wantsMultisampleSurfacePrograms(), true);
      backend->prepareRasterLitForwardProgram(
          uint32_t(directMaterialScene->batch().shaderClasses.size()),compiled->view());
      directLitCompiled=std::move(compiled);
      directAoProgram=!directLitCompiled->aoFragment.empty();
      publishedMaterialIndices.clear();
      publishMaterialRecords();
      return;
    }
    const bool nextSelection=directSelectionProgram||selection;
    const bool nextDepth=directDepthProgram||depth;
    const auto compiled=materialPrograms.forward(
        directMaterialScene->batch().shaderClasses,nextSelection,nextDepth,{},
        directDiffuseProgram || prepareDiffuse, directAoProgram || prepareAo);
    backend->prepareMaterialPrograms(compiled->views());
    directDiffuseProgram=!compiled->diffusePrepareFragments.empty();
    publishedMaterialIndices.clear();
    publishMaterialRecords();
    directSelectionProgram=!compiled->selectionFragments.empty();
    directDepthProgram=!compiled->depthFragments.empty();
    directAoProgram=!compiled->aoFragments.empty();
  }
#endif

#ifdef OVR_BUILD_MDL
auto ovgl_renderer::ensureLitShadowPrograms() -> void {
    if (!directLitMaterials || directLitShadows) return;
    const bool profile=std::getenv("OVR_PROFILE_SHADOW_TRANSITION")!=nullptr;
    const auto started=std::chrono::steady_clock::now();
    if (directMaterialScene) {
      if(!directLitCompiled)
        throw std::logic_error("Raster Lit program modules were not retained");
      auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
      if (!backend) throw std::runtime_error("Material program backend unavailable");
      auto compiled=materialPrograms.rasterLit(directMaterialScene->rasterDispatchSource(),true,
                                              backend->wantsMultisampleSurfacePrograms(),
                                              directAoProgram || wantsAoPrograms());
      const auto compiledAt=std::chrono::steady_clock::now();
      backend->prepareRasterLitForwardProgram(
          uint32_t(directMaterialScene->batch().shaderClasses.size()),compiled->view());
      directLitCompiled=std::move(compiled);
      directAoProgram=!directLitCompiled->aoFragment.empty();
      const auto preparedAt=std::chrono::steady_clock::now();
      publishedMaterialIndices.clear();
      publishMaterialRecords();
      if(profile) std::fprintf(stderr,
          "OVR shadow-material-upgrade compile=%.3f pipeline=%.3f records=%.3f ms\n",
          std::chrono::duration<double,std::milli>(compiledAt-started).count(),
          std::chrono::duration<double,std::milli>(preparedAt-compiledAt).count(),
          std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-preparedAt).count());
    }
    // The shadow-capable program also serves subsequent shadow-off frames.
    directLitShadows=true;
  }
#endif

#ifdef OVR_BUILD_MDL
auto ovgl_renderer::preloadBackgroundImages() -> bool {
    if(backgroundStagedCount>=backgroundStagedViews.size()) return true;
    const bool profile=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
    const auto now=[&] { return profile ? std::chrono::steady_clock::now() :
        std::chrono::steady_clock::time_point{}; };
    constexpr size_t maxStageBytes=8u*1024u*1024u, maxStageImages=16;
    // A byte cap alone ties preparation latency to viewport FPS. Keep each
    // transfer bounded, but allow several cheap batches in one short slice.
    // Always yield after staging, even the final batch: publication retains
    // its existing next-frame handoff and backend upload synchronization.
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(2);
    do {
      const auto started=now();
      const size_t begin=backgroundStagedCount;
      size_t end=begin,bytes=0;
      while(end<backgroundStagedViews.size() && end-begin<maxStageImages) {
        const auto& view=backgroundStagedViews[end];
        const size_t size=view.rgba.size()+view.mips.size();
        if(end>begin && (bytes>=maxStageBytes || size>maxStageBytes-bytes)) break;
        bytes+=size;
        ++end;
      }
      auto staged=residentTextures;
      staged.insert(staged.end(),backgroundStagedViews.begin()+begin,
                    backgroundStagedViews.begin()+end);
      auto stagedIdentities = residentIdentities;
      stagedIdentities.resize(staged.size());
      const auto reuse =
          textureReuseSources(staged, stagedIdentities, residentTextures, residentIdentities);
      const auto prepared=now();
      uploadChangedTextures(*gpu,staged,reuse,
          ovr::detail::TextureCoverageChange::Unreferenced);
      const auto uploaded=now();
      residentTextures=std::move(staged);
      residentIdentities = std::move(stagedIdentities);
      backgroundStagedCount=end;
      if(profile)
        std::fprintf(stderr,"OVR background MDL staged=%zu/%zu bytes=%zu prepare=%.3f upload-call=%.3f total=%.3f ms\n",
                     end,backgroundStagedViews.size(),bytes,
                     std::chrono::duration<double,std::milli>(prepared-started).count(),
                     std::chrono::duration<double,std::milli>(uploaded-prepared).count(),
                     std::chrono::duration<double,std::milli>(now()-started).count());
    } while(backgroundStagedCount<backgroundStagedViews.size() &&
            std::chrono::steady_clock::now()<deadline);
    return false;
  }
#endif

#ifdef OVR_BUILD_MDL
auto ovgl_renderer::publishBackgroundDiffuse() -> void {
    auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
    if(!backend) throw std::runtime_error("Deferred material program backend unavailable");
    if(!backgroundDiffuseReady) {
      backgroundDiffuseReady=backgroundPreparer->takeDiffuse(assetGeneration);
      if(!backgroundDiffuseReady) return;
      if(!backgroundDiffuseReady->error.empty()) {
        std::fprintf(stderr,"OVR deferred diffuse approximation reason=%s\n",
                     backgroundDiffuseReady->error.c_str());
        backgroundPreparationActive=false;
        backgroundPreparationPending=0;
        backgroundDiffuseReady.reset();
        return;
      }
      if(!materialSession) materialSession=backgroundPreparer->session();
      backgroundStagedViews.clear();
      for(const auto& texture:backgroundDiffuseReady->tiledTextures)
        backgroundStagedViews.push_back(texture.view());
      const auto programTextures=backgroundDiffuseReady->scene->textures();
      backgroundStagedViews.insert(backgroundStagedViews.end(),programTextures.begin(),programTextures.end());
      for(const auto& texture:backgroundDiffuseReady->fallbackTextures)
        backgroundStagedViews.push_back(texture.view());
      if (!backgroundDiffuseReady->scene->commonRecords())
        backend->beginMaterialProgramPreparation(backgroundDiffuseReady->programs.views(),
            backgroundDiffuseReady->blendingClasses);
    }
    if(!preloadBackgroundImages()) return;
    const bool common=backgroundDiffuseReady->scene->commonRecords();
    if(!common && !backend->materialProgramPreparationReady()) return;
    const auto started=std::chrono::steady_clock::now();
    if(!common && !backend->publishPreparedMaterialPrograms()) return;
    auto ready=std::move(backgroundDiffuseReady);
    directMaterialScene=std::move(ready->scene);
    const size_t base=residentTextures.size()-backgroundStagedCount;
    for(const auto& texture:ready->tiledTextures)
      residentPixels.emplace_back(texture.image,&texture.image->pixels);
    for(size_t i=0;i<ready->fallbackTextures.size();++i) {
      const auto& texture=ready->fallbackTextures[i];
      textureRemap.at(texture.sourceIndex)=int32_t(base+ready->programImageCount+i);
      residentPixels.emplace_back(texture.image,&texture.image->pixels);
    }
    // Unsupported programs use exactly the authored material retained during
    // collection; successful programs own color and opacity, including the
    // independently authored binary cutoff rather than a fallback heuristic.
    std::fill(mdlMaterials.begin(),mdlMaterials.end(),false);
    std::fill(diffuseProvisionalMaterials.begin(),diffuseProvisionalMaterials.end(),false);
    for(const auto& [slot,cutoff]:ready->programmedSlots) {
      mdlMaterials.at(slot)=true;
      materials.at(slot).opacity_threshold=cutoff;
    }
    for(size_t i=0;i<instances.size();++i)
      instances.edit(i, [&](ovr::Instance &record) { replaceMaterial(record,int(instanceMeshes.at(i))); });
    if(directAssetGeneration==assetGeneration &&
       directInstances.gpu.size()==size_t(scene.nmeshes))
      for(size_t mesh=0;mesh<directInstances.gpu.size();++mesh)
        replaceMaterial(directInstances.gpu[mesh],int(mesh));
    publishedMaterialIndices.clear();
    publishMaterialRecords();
    directSelectionProgram=directDepthProgram=true;
    directDiffuseProgram=!ready->programs.diffusePrepareFragments.empty();
    directAoProgram=!ready->programs.aoFragments.empty();
    backgroundPreparationActive=false;
    backgroundPreparationPending=0;
    backgroundStagedViews.clear();
    backgroundStagedCount=0;
    if(std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,"OVR deferred diffuse published=%zu total=%.3f ms\n",
          ready->programmedSlots.size(),std::chrono::duration<double,std::milli>(
              std::chrono::steady_clock::now()-started).count());
    if(std::getenv("OVR_PROFILE_LOAD")) profileResidentMemory("deferred-diffuse-published");
  }
#endif

#ifdef OVR_BUILD_MDL
auto ovgl_renderer::publishBackgroundMaterials() -> void {
    if(!backgroundPreparationActive || !backgroundPreparer) return;
    if(backgroundDiffuseMode) {publishBackgroundDiffuse();return;}
    if(!backgroundReady.complete) {
      backgroundReady=backgroundPreparer->take(assetGeneration);
      if(!backgroundReady.complete) return;
      if(!backgroundReady.error.empty()) {
        std::fprintf(stderr,"OVR background material approximation reason=%s\n",
                     backgroundReady.error.c_str());
        backgroundPreparationActive=false;
        backgroundPreparationPending=0;
        backgroundReady={};
        return;
      }
      if(!materialSession) materialSession=backgroundPreparer->session();
      if(backgroundReady.scene) backgroundStagedViews=backgroundReady.scene->textures();
      for(const auto &[slot,cutoff]:backgroundReady.programmedSlots)
        backgroundNeedsBlend|=cutoff<=0 && backgroundReady.scene->blends(slot);
      const char* normalSetting=std::getenv("OVR_NORMAL_MIP_VARIANCE");
      const bool filterNormals=!normalSetting || std::strcmp(normalSetting,"0")!=0;
      std::unordered_set<std::string> unique;
      for(const auto& completion:backgroundReady.materials) {
        if(completion.generation!=assetGeneration) continue;
        for(const auto& texture:completion.fallbackTextures)
          if(unique.insert("fallback:"+std::to_string(texture.sourceIndex)+":"+
                           std::to_string(texture.normal)).second)
            backgroundStagedViews.push_back(texture.view());
        if(!completion.material) continue;
        auto params=completion.material->params;
        params.opacity_threshold=completion.opacityThreshold;
        backgroundNeedsBlend |= params.opacity_threshold<=0 &&
            (params.opacity<.999f || params.base_color[3]<.999f ||
             params.tex_indices[6]>=0);
        for(int role=0;role<8;++role) {
          const int local=completion.material->params.tex_indices[role];
          if(local<0) continue;
          const auto& texture=*completion.material->textures.at(size_t(local));
          const bool normal=role==1 && filterNormals &&
              (texture.width>1 || texture.height>1);
          if(!unique.insert((normal ? "normal:" : "regular:")+texture.key).second)
            continue;
          if(normal) {
            if(!completion.normalPyramid)
              throw std::logic_error("Background MDL normal pyramid was not prepared");
            backgroundStagedViews.push_back(completion.normalPyramid->view());
          } else
            backgroundStagedViews.push_back({texture.width,texture.height,
                std::span<const uint8_t>(*texture.pixels),false,{},
                ovr::TextureFormat::Rgba16Float});
        }
      }
      if(std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr,"OVR background material readiness blend=%u common=%zu\n",
                     unsigned(backgroundNeedsBlend),backgroundReady.programmedSlots.size());
    }
    // Keep append-only indices across staging and publication, including the
    // environment. Common resource records already name these stable images.
    if(!preloadBackgroundImages()) return;
    const auto& ready=backgroundReady.materials;
    // HDR backends shade prepared materials through provisional color programs
    // while complete lighting shaders compile. Other backends retain the
    // publication wait so newly blended surfaces cannot cause a frame hitch.
    if(backgroundNeedsBlend) {
      const auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
      if(backend &&
         (renderEffects.shading!=ovr::ShadingMode::Lit ||
          !backend->supportsProvisionalMaterialShading()) &&
         !backend->deferredOpacityPipelineReady()) return;
    }
    if(!materialSession) materialSession=backgroundPreparer->session();
    const auto started=std::chrono::steady_clock::now();

    auto nextMaterials=materials;
    auto nextMdlMaterials=mdlMaterials;
    if(backgroundStagedCount>residentTextures.size())
      throw std::logic_error("Background MDL staged table is incomplete");
    auto nextTextures=residentTextures;
    auto nextPixels=residentPixels;
    auto nextNormals=residentNormals;
    auto nextTextureRemap=textureRemap;
    auto nextNormalRemap=normalRemap;
    auto nextNormalVariance=normalVariance;
    auto nextTextureSlots=backgroundTextureSlots;
    const auto residentImageIndex=[&](const ovr::Texture &view) {
      const auto first=nextTextures.begin()+(nextTextures.size()-backgroundStagedCount);
      const auto found = std::find_if(first, nextTextures.end(), [&](const auto &texture) {
          return sameTexture(view, {}, texture, {});
      });
      if(found==nextTextures.end())
        throw std::logic_error("Background material image was not staged");
      const auto index=std::distance(nextTextures.begin(),found);
      if(index>=INT32_MAX)
        throw std::overflow_error("Background texture table exceeds index range");
      return int32_t(index);
    };
    const char* normalSetting=std::getenv("OVR_NORMAL_MIP_VARIANCE");
    const bool filterNormals=!normalSetting || std::strcmp(normalSetting,"0")!=0;
    std::unordered_set<uint32_t> changedSlots;
    size_t failed=0, newTextures=0;
    double gpuUploadMs=0;
    // Depth capture, shadow maps and receiver coverage use only alpha inputs.
    // Restrict this fast path to materials that are unconditionally opaque on
    // both sides of publication. A new opacity texture or changed cutout
    // threshold instead needs the per-instance coverage invalidation path.
    const auto fullyOpaque=[](const GpuMaterialParams& material) {
      return material.opacity==1.f && material.base_color[3]==1.f &&
             material.opacity_threshold==0.f && material.tex_indices[6]<0;
    };
    bool preserveCoverage=true;
    std::unordered_set<uint64_t> fallbackImages;

    for(const auto& completion:ready) {
      if(completion.generation!=assetGeneration) continue;
      if(!completion.material) {
        ++failed;
        std::fprintf(stderr,"OVR background MDL approximation shader=%s reason=%s\n",
                     completion.shader.c_str(),completion.error.c_str());
        for(const auto& texture:completion.fallbackTextures) {
          if(!fallbackImages.insert(uint64_t(texture.sourceIndex)*2+texture.normal).second)
            continue;
          const auto view=texture.view();
          const int32_t gpuIndex=residentImageIndex(view);
          std::shared_ptr<const std::vector<uint8_t>> pixels(texture.image,&texture.image->pixels);
          if(texture.normal) {
            nextNormalRemap.at(texture.sourceIndex)=gpuIndex;
            nextNormalVariance.at(texture.sourceIndex)=bool(texture.normalPyramid);
            if(texture.normalPyramid)
              nextNormals.push_back({pixels,ovr::TextureFormat::Rgba8,texture.normalPyramid});
            else nextPixels.push_back(std::move(pixels));
          } else {
            nextTextureRemap.at(texture.sourceIndex)=gpuIndex;
            nextPixels.push_back(std::move(pixels));
          }
          ++newTextures;
        }
        for(uint32_t slot:completion.materialSlots) {
          if(slot>=nextMdlMaterials.size())
            throw std::logic_error("Background MDL fallback slot became stale");
          preserveCoverage &= fullyOpaque(nextMaterials.at(slot));
          nextMdlMaterials[slot]=false;
          changedSlots.insert(slot);
        }
        continue;
      }
      auto params=completion.material->params;
      params.opacity_threshold=completion.opacityThreshold;
      const bool geometryChanged=std::any_of(
          completion.materialSlots.begin(),completion.materialSlots.end(),
          [&](uint32_t slot) {
            if(slot>=nextMaterials.size())
              throw std::logic_error("Background MDL material slot became stale");
            return !compatibleMaterialGeometry(nextMaterials[slot],params);
          });
      if(geometryChanged) {
        ++failed;
        std::fprintf(stderr,
            "OVR background MDL approximation shader=%s reason=material changes vertex inputs after geometry upload\n",
            completion.shader.c_str());
        for(uint32_t slot:completion.materialSlots) {
          nextMdlMaterials[slot]=false;
          changedSlots.insert(slot);
        }
        continue;
      }
      for(int role=0;role<8;++role) {
        int local=params.tex_indices[role];
        if(local<0) continue;
        const auto &texture=*completion.material->textures.at(size_t(local));
        const bool normal=role==1 && filterNormals &&
            (texture.width>1 || texture.height>1);
        const std::string key=(normal ? "normal:" : "regular:")+texture.key;
        auto found=nextTextureSlots.find(key);
        if(found!=nextTextureSlots.end()) {
          params.tex_indices[role]=found->second;
          continue;
        }
        if(nextTextureRemap.size()>=size_t(INT32_MAX))
          throw std::overflow_error("Background MDL texture table exceeds index range");
        const int32_t synthetic=int32_t(nextTextureRemap.size());
        ovr::Texture view{texture.width,texture.height,
                          std::span<const uint8_t>(*texture.pixels),false,{},
                          ovr::TextureFormat::Rgba16Float};
        if(normal) {
          if(!completion.normalPyramid)
            throw std::logic_error("Background MDL normal pyramid was not prepared");
          auto pyramid=completion.normalPyramid;
          view=pyramid->view();
          nextNormals.push_back({texture.pixels,view.format,std::move(pyramid)});
        } else {
          nextPixels.push_back(texture.pixels);
        }
        const int32_t gpuIndex=residentImageIndex(view);
        nextTextureRemap.push_back(gpuIndex);
        nextNormalRemap.push_back(gpuIndex);
        nextNormalVariance.push_back(normal);
        nextTextureSlots.emplace(key,synthetic);
        params.tex_indices[role]=synthetic;
        ++newTextures;
      }
      for(uint32_t slot:completion.materialSlots) {
        preserveCoverage &= fullyOpaque(nextMaterials[slot]) && fullyOpaque(params);
        nextMaterials[slot]=params;
        changedSlots.insert(slot);
      }
    }
    if(newTextures) {
      const auto uploadStarted=std::chrono::steady_clock::now();
      // No DMA is needed here: every image is already resident at its final
      // index. Refresh descriptor/visibility ownership for changed materials.
      uploadChangedTextures(*gpu, nextTextures,
                            textureReuseSources(nextTextures, residentIdentities, residentTextures,
                                                residentIdentities),
                            preserveCoverage ? ovr::detail::TextureCoverageChange::Unchanged
                                             : ovr::detail::TextureCoverageChange::InstanceTracked);
      gpuUploadMs=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-uploadStarted).count();
      residentTextures=std::move(nextTextures);
      residentPixels=std::move(nextPixels);
      residentNormals=std::move(nextNormals);
      textureRemap=std::move(nextTextureRemap);
      normalRemap=std::move(nextNormalRemap);
      normalVariance=std::move(nextNormalVariance);
      backgroundTextureSlots=std::move(nextTextureSlots);
    }
    const auto uploaded=std::chrono::steady_clock::now();
    materials=std::move(nextMaterials);
    mdlMaterials=std::move(nextMdlMaterials);
    const size_t commonCount=backgroundReady.programmedSlots.size();
    if(backgroundReady.scene) {
      directMaterialScene=std::move(backgroundReady.scene);
      for(const auto &[slot,cutoff]:backgroundReady.programmedSlots) {
        mdlMaterials.at(slot)=true;
        materials.at(slot).opacity_threshold=cutoff;
        changedSlots.insert(slot);
      }
    }
    for(size_t i=0;i<instances.size();++i)
      if(changedSlots.count(uint32_t(scene.meshes[instanceMeshes.at(i)].material_index)))
        instances.edit(i, [&](ovr::Instance &record) { replaceMaterial(record,int(instanceMeshes[i])); });
    // Direct transform publications copy from this retained GPU-side record.
    // Keep its material in step with the ordinary instance array so a later
    // transform edit cannot restore the provisional material.
    if(directAssetGeneration==assetGeneration &&
       directInstances.gpu.size()==size_t(scene.nmeshes))
      for(size_t mesh=0;mesh<directInstances.gpu.size();++mesh)
        if(changedSlots.count(uint32_t(scene.meshes[mesh].material_index)))
          replaceMaterial(directInstances.gpu[mesh],int(mesh));
    if(directMaterialScene && directMaterialScene->commonRecords()) {
      // The provisional all-fallback mapping also pins a texture generation.
      // Refresh it when every attempted common material used the fallback.
      publishedMaterialIndices.clear();
      publishMaterialRecords();
      directSelectionProgram=directDepthProgram=true;
    }
    backgroundPreparationPending=0;
    backgroundPreparationActive=false;
    if(std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,
          "OVR background MDL published=%zu failed=%zu textures=%zu remaining=%zu common=%zu coverage-preserved=%d "
          "prepare-upload=%.3f gpu-upload=%.3f total=%.3f ms\n",
          ready.size()-failed,failed,newTextures,backgroundPreparationPending,commonCount,
          int(preserveCoverage),
          std::chrono::duration<double,std::milli>(uploaded-started).count(),
          gpuUploadMs,
          std::chrono::duration<double,std::milli>(
              std::chrono::steady_clock::now()-started).count());
    if(std::getenv("OVR_PROFILE_LOAD")) profileResidentMemory("background-mdl-published");
    backgroundReady={};
    backgroundNeedsBlend=false;
    backgroundStagedViews.clear();
    backgroundStagedCount=0;
  }
#endif
