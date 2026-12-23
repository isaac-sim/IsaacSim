// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "material_worker.h"
#include <ovr/mdl/common.h>
#include <ovr/detail/material_record_layout.h>

#ifdef OVR_BUILD_MDL
namespace ovr::provider::adapter {
auto BackgroundMaterialWorker::current(uint64_t generation) -> bool {
    std::lock_guard lock(mutex_);
    return generation == currentGeneration_;
  }

auto BackgroundMaterialWorker::run(std::stop_token stop) -> void {
#if defined(__linux__)
    // Image decoding and MDL preparation can use many CPU cores. Inherit an
    // idle scheduling policy into their workers so visible frame submission
    // keeps priority while the scene is being refined in the background.
    sched_param priority{};
    const int schedulingStatus=pthread_setschedparam(pthread_self(),SCHED_IDLE,&priority);
    if(std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,"OVR background MDL scheduling-policy=idle status=%d\n",
                   schedulingStatus);
#endif
    while (!stop.stop_requested()) {
      Request request;
      {
        std::unique_lock lock(mutex_);
        ready_.wait(lock, stop, [&] { return pending_.has_value(); });
        if (stop.stop_requested()) return;
        request=std::move(*pending_);
        pending_.reset();
      }
      auto &jobs=request.scene.jobs;
      if(!jobs.empty() && current(request.generation)) {
        const auto started=std::chrono::steady_clock::now();
        const bool profile=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
        auto lastPhase=started;
        const auto phase=[&](const char* name) {
          if(!profile) return;
          const auto now=std::chrono::steady_clock::now();
          std::fprintf(stderr,"OVR background material phase=%s ms=%.3f\n",name,
              std::chrono::duration<double,std::milli>(now-lastPhase).count());
          lastPhase=now;
        };
        std::vector<BackgroundMaterialCompletion> results;
        results.reserve(jobs.size());
        BackgroundMaterialBatch preparedBatch;
        preparedBatch.complete=true;
        bool obsolete=false;
        {
          std::lock_guard sdkLock(ovr::materials::materialPreparationMutex());
          phase("sdk-lock");
          bool begun=false;
          try {
            if(!request.session)
              request.session=ovr::materials::acquireSharedMaterialSystem();
            {
              std::lock_guard lock(mutex_);
              if(request.generation==currentGeneration_)
                retainedSession_=request.session;
            }
            request.session->beginScene();
            begun=true;
            request.session->setSceneUnits(request.scene.sceneUnits);
            request.session->setMinimalShading(request.diffuse);
            phase("session-begin");
            const auto cancelled=[&] {
              return stop.stop_requested() || !current(request.generation);
            };
            std::vector<ovr::mdl::MaterialSource> sources;
            std::vector<size_t> sourceJobs;
            sources.reserve(jobs.size());
            sourceJobs.reserve(jobs.size());
            const auto access=request.scene.captured
                ? std::optional(request.scene.captured->access()) : std::nullopt;
            if(request.scene.captured) {
              // Anchor URL-named modules to the captured scene's local module
              // directories (MaterialSystem::setModuleMirrorHints).
              std::vector<std::string> directories;
              std::unordered_set<std::string> seen;
              for(const auto& [path,attrs]:request.scene.captured->prims) {
                const auto module=attrs.find("info:mdl:sourceAsset");
                if(module==attrs.end()) continue;
                const std::string& asset=module->second.assetValue;
                const size_t slash=asset.find_last_of('/');
                if(asset.empty() || asset[0]!='/' || slash==0 ||
                   asset.find("://")!=std::string::npos) continue;
                auto directory=asset.substr(0,slash);
                if(seen.insert(directory).second) directories.push_back(std::move(directory));
              }
              request.session->setModuleMirrorHints(directories);
            }
            for(size_t i=0;i<jobs.size();++i) {
              if((i & 31u)==0 && cancelled()) {obsolete=true;break;}
              BackgroundMaterialCompletion result;
              result.generation=request.generation;
              result.shader=jobs[i].shader;
              result.materialSlots=std::move(jobs[i].materialSlots);
              result.opacityThreshold=jobs[i].opacityThreshold;
              try {
                if(!jobs[i].source && !access)
                  throw std::logic_error("Background MDL job has no captured inputs");
                auto source=jobs[i].source
                    ? std::move(*jobs[i].source)
                    : ovr::materials::readMaterialSource(
                          *request.session,*access,jobs[i].shader);
                sourceJobs.push_back(results.size());
                sources.push_back(std::move(source));
              }
              catch(const std::exception& error) { result.error=error.what(); }
              results.push_back(std::move(result));
            }
            phase("source-resolution");
            if(!obsolete) {
              ovr::materials::reportMdlSourceProfile();
              if(request.diffuse) {
                auto programs=request.session->prewarmDiffusePrograms(sources,512,cancelled);
                for(size_t i=0;i<programs.size();++i)
                  results[sourceJobs[i]].program=std::move(programs[i]);
                request.session->finishPendingImageCopies();
              } else {
                if(request.commonRecords) {
                  const auto programs=request.session->prewarmRasterPrograms(sources,512,cancelled);
                  request.session->finishPendingImageCopies();
                  std::unordered_map<const ovr::mdl::RasterProgram *,
                      std::shared_ptr<const ovr::mdl::ProgramBindings>> packets;
                  for(size_t i=0;i<programs.size() && !cancelled();++i) {
                    const auto &program=programs[i];
                    if(!program) continue;
                    auto [packet,inserted]=packets.try_emplace(program.get());
                    if(inserted) {
                      if(auto record=ovr::mdl::prepareCommonRecord(*program))
                        packet->second=std::make_shared<const ovr::mdl::ProgramBindings>(
                            std::move(*record));
                    }
                    if(!packet->second) continue;
                    auto &result=results[sourceJobs[i]];
                    std::erase_if(result.materialSlots,[&](uint32_t slot) {
                      if(slot>=request.slots.size() || slot>=request.eligible.size())
                        throw std::logic_error("Common material slot became stale");
                      if(!request.eligible[slot]) return false;
                      request.slots[slot].common={packet->second,OVR_MATERIAL_INSTANCE_RASTER};
                      request.slots[slot].blending=program->opacity.compact ||
                          program->opacity.expression || program->opacity.constant[0]<1.f;
                      preparedBatch.programmedSlots.emplace_back(slot,result.opacityThreshold);
                      return true;
                    });
                  }
                  phase("common-programs");
                }
                std::vector<ovr::mdl::MaterialSource> fallback;
                for(size_t i=0;i<sources.size();++i)
                  if(!results[sourceJobs[i]].materialSlots.empty()) fallback.push_back(sources[i]);
                request.session->prepareBatch(fallback,request.scene.bakeDefaults,cancelled);
                if(profile && request.commonRecords)
                  std::fprintf(stderr,"OVR background common slots=%zu bake-sources=%zu total-sources=%zu\n",
                      preparedBatch.programmedSlots.size(),fallback.size(),sources.size());
              }
              obsolete=cancelled();
            }
            phase("program-preparation");
            for(size_t i=0;!request.diffuse && !obsolete && i<sources.size();++i) {
              if((i & 31u)==0 && cancelled()) {obsolete=true;break;}
              auto& result=results[sourceJobs[i]];
              if(result.materialSlots.empty()) continue;
              try { result.material=request.session->prepare(
                  sources[i],request.scene.bakeDefaults); }
              catch(const std::exception& error) { result.error=error.what(); }
            }
            phase("result-lookup");
          } catch(const std::exception& error) {
            obsolete=stop.stop_requested() || !current(request.generation);
            if(!obsolete) {
              if(request.commonRecords) preparedBatch.error=error.what();
              for(auto& result:results) {
                // A failed deferred image copy must not leave a non-null
                // program pointing at unfinished pixel storage.
                if(request.diffuse) result.program.reset();
                if(!result.material && result.error.empty()) result.error=error.what();
              }
              for(size_t i=results.size();i<jobs.size();++i)
                results.push_back({request.generation,jobs[i].shader,
                                   std::move(jobs[i].materialSlots),{},{},error.what()});
            }
          }
          if(begun) request.session->endScene();
        }
        phase("session-end");
        if(obsolete || stop.stop_requested() || !current(request.generation)) {
          if(std::getenv("OVR_PROFILE_LOAD"))
            std::fprintf(stderr,
                "OVR background MDL cancelled generation=%llu elapsed=%.3f ms\n",
                static_cast<unsigned long long>(request.generation),
                std::chrono::duration<double,std::milli>(
                    std::chrono::steady_clock::now()-started).count());
          continue;
        }
        if(!preparedBatch.error.empty()) {
          std::lock_guard lock(mutex_);
          if(request.generation==currentGeneration_) completed_=std::move(preparedBatch);
          continue;
        }
        if(request.diffuse) {
          auto completion=std::make_unique<BackgroundDiffuseCompletion>();
          try {
            for(const auto& result:results) {
              if(!result.program) {
                std::fprintf(stderr,"OVR deferred diffuse approximation shader=%s reason=%s\n",
                    result.shader.c_str(),result.error.empty()?"unsupported direct expression":result.error.c_str());
                continue;
              }
              size_t incompatible=0;
              for(uint32_t slot:result.materialSlots) {
                if(slot>=request.slots.size() || slot>=request.eligible.size())
                  throw std::logic_error("Deferred diffuse slot became stale");
                if(!request.eligible[slot]) {++incompatible;continue;}
                request.slots[slot].program=result.program;
                completion->programmedSlots.emplace_back(slot,result.opacityThreshold);
              }
              if(incompatible)
                std::fprintf(stderr,"OVR deferred diffuse approximation shader=%s slots=%zu reason=noninvertible resident vertex inputs\n",
                    result.shader.c_str(),incompatible);
            }
            BackgroundTextureDecoder decoder(request.scene.textures,request.scene.textureRetainedBudget);
            for(size_t slot=0;slot<request.slots.size();++slot) {
              if(request.slots[slot].program)continue;
              if(prepareSparseDiffuse(request.fallbackMaterials.at(slot),request.slots[slot],
                  decoder,request.imageBase,completion->tiledTextures,
                  [&]{return stop.stop_requested() || !current(request.generation);}))
                completion->programmedSlots.emplace_back(uint32_t(slot),request.fallbackMaterials[slot].opacity_threshold);
            }
            std::unordered_set<uint32_t> neededImages;
            for(size_t slot=0;slot<request.slots.size();++slot)
              if(!request.slots[slot].program && !request.slots[slot].resident)
                for(int image:request.fallbackMaterials.at(slot).tex_indices)
                  if(image>=0) neededImages.insert(uint32_t(image));
            {
              std::vector<uint32_t> ordered;
              for(const auto& texture:request.scene.textures)
                if(neededImages.count(texture.sceneIndex)) ordered.push_back(texture.sceneIndex);
              decoder.prefetch(ordered,[&]{return stop.stop_requested() || !current(request.generation);});
            }
            for(const auto& texture:request.scene.textures) {
              if(stop.stop_requested() || !current(request.generation)) break;
              if(!neededImages.count(texture.sceneIndex)) continue;
              try {
                completion->fallbackTextures.push_back(
                    decoder.read(texture.sceneIndex,false,false));
              } catch(const std::exception& error) {
                std::fprintf(stderr,"OVR deferred diffuse fallback texture=%s reason=%s\n",
                    texture.path.c_str(),error.what());
              }
            }
            auto common=request.commonRecords
                ? ovr::materials::commonDiffuseSlots(request.slots) : std::nullopt;
            completion->scene=std::make_unique<ovr::materials::MaterialScene>(
                common ? std::span<const ovr::materials::MaterialSlot>(*common) : std::span<const ovr::materials::MaterialSlot>(request.slots),
                request.imageBase+uint32_t(completion->tiledTextures.size()),false,common ? ovr::materials::MaterialEvaluation::CommonRecords :
                                                ovr::materials::MaterialEvaluation::SpecializedPrograms);
            completion->programImageCount=uint32_t(completion->scene->batch().images.size()+completion->tiledTextures.size());
            if(stop.stop_requested() || !current(request.generation)) continue;
            if (!common)
              completion->programs=ovr::detail::compileForwardMaterialPrograms(
                  completion->scene->batch().shaderClasses,true,true,{},request.deferredDiffusePrograms);
            // Publication installs these exact cutoffs into the instances.
            // A shared class needs blending only if some slot can use it;
            // cutout-only classes still prepare their ordinary coverage pass.
            std::vector<float> cutoffs;
            cutoffs.reserve(request.fallbackMaterials.size());
            for(const auto& material:request.fallbackMaterials)
              cutoffs.push_back(material.opacity_threshold);
            for(const auto& [slot,cutoff]:completion->programmedSlots)
              cutoffs.at(slot)=cutoff;
            if (!common)
              completion->blendingClasses=completion->scene->blendPipelineClasses(cutoffs);
            if(profile)
              std::fprintf(stderr,"OVR deferred diffuse evaluation=%s\n",common?"common-records":"generated");
            if(profile)
              std::fprintf(stderr,"OVR deferred diffuse blend-classes=%zu total-classes=%zu cutout-slots=%zu\n",
                  size_t(std::count(completion->blendingClasses.begin(),completion->blendingClasses.end(),1)),
                  completion->blendingClasses.size(),
                  size_t(std::count_if(cutoffs.begin(),cutoffs.end(),[](float cutoff){return cutoff>0;})));
          } catch(const std::exception& error) {
            completion->error=error.what();
          }
          if(std::getenv("OVR_PROFILE_LOAD"))
            std::fprintf(stderr,"OVR deferred diffuse prepared=%zu fallback-images=%zu elapsed=%.3f ms\n",
                completion->programmedSlots.size(),completion->fallbackTextures.size(),std::chrono::duration<double,std::milli>(
                    std::chrono::steady_clock::now()-started).count());
          std::lock_guard lock(mutex_);
          if(request.generation==currentGeneration_) completedDiffuse_=std::move(completion);
          continue;
        }
        const char* normalSetting=std::getenv("OVR_NORMAL_MIP_VARIANCE");
        const bool filterNormals=!normalSetting || std::strcmp(normalSetting,"0")!=0;
        std::unordered_map<std::string,
            std::shared_ptr<const ovr::NormalTexture>> normalCache;
        if(filterNormals) for(auto &result:results) {
          if(!result.material) continue;
          const int local=result.material->params.tex_indices[1];
          if(local<0) continue;
          try {
            const auto &texture=*result.material->textures.at(size_t(local));
            if(texture.width<=1 && texture.height<=1) continue;
            auto found=normalCache.find(texture.key);
            if(found==normalCache.end()) {
              const ovr::Texture view{texture.width,texture.height,
                  std::span<const uint8_t>(*texture.pixels),false,{},
                  ovr::TextureFormat::Rgba16Float};
              auto pyramid=std::make_shared<const ovr::NormalTexture>(
                  ovr::prepareNormalTexture(view));
              found=normalCache.emplace(texture.key,std::move(pyramid)).first;
            }
            result.normalPyramid=found->second;
          } catch(const std::exception& error) {
            result.material.reset();
            result.error=error.what();
          }
        }
        phase("normal-pyramids");
        BackgroundTextureDecoder fallbackDecoder(request.scene.textures,request.scene.textureRetainedBudget);
        // Settle which results fall back first, so their images can decode
        // concurrently before the ordered read below.
        for(auto& result:results)
          if(result.material && std::any_of(result.materialSlots.begin(),result.materialSlots.end(),
              [&](uint32_t slot) {
                return !compatibleMaterialGeometry(request.fallbackMaterials.at(slot),
                                                   result.material->params);
              })) {
            result.material.reset();
            result.error="material changes vertex inputs after geometry upload";
          }
        {
          std::vector<uint32_t> ordered;
          for(const auto& result:results) {
            if(result.material) continue;
            for(uint32_t slot:result.materialSlots) for(unsigned role=0;role<8;++role) {
              const int index=request.fallbackMaterials.at(slot).tex_indices[role];
              if(index>=0) ordered.push_back(uint32_t(index));
            }
          }
          fallbackDecoder.prefetch(ordered,[&]{return stop.stop_requested() || !current(request.generation);});
        }
        for(auto& result:results) {
          if(stop.stop_requested() || !current(request.generation)) {obsolete=true;break;}
          if(result.material) continue;
          std::unordered_set<uint64_t> included;
          for(uint32_t slot:result.materialSlots) for(unsigned role=0;role<8;++role) {
            const int index=request.fallbackMaterials.at(slot).tex_indices[role];
            if(index<0 || !fallbackDecoder.contains(uint32_t(index))) continue;
            const bool normal=role==1;
            if(!included.insert(uint64_t(uint32_t(index))*2+normal).second) continue;
            try {
              result.fallbackTextures.push_back(
                  fallbackDecoder.read(uint32_t(index),normal,filterNormals));
            } catch(const std::exception& error) {
              std::fprintf(stderr,"OVR background MDL fallback image=%d reason=%s\n",
                           index,error.what());
            }
          }
        }
        phase("fallback-images");
        if(obsolete || stop.stop_requested() || !current(request.generation)) continue;
        try {
          if(!preparedBatch.programmedSlots.empty())
            preparedBatch.scene=std::make_unique<ovr::materials::MaterialScene>(
                request.slots,request.imageBase,false,
                ovr::materials::MaterialEvaluation::CommonRecords);
        } catch(const std::exception &error) {
          preparedBatch.error=error.what();
        }
        for(auto &result:results)
          if(!result.materialSlots.empty()) preparedBatch.materials.push_back(std::move(result));
        if(std::getenv("OVR_PROFILE_LOAD"))
          std::fprintf(stderr,"OVR background MDL prepared=%zu elapsed=%.3f ms\n",
              results.size(),std::chrono::duration<double,std::milli>(
                  std::chrono::steady_clock::now()-started).count());
        {
          std::lock_guard lock(mutex_);
          if(request.generation!=currentGeneration_) continue;
          completed_=std::move(preparedBatch);
        }
      }
    }
  }

BackgroundMaterialWorker::BackgroundMaterialWorker() : thread_([this](std::stop_token stop) {run(stop);}) {}

BackgroundMaterialWorker::~BackgroundMaterialWorker() {
    thread_.request_stop();
    ready_.notify_all();
  }

auto BackgroundMaterialWorker::session() -> std::shared_ptr<ovr::materials::MaterialSystem> {
    std::lock_guard lock(mutex_);
    return retainedSession_;
  }

auto BackgroundMaterialWorker::releaseSession() -> void {
    std::lock_guard lock(mutex_);
    retainedSession_.reset();
  }

auto BackgroundMaterialWorker::submit(uint64_t generation,
              std::shared_ptr<ovr::materials::MaterialSystem> session,
              ovr::materials::BackgroundMaterialScene scene,
              bool diffuse,
              std::vector<ovr::materials::MaterialSlot> slots,
              std::vector<uint8_t> eligible,uint32_t imageBase,
              std::vector<GpuMaterialParams> fallbackMaterials,
              bool deferredDiffusePrograms, bool commonRecords) -> void {
    std::lock_guard lock(mutex_);
    currentGeneration_=generation;
    completed_={};
    completedDiffuse_.reset();
    pending_=Request{generation,std::move(session),std::move(scene),diffuse,deferredDiffusePrograms,commonRecords,
                     std::move(slots),std::move(eligible),imageBase,std::move(fallbackMaterials)};
    ready_.notify_one();
  }

auto BackgroundMaterialWorker::cancel(uint64_t generation) -> void {
    std::lock_guard lock(mutex_);
    currentGeneration_=generation;
    pending_.reset();
    completed_={};
    completedDiffuse_.reset();
  }

auto BackgroundMaterialWorker::takeDiffuse(uint64_t generation) -> std::unique_ptr<BackgroundDiffuseCompletion> {
    std::lock_guard lock(mutex_);
    if(generation!=currentGeneration_) return {};
    return std::move(completedDiffuse_);
  }

auto BackgroundMaterialWorker::take(uint64_t generation) -> BackgroundMaterialBatch {
    std::lock_guard lock(mutex_);
    if(generation!=currentGeneration_) return {};
    auto result=std::move(completed_);
    completed_={};
    return result;
  }
} // namespace ovr::provider::adapter
#endif
