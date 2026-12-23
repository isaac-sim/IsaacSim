// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "support.h"
#include "provider/images/sparse_tiles.h"
#include <algorithm>
#include <atomic>
#include <mutex>
#include <thread>
#include <unordered_set>

#ifdef OVR_BUILD_MDL
namespace ovr::provider::adapter {
struct BackgroundFallbackTexture {
  uint32_t sourceIndex{};
  bool srgb{}, normal{};
  std::shared_ptr<ovr::images::Rgba8Image> image;
  std::shared_ptr<const ovr::NormalTexture> normalPyramid;
  ovr::Texture view() const {
    if(normalPyramid) return normalPyramid->view();
    return {image->width,image->height,image->pixels,srgb};
  }
};
// One decode per source image and size, shared across every rejected material.
// Image IO and normal filtering stay in the preparation worker.
class BackgroundTextureDecoder {
  size_t retainedBytes_{}, retainedLimit_;
  ovgl::detail::UsdzArchiveCache archives_;
  std::unordered_map<uint32_t,const ovr::materials::BackgroundMaterialTexture*> sources_;
  std::unordered_map<std::string,std::shared_ptr<ovr::images::Rgba8Image>> images_;
  std::unordered_map<std::string,std::shared_ptr<const ovr::NormalTexture>> normals_;
public:
  explicit BackgroundTextureDecoder(
      std::span<const ovr::materials::BackgroundMaterialTexture> sources,
      size_t retainedLimit=size_t{2048}*1024*1024) : retainedLimit_(retainedLimit) {
    for(const auto& source:sources)
      if(!sources_.emplace(source.sceneIndex,&source).second)
        throw std::logic_error("Duplicate deferred texture identity");
  }
  bool contains(uint32_t index) const {return sources_.contains(index);}
  bool tiled(uint32_t index) const {
    return contains(index) && sources_.at(index)->path.find("<UDIM>")!=std::string::npos;
  }
  BackgroundFallbackTexture read(uint32_t index,bool normal,bool filterNormals) {
    return readSource(*sources_.at(index),normal,filterNormals);
  }
  // Decode these sources concurrently before a serial read() pass. Only
  // local, untiled files are prefetched (archive reads share one cache); any
  // failure is left for read() to report. Results and the retained budget
  // are exactly those read() would produce.
  void prefetch(std::span<const uint32_t> indices,const std::function<bool()>& cancelled) {
    std::vector<ovr::materials::BackgroundMaterialTexture> sources;
    for(const uint32_t index:indices)
      if(contains(index) && !tiled(index)) sources.push_back(*sources_.at(index));
    prefetchSources(sources,cancelled);
  }
private:
  void prefetchSources(std::span<const ovr::materials::BackgroundMaterialTexture> sources,
                       const std::function<bool()>& cancelled) {
    struct Work {const ovr::materials::BackgroundMaterialTexture* source; std::string key;};
    std::vector<Work> work;
    std::unordered_set<std::string> keys;
    for(const auto& candidate:sources) {
      const auto* source=&candidate;
      const size_t bracket=source->path.find('[');
      if(bracket!=std::string::npos && source->path.back()==']') continue;
      std::string key=source->path+":"+std::to_string(source->maxDimension);
      if(images_.contains(key) || !keys.insert(key).second) continue;
      work.push_back({source,std::move(key)});
    }
    if(work.size()<2) return;
    size_t threads=std::clamp<size_t>(std::thread::hardware_concurrency(),1,4);
    if(const char* value=std::getenv("OVR_TEXTURE_DECODE_THREADS"))
      threads=std::clamp<size_t>(std::strtoul(value,nullptr,10),1,16);
    threads=std::min(threads,work.size());
    if(threads<2) return;
    const bool profile=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
    std::mutex mutex;
    std::atomic<size_t> next{0};
    const auto run=[&]() noexcept {
      for(;;) {
        const size_t i=next.fetch_add(1);
        if(i>=work.size()) return;
        try {
          if(cancelled()) return;
        } catch(...) {return;}
        size_t reserved=0;
        try {
          const auto& source=*work[i].source;
          const auto started=std::chrono::steady_clock::now();
          std::vector<uint8_t> bytes;
          std::string error;
          if(!ovgl::detail::read_asset_bytes(source.path,bytes,error)) continue;
          int width=0,height=0;
          if(!ovgl_image_layout(bytes.data(),bytes.size(),4,&width,&height)) continue;
          while(source.maxDimension>0 && (width>source.maxDimension || height>source.maxDimension)) {
            width=(width+1)/2;height=(height+1)/2;
          }
          const size_t retained=size_t(width)*height*4;
          {
            std::lock_guard lock(mutex);
            if(retained>retainedLimit_-retainedBytes_) continue;
            retainedBytes_+=retained;
            reserved=retained;
          }
          auto image=std::make_shared<ovr::images::Rgba8Image>(
              ovr::images::decodeCached(bytes,source.maxDimension));
          {
            std::lock_guard lock(mutex);
            images_.emplace(work[i].key,std::move(image));
            reserved=0;
          }
          if(profile)
            std::fprintf(stderr,"OVR background texture prefetch path=%s source-bytes=%zu ms=%.3f\n",
                source.path.c_str(),bytes.size(),
                std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count());
        } catch(...) {
          if(reserved) {
            std::lock_guard lock(mutex);
            retainedBytes_-=reserved;
          }
        }
      }
    };
    std::vector<std::jthread> pool;
    try {
      for(size_t t=1;t<threads;++t) pool.emplace_back(run);
    } catch(...) {}
    run();
  }
public:
  std::vector<std::pair<ovr::images::TileSource,BackgroundFallbackTexture>> readTiles(
      uint32_t index,const std::function<bool()>& cancelled) {
    auto source=*sources_.at(index);
    const auto tiles=ovr::images::discoverLocalUdimTiles(source.path);
    {
      // UDIM sets are many large files; decode them concurrently first.
      std::vector<ovr::materials::BackgroundMaterialTexture> tileSources;
      for(const auto& tile:tiles) {tileSources.push_back(source);tileSources.back().path=tile.asset;}
      prefetchSources(tileSources,cancelled);
    }
    std::vector<std::pair<ovr::images::TileSource,BackgroundFallbackTexture>> result;
    for(const auto& tile:tiles) {
      if(cancelled())throw std::runtime_error("Sparse texture preparation cancelled");
      source.path=tile.asset;
      result.emplace_back(tile,readSource(source,false,false));
    }
    return result;
  }
private:
  BackgroundFallbackTexture readSource(const ovr::materials::BackgroundMaterialTexture& source,
                                      bool normal,bool filterNormals) {
    const bool profile=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
    const auto now=[&] {return profile?std::chrono::steady_clock::now():
                                       std::chrono::steady_clock::time_point{};};
    const auto started=now();
    double readMs=0,decodeMs=0,normalMs=0;
    size_t encodedBytes=0;
    const std::string key=source.path+":"+std::to_string(source.maxDimension);
    auto image=images_.find(key);
    if(image==images_.end()) {
      std::vector<uint8_t> bytes;
      std::string error;
      const size_t bracket=source.path.find('[');
      const bool packaged=bracket!=std::string::npos && source.path.back()==']';
      const bool read=packaged
          ? archives_.read_entry(source.path.substr(0,bracket),
                source.path.substr(bracket+1,source.path.size()-bracket-2),bytes,error)
          : ovgl::detail::read_asset_bytes(source.path,bytes,error);
      if(!read) throw std::runtime_error(error);
      const auto loaded=now();
      encodedBytes=bytes.size();
      int width=0,height=0;
      if(!ovgl_image_layout(bytes.data(),bytes.size(),4,&width,&height))
        throw std::runtime_error("Invalid deferred texture header: "+source.path);
      while(source.maxDimension>0 && (width>source.maxDimension || height>source.maxDimension)) {
        width=(width+1)/2;height=(height+1)/2;
      }
      const size_t retained=size_t(width)*height*4;
      if(retained>retainedLimit_-retainedBytes_)
        throw std::runtime_error("Deferred texture retained-byte budget exceeded: "+source.path);
      image=images_.emplace(key,std::make_shared<ovr::images::Rgba8Image>(
          ovr::images::decodeCached(bytes,source.maxDimension))).first;
      retainedBytes_+=retained;
      const auto decoded=now();
      readMs=std::chrono::duration<double,std::milli>(loaded-started).count();
      decodeMs=std::chrono::duration<double,std::milli>(decoded-loaded).count();
    }
    BackgroundFallbackTexture result{source.sceneIndex,source.srgb,normal,image->second,{}};
    if(normal && filterNormals && (image->second->width>1 || image->second->height>1)) {
      auto pyramid=normals_.find(key);
      if(pyramid==normals_.end()) {
        const auto normalStarted=now();
        auto view=result.view();
        view.srgb=false;
        pyramid=normals_.emplace(key,std::make_shared<const ovr::NormalTexture>(
            ovr::prepareNormalTexture(view))).first;
        normalMs=std::chrono::duration<double,std::milli>(now()-normalStarted).count();
      }
      result.normalPyramid=pyramid->second;
    }
    if(profile && (encodedBytes || normalMs))
      std::fprintf(stderr,
          "OVR background texture path=%s source-bytes=%zu width=%u height=%u normal=%d read=%.3f decode=%.3f normal-mips=%.3f ms\n",
          source.path.c_str(),encodedBytes,image->second->width,image->second->height,
          int(normal),readMs,decodeMs,normalMs);
    return result;
  }
};
bool prepareSparseDiffuse(const GpuMaterialParams&,ovr::materials::MaterialSlot&,
    BackgroundTextureDecoder&,uint32_t,std::vector<BackgroundFallbackTexture>&,
    const std::function<bool()>&);
struct BackgroundMaterialCompletion {
  uint64_t generation{};
  std::string shader;
  std::vector<uint32_t> materialSlots;
  std::shared_ptr<const ovr::materials::PreparedMaterial> material;
  std::shared_ptr<const ovr::NormalTexture> normalPyramid;
  std::string error;
  std::shared_ptr<const ovr::mdl::DiffuseProgram> program;
  float opacityThreshold{};
  std::vector<BackgroundFallbackTexture> fallbackTextures;
};
struct BackgroundDiffuseCompletion {
  std::unique_ptr<ovr::materials::MaterialScene> scene;
  ovr::detail::CompiledMaterialPrograms programs;
  std::vector<uint8_t> blendingClasses;
  std::vector<std::pair<uint32_t,float>> programmedSlots;
  std::vector<BackgroundFallbackTexture> fallbackTextures;
  std::vector<BackgroundFallbackTexture> tiledTextures;
  uint32_t programImageCount{};
  std::string error;
};
struct BackgroundMaterialBatch {
  bool complete{};
  std::vector<BackgroundMaterialCompletion> materials;
  std::unique_ptr<ovr::materials::MaterialScene> scene;
  std::vector<std::pair<uint32_t,float>> programmedSlots;
  std::string error;
};

// One worker per renderer. It lazily acquires the shared MDL session after
// collection hands off owned inputs; every cache/SDK call is serialized, and
// frame submission never takes that lock. A new scene supersedes queued and
// completed results by generation.
class BackgroundMaterialWorker {

  struct Request {
    uint64_t generation{};
    std::shared_ptr<ovr::materials::MaterialSystem> session;
    ovr::materials::BackgroundMaterialScene scene;
    bool diffuse{};
    bool deferredDiffusePrograms{};
    bool commonRecords{};
    std::vector<ovr::materials::MaterialSlot> slots;
    std::vector<uint8_t> eligible;
    uint32_t imageBase{};
    std::vector<GpuMaterialParams> fallbackMaterials;
  };
  std::mutex mutex_;
  std::condition_variable_any ready_;
  std::optional<Request> pending_;
  BackgroundMaterialBatch completed_;
  std::unique_ptr<BackgroundDiffuseCompletion> completedDiffuse_;
  std::shared_ptr<ovr::materials::MaterialSystem> retainedSession_;
  uint64_t currentGeneration_{};
  std::jthread thread_;

  bool current(uint64_t generation);
  void run(std::stop_token stop);
public:
BackgroundMaterialWorker();
  ~BackgroundMaterialWorker();
  BackgroundMaterialWorker(const BackgroundMaterialWorker&)=delete;
  BackgroundMaterialWorker& operator=(const BackgroundMaterialWorker&)=delete;
  std::shared_ptr<ovr::materials::MaterialSystem> session();
  void releaseSession();
  void submit(uint64_t generation,
              std::shared_ptr<ovr::materials::MaterialSystem> session,
              ovr::materials::BackgroundMaterialScene scene,
              bool diffuse=false,
              std::vector<ovr::materials::MaterialSlot> slots={},
              std::vector<uint8_t> eligible={},uint32_t imageBase=0,
              std::vector<GpuMaterialParams> fallbackMaterials={},
              bool deferredDiffusePrograms=false, bool commonRecords=false);
  void cancel(uint64_t generation);
  std::unique_ptr<BackgroundDiffuseCompletion> takeDiffuse(uint64_t generation);
  BackgroundMaterialBatch take(uint64_t generation);

};

} // namespace ovr::provider::adapter
#endif
