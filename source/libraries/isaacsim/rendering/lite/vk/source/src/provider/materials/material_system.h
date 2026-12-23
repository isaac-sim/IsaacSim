// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include "material_upload.h"
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <ovr/mdl/runtime.h>
#include <unordered_map>
#include <unordered_set>
namespace ovr::materials {
// Serializes the provider's shared SDK session across scene collection and
// background preparation. Frame submission never acquires this mutex.
std::mutex &materialPreparationMutex();
class MaterialSystem;
// One weakly shared SDK session across provider renderers and the background
// worker. Call while holding materialPreparationMutex().
std::shared_ptr<MaterialSystem> acquireSharedMaterialSystem();
// Reports and resets opt-in OVR_PROFILE_MDL_SOURCE timings for this thread.
// Collection and background workers have separate counters.
void reportMdlSourceProfile();
// All calls are serialized by materialPreparationMutex(). Neither the SDK nor
// this cache participates in ordinary frame submission or transform stepping.
class MaterialSystem {
public:
  using ReadArgument =
      std::function<std::optional<mdl::Argument>(const mdl::Parameter &)>;
  MaterialSystem();
  ~MaterialSystem();
  void beginScene();
  void endScene();
  // Scene assembly may overlap file-only image copies with mesh construction.
  // Join before material image pixels are read or submitted to the GPU.
  void finishPendingImageCopies();
  void setSceneUnits(float);
  void setMinimalShading(bool minimal) { bake_.baseColorOpacityOnly = minimal; }
  mdl::MaterialSource resolve(mdl::MaterialSource, const ReadArgument &);
  // Directories holding this scene's local MDL modules. A module that only
  // resolves to a remote URL (a collected stage that still names its library
  // by URL) is served from a copy below one of their ancestors or below an
  // OVR_MDL_URL_ROOTS entry; see mirroredModule(). Network access only with
  // OVR_MDL_URL_FETCH=1 (fetchedModule()).
  void setModuleMirrorHints(std::span<const std::string> directories);
  static std::string key(const mdl::MaterialSource &);
  bool bakeKnownImpossible(const std::string &sourceKey) const {
    // Compact-program preflight and the UV baker's typed failure use the same
    // unconditional live-state rule. A static-state bake has a different profile.
    return !bake_.allowStaticState &&
           unbakeableRasterRecipes_.contains(sourceKey);
  }
  std::shared_ptr<const PreparedMaterial>
  prepare(const mdl::MaterialSource &, const GpuMaterialParams &defaults);

  // Populate retained records in bounded transactions before scene assembly.
  // A superseded background scene may stop between bounded SDK transactions.
  // A cancelled batch leaves any completed cache entries valid; the caller
  // must still endScene() and discard unpublished results.
  void prepareBatch(std::span<const mdl::MaterialSource>,
                    const GpuMaterialParams &defaults,
                    const std::function<bool()> &cancelled = {});

  // Shared translator path: original images and expressions, without baking.
  // Preserves input order and shares identical live scene materials. SDK work
  // uses bounded transactions; publication happens only after the whole call
  // succeeds. Returned owners survive scene replacement and SDK refresh.
  std::vector<std::shared_ptr<const mdl::DiffuseProgram>>
  prepareDiffusePrograms(std::span<const mdl::MaterialSource>,
                         uint32_t initialImageDimension = 1024);

  // Scene-wide prewarming preserves class sharing across the entire source
  // set. If a source is invalid, recursively isolate it while retaining all
  // successful programs in input order; null entries retry at actual use so
  // an unused/empty mesh cannot reject the rest of the scene.
  // Cancellation stops before another bounded SDK transaction and returns
  // retained successes; callers discard a superseded scene as one generation.
  std::vector<std::shared_ptr<const mdl::DiffuseProgram>>
  prewarmDiffusePrograms(std::span<const mdl::MaterialSource>,
                         uint32_t initialImageDimension = 1024,
                         const std::function<bool()> &cancelled = {});

  // General-raster programs share class anchors, numeric rebinding and image
  // ownership with the diffuse profile. The prewarm path retains successes
  // beside explicitly unsupported expressions from the same SDK transaction;
  // other failures still use bounded isolation. Raster records stay separate
  // so switching profiles never aliases channel layouts.
  std::vector<std::shared_ptr<const mdl::RasterProgram>>
  prepareRasterPrograms(std::span<const mdl::MaterialSource>,
                        uint32_t initialImageDimension = 1024);
  std::vector<std::shared_ptr<const mdl::RasterProgram>>
  prewarmRasterPrograms(std::span<const mdl::MaterialSource>,
                        uint32_t initialImageDimension = 1024,
                        const std::function<bool()> &cancelled = {});

private:
  void finishImageEviction() noexcept;
  void releaseDecodedImages();
  std::vector<std::shared_ptr<const mdl::DiffuseProgram>>
  prepareDiffuseProgramsPartial(std::span<const mdl::MaterialSource>,
                                uint32_t initialImageDimension);
  std::vector<std::shared_ptr<const mdl::RasterProgram>>
  prepareRasterProgramsPartial(std::span<const mdl::MaterialSource>,
                               uint32_t initialImageDimension);
  std::shared_ptr<const PreparedMaterial>
  prepareImpl(const mdl::MaterialSource &, const GpuMaterialParams &,
              const mdl::MaterialArtifact *);
  mdl::Runtime runtime_;
  bool sceneImageBatchActive_{};
  // Destroyed before runtime_, joining a pending SDK cleanup on teardown.
  std::future<void> imageEviction_;
  bool imagesRetiredDuringPrepare_{};
  size_t lastTrimFreeBytes_{};
  mdl::BakeOptions bake_;
  // A conservative prewarm result: only the baker's own live-state rule may
  // suppress the otherwise useful full-material fallback.
  std::unordered_set<std::string> unbakeableRasterRecipes_;
  std::unordered_map<std::string, std::vector<mdl::Parameter>> parameters_;
  // Path canonicalization is shared only within one scene build. A later
  // scene must observe a symlink or relative-path retarget before SDK refresh.
  std::unordered_map<std::string, std::string> normalizedModules_;
  // Search roots for URL modules: explicit roots first, then the ancestors of
  // the hinted directories, deepest first. Empty result: no local copy.
  std::string mirroredModule(const std::string &url) const;
  std::string fetchedModule(const std::string &url);
  std::vector<std::string> mirrorRoots_;
  struct Entry {
    std::shared_ptr<const PreparedMaterial> value;
    size_t bytes;
    uint64_t used;
  };
  std::unordered_map<std::string, Entry> artifacts_;
  // Active scene ownership is separate from the bounded inactive recipe cache.
  using SceneMaterials =
      std::unordered_map<std::string, std::shared_ptr<const PreparedMaterial>>;
  SceneMaterials active_, previous_;
  using ScenePrograms = std::unordered_map<
      std::string, std::shared_ptr<const mdl::DiffuseProgram>>;
  ScenePrograms activePrograms_, previousPrograms_;
  using SceneRasterPrograms = std::unordered_map<
      std::string, std::shared_ptr<const mdl::RasterProgram>>;
  SceneRasterPrograms activeRasterPrograms_, previousRasterPrograms_;
  // Programs compiled this scene that the disk cache missed: (recipe, disk
  // key). Stored at endScene, once deferred image copies have completed.
  std::vector<std::pair<std::string, std::array<uint64_t, 2>>> pendingProgramStores_,
      pendingRasterStores_;
  void storeCompiledPrograms();
  std::unordered_map<std::string, std::pair<size_t, size_t>>
      images_; // bytes, reference count
  std::unordered_map<std::string, std::weak_ptr<const PreparedTexture>>
      textures_;
  size_t bytes_{};
  uint64_t clock_{};
};
} // namespace ovr::materials
