// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "support.h"
#include <ovr/retained_records.h>
#include <ovr/instance_transform_source.h>
#include "material_worker.h"
#include "provider/scene/renderer_updates.h"
#include "provider/scene/point_instance_transforms.h"
#include "provider/scene/transform_changes.h"

using namespace ovr::provider::adapter;

struct ovr_backend_preparation {
  ovgl_renderer_t* owner{};
  int width{}, height{};
  std::future<std::unique_ptr<ovr::Renderer>> future;
};

struct ovgl_renderer {

  // Zero leaves the sample count to the raster preset. The OVRTX/OVGL
  // descriptor's explicit 1x/4x request is applied at backend construction.
  uint32_t requestedSamples{};
  ovr::provider::SceneInputs sourceInputs;
  std::optional<ovstage_ordinal_t> viewportReadOrdinal;
  const ovr::scene::TransformState* directTransforms{};
  const ovr::scene::VisibilityState* directVisibility{};
  std::span<const ovr::scene::TransformState::NodeId> directChangedNodes;
  bool directChangedValid{};
  ovr::scene::InstanceState directInstances;
  uint64_t assetGeneration{}, directAssetGeneration{};
  bool seedDirectInstances();
  void updateDirectLights();
  void compareDirectFrame(const ovgl_camera_t&, const ovr::Lighting&, const ovr::FrameResult&, float);
  ovstage_instance_t *stage{};
  Scene scene{};
  ovr::source::PointInstanceTransforms pointTransforms;
  ovr::scene::TransformChanges transformChanges;
  std::shared_ptr<ovr::materials::MaterialSystem> materialSession;
#ifdef OVR_BUILD_MDL
  const bool backgroundBakeRequested=[] {
    const char* value=std::getenv("OVR_MDL_BACKGROUND_BAKE");
    return value && std::strcmp(value,"1")==0;
  }();
  const bool backgroundDiffuseRequested=[] {
    const char* value=std::getenv("OVR_MDL_DEFER_DIFFUSE");
    // Minimal Vulkan profiles refine default records through ordinary OVRTX
    // convergence. Keep an explicit synchronous override for references.
    return !value || std::strcmp(value,"1")==0;
  }();
  std::unique_ptr<BackgroundMaterialWorker> backgroundPreparer;
  bool backgroundPreparationActive{};
  bool backgroundPreparationFirstFrame{};
  size_t backgroundPreparationPending{};
  std::unordered_map<std::string,int32_t> backgroundTextureSlots;
  // Completed MDL owners keep preloaded texture views alive until the final
  // material/descriptor generation is published.
  BackgroundMaterialBatch backgroundReady;
  bool backgroundNeedsBlend{};
  std::vector<ovr::Texture> backgroundStagedViews;
  size_t backgroundStagedCount{};
  bool backgroundDiffuseMode{};
  std::unique_ptr<BackgroundDiffuseCompletion> backgroundDiffuseReady;
#endif
  ovstage_ordinal_t ordinal{};
  bool built{};
  // The render effects changed the lights' shadow policy: the next frame
  // uploads its lights again (reapplyLightShadowPolicy) instead of rebuilding
  // the scene.
  bool lightPolicyDirty{};
  ovgl_camera_t camera{{0, 0, 5},    {0, 0, 0}, {0, 1, 0},
                       1.0471975512, 1280,      720};
  ovgl_projection_t projection{};
  std::unique_ptr<ovr::Renderer> gpu;
  struct ProductView { uint64_t identity{}, seen{}; };
  std::map<std::string, ProductView, std::less<>> productViews;
  uint64_t nextProductView{1}, productViewEpoch{};
  // Borrowed from the enclosing native step, which joins on every exit.
  ovr_backend_preparation* backendPreparation{};
  int width{}, height{};
  bool captureDepth{};
  bool dmaBufOutput{};
  bool largeScene{}; // Applied when the GPU backend is created.
  // These diagnostics still require synchronous readback. Vulkan pass timing
  // instead retires at normal slot reuse, resize and teardown, so enabling
  // OVR_PROFILE_GPU_PASSES alone preserves deferred color publication.
  const bool frameDiagnostics = [] {
    for (const char *name : {"OVR_PROFILE_AREA_VISIBILITY",
                             "OVR_PROFILE_SKY_VISIBILITY"})
      if (const char *value=std::getenv(name); value && std::strcmp(value,"0")!=0)
        return true;
    for (const char *name : {"OVR_PROFILE_GPU",
                             "OVR_PROFILE_SHADOW_WORK", "OVR_PROFILE_SHADOW_REUSE",
                             "OVR_PROFILE_SHADOW_TILES", "OVR_PROFILE_CULL",
                             "OVR_PROFILE_ADAPTIVE_SHADING",
                             "OVR_PROFILE_ENVIRONMENT_CHANGES"})
      if (std::getenv(name)) return true;
    const char *surface = std::getenv("OVR_PROFILE_SURFACE_VISIBILITY");
    return surface && std::strcmp(surface, "0") != 0;
  }();
  float cameraExposure{1};
  ovr::FrameResult frame;
  bool provisionalFrame{};
  bool depthValid{};
  ovr::RenderEffects renderEffects{};
  bool strictTransformPrecision{};
  std::vector<ovr::DebugLine> debugLines;
  ovr::Wireframe wireframe;
  OvrMeshEdgeSettings meshEdgeSettings;
  std::map<std::pair<uint32_t,uint32_t>,std::shared_ptr<const ovr::geometry::EdgeTopology>> meshEdgeCache;
  std::vector<ovr::MeshEdgeDraw> meshEdgeDraws;
  void prepareMeshEdges();
  ovr::IndirectLightingOptions indirectLighting{};
  // OVR_AREA_SHADOWS=retained selects the Vulkan finite-emitter area shadows
  // (AreaShadowMode::RetainedExperimental) without the extension API; the API still overrides it
  // before the first render.
  ovr::AreaShadowOptions areaShadows = [] {
    ovr::AreaShadowOptions options{};
    const char *value = std::getenv("OVR_AREA_SHADOWS");
    if (value && std::strcmp(value, "retained") == 0) {
      options.mode = ovr::AreaShadowMode::RetainedExperimental;
      // Budgets (validated when the backend creates the cache): OVR_AREA_SHADOW_ENTRIES, _SAMPLES
      // (per patch), _UPDATE (per update), _CONNECTIONS (fresh per frame), _PATCH (patch size,
      // world units).
      const auto read = [](const char *name, auto &field) {
        if (const char *setting = std::getenv(name); setting && *setting)
          field =
              static_cast<std::remove_reference_t<decltype(field)>>(std::strtod(setting, nullptr));
      };
      read("OVR_AREA_SHADOW_ENTRIES", options.entries);
      read("OVR_AREA_SHADOW_SAMPLES", options.samplesPerPatch);
      read("OVR_AREA_SHADOW_UPDATE", options.samplesPerUpdate);
      read("OVR_AREA_SHADOW_CONNECTIONS", options.freshConnectionsPerFrame);
      read("OVR_AREA_SHADOW_PATCH", options.patchSize);
    } else if (value && *value && std::strcmp(value, "raster") != 0)
      throw std::invalid_argument("OVR_AREA_SHADOWS must be raster or retained");
    return options;
  }();
  ovr::FilterableAreaShadowSettings filterableAreaShadows{};
  ovr::GiVisibilityReuseSettings giVisibilityReuse{};
  bool screenSpaceReflections{};
  int aoEnabled{-1}; // Until explicitly set, preserve the OVR_SSAO environment control.
  std::array<float, 4> aoSettings{.6f, .02f, 1, 1};
  bool effectiveAoEnabled() const;
  std::vector<ovr::Vertex> vertices;
  std::vector<uint32_t> indices;
  std::vector<ovr::Vertex> buildVertices;
  std::vector<uint32_t> buildIndices;
  using GeometryStorage = ovr::GeometryStorage;
  std::vector<std::shared_ptr<const GeometryStorage>> residentChunks;
  bool residentBoundaryOwnershipKnown{};
  std::vector<uint8_t> residentBoundaryLocks;
  size_t residentIndexCount{};
  std::vector<uint32_t> sourceTriangles;
  std::vector<ovr::Texture> residentTextures;
  // Parallel to residentTextures: a content identity (see sameTexture), or empty for textures
  // compared by bytes. Identified textures release their bytes after upload when
  // releasesTexturePixels().
  std::vector<std::string> residentIdentities;
  // Source identities of the released images, which the next collection registers without decoding.
  std::unordered_set<std::string> residentImageSources;
  std::vector<OvglTextureBytes> residentPixels;
  struct NormalStorage {
    OvglTextureBytes source;
    ovr::TextureFormat format;
    std::shared_ptr<const ovr::NormalTexture> pyramid;
    ovr::NormalTextureConversion conversion;
    // Source image identity, and the pyramid's view. A released pyramid keeps its view without
    // bytes.
    std::string identity;
    ovr::Texture view{};
  };
  std::vector<NormalStorage> residentNormals;
  ovr::lighting::EnvironmentResources environment;
  bool environmentDirty{true};
  bool minimalMaterials{};
#ifdef OVR_BUILD_MDL
  bool directLitMaterials{};
  bool directLitShadows{};
#endif
  const bool environmentVisibilityEnabled = [] {
    const char *value = std::getenv("OVR_ENVIRONMENT_VISIBILITY");
    return !value || std::strcmp(value, "1") == 0;
  }();
  std::vector<ovr::Draw> meshRanges, draws;
  // Renewed whenever draws changes (FrameRequest::drawsIdentity).
  std::shared_ptr<const void> drawsIdentity;
  ovr::ProviderSelection selectionState;
  std::vector<uint32_t> outlineGroups;
  bool outlineGroupsDirty{true};
  std::vector<uint32_t> instanceMeshes;
  // Visible GPU instance -> ordinary mesh or compact placement selection slot.
  std::vector<uint32_t> instanceIdentities;
  // Collected-scene selection slot -> visible GPU instance; UINT32_MAX means
  // invisible, prototype-only or empty geometry. Rebuilt with membership.
  std::vector<uint32_t> instanceSlots;
  std::vector<ovr::scene::SelectionIdentity> selectionIdentities;
  bool hasPointInstances{};
  uint64_t nextSelectionId{1};
  std::vector<uint64_t> selectionIds, pickIds;
  using SelectionKey = std::tuple<std::string, std::string, int64_t, bool>;
  std::map<SelectionKey, uint64_t> selectionHandles;
  std::vector<ovgl_pick_result_t> pickResults;
  ovr::RetainedRecords<ovr::Instance> instances;
  ovr::InstanceTransformSource instanceTransforms;
  // Visible ordinary meshes precede visible point placements. Canonical point
  // identities survive material/draw batching and address the complete source.
  size_t ordinaryInstanceCount{};
  std::vector<uint32_t> pointInstancePlacements;
  std::vector<uint64_t> meshMotionKeys, instanceMotionKeys;
  std::vector<std::tuple<std::string,uint32_t,uint32_t>> surfaceIdentities;
  uint64_t motionAssetGeneration{1}, submittedMotionAssetGeneration{};
  bool sceneResetPending{true};
  const bool motionEnabled = [] {
    const char *value = std::getenv("OVR_SURFACE_MOTION");
    return value && std::strcmp(value, "1") == 0;
  }();
  std::vector<GpuMaterialParams> materials;
  std::vector<bool> mdlMaterials;
  std::vector<bool> diffuseProvisionalMaterials;
#ifdef OVR_BUILD_MDL
  std::unique_ptr<ovr::materials::MaterialScene> directMaterialScene;
  // Numeric identities for an optional first-view visibility census. No
  // program is dereferenced after the scene builder releases its references.
  std::vector<uintptr_t> materialRecipeIds;
  std::vector<std::vector<uintptr_t>> materialImageIds;
  std::unordered_map<uintptr_t,size_t> materialImageBytes;
  ovr::detail::RetainedMaterialPrograms materialPrograms;
  std::shared_ptr<const ovr::detail::CompiledRasterLitPrograms> directLitCompiled;
  std::vector<uint32_t> publishedMaterialIndices;
  bool directSelectionProgram{},directDepthProgram{},directDiffuseProgram{},directAoProgram{};
#endif
  std::vector<int32_t> textureRemap;
  std::vector<int32_t> normalRemap;
  std::vector<bool> normalVariance;
  std::array<GpuLight, 2> lights{};
  bool authoredDirect{},authoredDome{};
  std::vector<std::string> lightPaths;
  std::vector<ovr::lighting::LightDefinition> lightDefinitions;
  std::vector<ovr::Light> directLights;
  std::vector<ovr::lighting::Dome> domes;
  struct LightBinding {
    ovr::scene::TransformState::NodeId node;
    ovr::scene::Transform world;
    size_t index;
    bool dome;
  };
  std::vector<LightBinding> directLightWorlds;
  uint64_t directLightGeneration{};
  uint64_t worldConsumerRevision{1};
  void snapshotLights();
  // OVR_SHADOWS=0, disabled shadow effects and the simplified diffuse modes
  // (none render shadows) upload shadowless lights; those may join the
  // far-field grid.
  void applyLightShadowPolicy(std::vector<ovr::Light>& lights) const;
  // Upload this renderer's lights again under the current shadow policy
  // (ovr_set_render_effects), without reading the collector's scratch.
  void reapplyLightShadowPolicy();
  void updateLightFieldRegion();
  void updateEnvironment(const std::vector<ovr::lighting::Dome>& current);
  float shadowHalf{};
  void resolveSceneBounds();
  void fitKeyShadow(ovr::Lighting &lighting);
  ovr::Lighting frameLighting(const ovgl_camera_t &cam);
  void applyMaterial(ovr::Instance &instance, int mesh) const;
  void replaceMaterial(ovr::Instance &instance, int mesh) const;
  ~ovgl_renderer();
  bool directBoundsRefreshed = false;
  bool directPublished = false;
#ifdef OVR_BUILD_MDL
void publishMaterialRecords();
  bool wantsDiffusePrograms() const;
  bool wantsAoPrograms() const;
  void ensureMaterialPrograms(bool selection, bool depth);
  void ensureLitShadowPrograms();
#endif
void updateInstances();
void rebuildInstanceSlots();
size_t refreshInstanceTransforms(const ovr::scene::TransformChanges*);
#ifdef OVR_BUILD_MDL
bool preloadBackgroundImages();
  void publishBackgroundDiffuse();
  void publishBackgroundMaterials();
#endif
void rebuild(ovstage_ordinal_t requested,
               std::future<std::unique_ptr<ovr::Renderer>>& initializing,
               bool directLit=false);

};
