// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"
#include "scene/point_instance_transforms.h"
#include <ovr/detail/instance_changes.h>
#include <ovr/detail/udim.h>
#include <ovr/geometry_boundaries.h>
#include <bit>
#include <cstring>
#include <map>
#include <tuple>
#ifdef __GLIBC__
#include <malloc.h>
#endif

auto ovgl_renderer::updateInstances() -> void {
    auto pointFactors=ovr::source::sharedPointInstanceFactors(scene);
    if (pointFactors && pointFactors->size()!=scene.npoint_instances)
      throw std::runtime_error("Point factor membership differs from collected scene");
    const bool pointWorldsCurrent=ovr::source::pointInstanceWorldsCurrent(scene);
    outlineGroupsDirty = true;
    instanceMeshes.clear();
    instanceIdentities.clear();
    instanceMotionKeys.clear();
    pointInstancePlacements.clear();
    std::vector<ovr::Instance> nextInstances;
    std::vector<ovr::InstanceTransform> nextTransforms;
    draws.clear();
    drawsIdentity = std::make_shared<const unsigned char>(0);
    const size_t capacity = size_t(scene.nmeshes) + scene.npoint_instances;
    nextInstances.reserve(capacity);
    nextTransforms.reserve(capacity);
    instanceMeshes.reserve(capacity);
    instanceIdentities.reserve(capacity);
    pointInstancePlacements.reserve(scene.npoint_instances);
    if (motionEnabled) instanceMotionKeys.reserve(capacity);
    auto append = [&](uint32_t mesh, uint32_t identity, const double* transform, bool batch) {
      if (mesh >= uint32_t(scene.nmeshes))
        throw std::runtime_error("Invalid prototype mesh");
      auto draw = meshRanges.at(mesh);
      if (!draw.indexCount) return false;
      const bool extend = batch && !draws.empty() && !instanceMeshes.empty() &&
          instanceMeshes.back() == mesh &&
          uint64_t(draws.back().firstInstance) + draws.back().instanceCount == nextInstances.size();
      ovr::Instance instance;
      applyMaterial(instance, mesh);
      ovr::InstanceTransform world;
      // Factored suffix storage is only a placeholder until bind(). Neither
      // material initialization nor draw batching needs a resolved CPU world.
      if (transform)
        for (unsigned j = 0; j < 16; ++j) world.matrix[j] = float(transform[j]);
      draw.firstInstance = uint32_t(nextInstances.size());
      draw.instanceCount = 1;
      nextTransforms.push_back(world);
      nextInstances.push_back(std::move(instance));
      instanceMeshes.push_back(mesh);
      instanceIdentities.push_back(identity);
      if (motionEnabled) instanceMotionKeys.push_back(selectionIds.at(identity));
      if (extend) ++draws.back().instanceCount;
      else draws.push_back(draw);
      return true;
    };
    for (int i = 0; i < scene.nmeshes; ++i) {
      const auto& mesh = scene.meshes[i];
      if (mesh.visible && !mesh.is_proto_only)
        append(uint32_t(i), uint32_t(i), mesh.world_xform, false);
    }
    ordinaryInstanceCount=nextInstances.size();
    for (uint32_t i = 0; i < scene.npoint_instances; ++i) {
      const auto& placement = scene.point_instances[i];
      if (placement.visible &&
          append(placement.prototype_mesh, uint32_t(scene.nmeshes) + i,
                 pointFactors ? nullptr : pointWorldsCurrent ? placement.world_xform :
                     ovr::source::pointInstanceWorld(scene,i).data(), true))
        pointInstancePlacements.push_back(i);
    }
    instances.replace(std::move(nextInstances));
    instanceTransforms.replace(std::move(nextTransforms));
    if (pointFactors)
      instanceTransforms.bind(std::move(pointFactors),ordinaryInstanceCount,pointInstancePlacements);
    rebuildInstanceSlots();
#ifdef OVR_BUILD_MDL
    publishMaterialRecords();
#endif
  }

auto ovgl_renderer::rebuildInstanceSlots() -> void {
    instanceSlots.assign(size_t(scene.nmeshes) + scene.npoint_instances, UINT32_MAX);
    for (size_t i = 0; i < instanceIdentities.size(); ++i) {
        auto& slot = instanceSlots.at(instanceIdentities[i]);
        if (slot != UINT32_MAX || i >= UINT32_MAX)
            throw std::runtime_error("Invalid retained instance identity mapping");
        slot = uint32_t(i);
    }
}

auto ovgl_renderer::refreshInstanceTransforms(const ovr::scene::TransformChanges* changes) -> size_t {
    const bool pointWorldsCurrent=ovr::source::pointInstanceWorldsCurrent(scene);
    // Transform refresh preserves membership, material bindings and local
    // geometry. Rebuilding here reapplied every material, reconstructed draw
    // and identity tables, and retired instance history even for camera-only
    // changes in scenes containing point instances.
    if (instanceIdentities.size() != instances.size() || instanceTransforms.size() != instances.size())
        throw std::runtime_error("Retained instance identity count mismatch");
    size_t checked = 0;
    auto readWorld = [&](size_t i) {
        ++checked;
        const auto identity = instanceIdentities[i];
        const double* world = nullptr;
        if (identity < uint32_t(scene.nmeshes)) {
            world = scene.meshes[identity].world_xform;
        } else {
            const auto placement = identity - uint32_t(scene.nmeshes);
            if (placement >= scene.npoint_instances)
                throw std::runtime_error("Retained point-instance identity mismatch");
            world = pointWorldsCurrent ? scene.point_instances[placement].world_xform :
                ovr::source::pointInstanceWorld(scene,placement).data();
        }
        std::array<float, 16> transform;
        for (size_t c = 0; c < transform.size(); ++c) transform[c] = float(world[c]);
        return ovr::InstanceTransform{transform};
    };
    if (changes && changes->complete) {
        if (instanceSlots.size() != size_t(scene.nmeshes) + scene.npoint_instances)
            throw std::runtime_error("Retained instance membership map mismatch");
        // Validate the complete packet before editing any retained record.
        for (const auto mesh : changes->meshes)
            if (mesh >= uint32_t(scene.nmeshes))
                throw std::runtime_error("Changed mesh identity outside scene");
        for (const auto point : changes->points)
            if (point >= scene.npoint_instances)
                throw std::runtime_error("Changed placement identity outside scene");
        if (changes->pointFactors) {
            if (!changes->points.empty() || changes->pointFactors->size()!=scene.npoint_instances ||
                changes->pointFactors->version()!=changes->pointFactorVersion ||
                ordinaryInstanceCount>instances.size() ||
                pointInstancePlacements.size()!=instances.size()-ordinaryInstanceCount)
                throw std::runtime_error("Invalid complete point-factor publication");
            // Equal worlds can still replace the factor owner. Rebind on every
            // new owner; same-owner reseeds are handled by source synchronization.
            if (instanceTransforms.factors()!=changes->pointFactors ||
                instanceTransforms.firstFactoredSlot()!=ordinaryInstanceCount)
                instanceTransforms.bind(changes->pointFactors,ordinaryInstanceCount,pointInstancePlacements);
            else
                instanceTransforms.synchronize();
            for (const auto mesh : changes->meshes) {
                const auto slot=instanceSlots[mesh];
                if (slot!=UINT32_MAX) {
                    if (slot>=ordinaryInstanceCount)
                        throw std::runtime_error("Ordinary mesh entered point-instance suffix");
                    ovr::detail::updateInstanceTransform(instanceTransforms,slot,readWorld(slot).matrix);
                }
            }
            return checked;
        }
        // A snapshot publication is authoritative over any previous factor
        // owner. Detach it and stage complete current worlds before replacing
        // the source; an empty points delta cannot retain obsolete factors.
        if (instanceTransforms.factors()) {
            std::vector<ovr::InstanceTransform> snapshot;
            snapshot.reserve(instances.size());
            for (size_t i=0;i<instances.size();++i) snapshot.push_back(readWorld(i));
            instanceTransforms.replace(std::move(snapshot));
            return checked;
        }
        auto selected = [&](size_t identity) {
            const auto slot = instanceSlots[identity];
            if (slot != UINT32_MAX) ovr::detail::updateInstanceTransform(instanceTransforms,slot,readWorld(slot).matrix);
        };
        for (const auto mesh : changes->meshes) selected(mesh);
        for (const auto point : changes->points) selected(size_t(scene.nmeshes) + point);
    } else {
        std::vector<ovr::InstanceTransform> snapshot;
        snapshot.reserve(instances.size());
        for (size_t i=0;i<instances.size();++i) snapshot.push_back(readWorld(i));
        instanceTransforms.replace(std::move(snapshot));
    }
    return checked;
}

auto ovgl_renderer::rebuild(ovstage_ordinal_t requested,
               std::future<std::unique_ptr<ovr::Renderer>>& initializing,
               bool directLit) -> void {
    pointTransforms.reset();
    transformChanges.reset();
    directBoundsRefreshed = false;
    directPublished = false;
    ++assetGeneration;
#ifdef OVR_BUILD_MDL
    if(gpu)
      if(auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>())
        backend->discardPreparedMaterialPrograms();
    if(backgroundPreparer) {
      backgroundPreparer->cancel(assetGeneration);
      if(!materialSession) materialSession=backgroundPreparer->session();
    }
#endif
    ++worldConsumerRevision;
    built = false;
    const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
    auto now = [profile] {
      return profile ? std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now().time_since_epoch())
                           .count()
                     : 0.0;
    };
    const double begin = now();
    if(profile)profileResidentMemory("collection-begin");
    std::lock_guard lock(sceneMutex);
    struct TextureScratch {
      ~TextureScratch() { ovgl_scene_release_texture_scratch(); }
    } textureScratch;
    // Images whose pixels were released after upload are registered without decoding them again.
    const bool releasePixels = releasesTexturePixels();
    ovgl_scene_set_resident_textures(releasePixels ? residentImageSources
                                                   : std::unordered_set<std::string>{});
    ovgl_scene_set_texture_decode_window(streamsTextureImages() ? kStreamedImageBytes : 0);
    const bool prepareMinimalMaterials = renderEffects.shading != ovr::ShadingMode::Lit;
#ifdef OVR_BUILD_MDL
    const bool deferredDiffuse = backgroundDiffuseRequested && prepareMinimalMaterials &&
        ovr::defaultBackend()==ovr::BackendKind::Vulkan;
    const bool directMaterials = (prepareMinimalMaterials || directLit) &&
        ovr::defaultBackend()==ovr::BackendKind::Vulkan;
    const bool backgroundMaterials = deferredDiffuse || (backgroundBakeRequested &&
        !prepareMinimalMaterials && !directLit &&
        ovr::defaultBackend()==ovr::BackendKind::Vulkan);
    ovr::materials::BackgroundMaterialScene deferredMaterials;
    std::vector<ovr::materials::MaterialSlot> materialSlots;
    materialRecipeIds.clear();
    materialImageIds.clear();
    materialImageBytes.clear();
#endif
    const ovr::source::SceneReadContext readContext(stage, viewportReadOrdinal.value_or(requested));
    if (!ovr_scene_build_selection(sourceInputs.context ? *sourceInputs.context : readContext,
            &scene, selectionIdentities, prepareMinimalMaterials, &readContext,
            &materialSession
#ifndef OVR_BUILD_MDL
            , nullptr // materialSlots: only the MDL material path prepares slots
#endif
#ifdef OVR_BUILD_MDL
            , ovr::defaultBackend()==ovr::BackendKind::Vulkan ? &materialSlots : nullptr
            , backgroundMaterials ? &deferredMaterials : nullptr
            , directMaterials
#endif
            , std::exchange(sourceInputs.prepared, nullptr)))
      throw std::runtime_error(ovgl_scene_last_error());
    hasPointInstances = std::any_of(selectionIdentities.begin(), selectionIdentities.end(),
        [](const auto& identity) { return identity.pointInstance; });
    if (selectionIdentities.size() > UINT64_MAX - nextSelectionId)
      throw std::overflow_error("Selection geometry identity exhausted");
    std::map<SelectionKey, uint64_t> nextHandles;
    std::vector<uint64_t> nextIds;
    nextIds.reserve(selectionIdentities.size());
    for (size_t i = 0; i < selectionIdentities.size(); ++i) {
      const auto& identity = selectionIdentities[i];
      const auto mesh = i < size_t(scene.nmeshes) ? i :
          scene.point_instances[i - scene.nmeshes].prototype_mesh;
      SelectionKey key{identity.ownerPath, scene.meshes[mesh].path ? scene.meshes[mesh].path : "",
                       identity.authoredInstanceId, identity.pointInstance};
      const auto old = selectionHandles.find(key);
      const auto id = old == selectionHandles.end() ? nextSelectionId++ : old->second;
      if (!nextHandles.emplace(std::move(key), id).second)
        throw std::runtime_error("Ambiguous collected selection identity");
      nextIds.push_back(id);
    }
    const bool selectionPopulationChanged = nextIds != selectionIds;
    selectionHandles = std::move(nextHandles);
    selectionIds = std::move(nextIds);
    const double collected = now();
    if(profile)profileResidentMemory("collection-end");
    // Construction owns only backend resources. The worker never touches the
    // scene or this renderer; get() publishes its completed ownership here.
    if (initializing.valid())
      gpu = initializing.get();
    const double backendReady = now();
    if (scene.ncurves || scene.ngaussian_fields)
      throw std::runtime_error(
          "Raster curves and Gaussian splats are not implemented yet");
    const GpuMaterialParams *materialData = nullptr;
    int materialCount = ovgl_scene_materials(&materialData);
    if (materialCount < 0 || (materialCount && !materialData))
      throw std::runtime_error("Missing scene materials");
    materials.clear();
    if (materialCount)
      materials.assign(materialData, materialData + materialCount);
    mdlMaterials.resize(materials.size());
    for(size_t i=0;i<materials.size();++i) mdlMaterials[i]=ovr::materials::isMdlMaterial(int(i));
    diffuseProvisionalMaterials.assign(materials.size(),false);
#ifdef OVR_BUILD_MDL
    if(deferredDiffuse) diffuseProvisionalMaterials=mdlMaterials;
#endif
    snapshotLights();
    const GpuTextureData *decoded = nullptr;
    int textureCount = ovgl_scene_textures(&decoded);
    if (textureCount < 0 || (textureCount && !decoded))
      throw std::runtime_error("Invalid decoded texture array");
    std::vector<uint8_t> deferredImages(size_t(textureCount),0);
#ifdef OVR_BUILD_MDL
    for(const auto& texture:deferredMaterials.textures)
      deferredImages.at(texture.sceneIndex)=1;
#endif
    const double decodedAt = now();
    double normalPreparationMs = 0;
    textureRemap.assign(size_t(textureCount), -1);
    normalRemap.assign(size_t(textureCount), -1);
    normalVariance.assign(size_t(textureCount), false);
    std::vector<ovr::Texture> textures;
    std::vector<std::string> identities; // Parallel to textures; see residentIdentities.
    std::vector<OvglTextureBytes> pixels;
    std::vector<NormalStorage> normalStorage;
    // Identified images not on the GPU yet, which a streaming backend receives after the planned
    // table: a material or emitter image's table entry, or a normal pyramid prepared from it.
    struct PendingImage {
        uint32_t table;
        int source;
        bool normal;
        ovr::NormalTextureConversion conversion;
        ovr::TextureFormat format;
    };
    std::vector<PendingImage> pending;
    ovr::detail::TextureReuseBackend *streamBackend = nullptr;
    if (streamsTextureImages())
        if (auto *backend = gpu->backendInterface<ovr::detail::TextureReuseBackend>();
            backend && backend->acceptsPendingTextures())
            streamBackend = backend;
    std::unordered_multimap<std::string_view, size_t> residentByIdentity;
    for (size_t i = 0; i < residentIdentities.size(); ++i)
        if (!residentIdentities[i].empty()) residentByIdentity.emplace(residentIdentities[i], i);
    // An image the collection registered without its pixels uses its resident GPU copy when one
    // matches.
    const auto resident = [&](const ovr::Texture &view, const std::string &identity) {
        const auto [begin, end] = residentByIdentity.equal_range(identity);
        return std::any_of(begin, end, [&](const auto &entry) {
            return sameTexture(view, identity, residentTextures[entry.second], identity);
        });
    };
    // Append a material or emitter image: its resident GPU copy, a pending entry the backend
    // receives after the table, or its (decoded on demand) pixels.
    const auto appendImage = [&](int index, const GpuTextureData &texture,
                                 ovr::TextureFormat format) {
        const std::string identity =
            releasePixels ? ovgl_scene_texture_identity(size_t(index)) : std::string();
        ovr::Texture view{uint32_t(texture.width),
                          uint32_t(texture.height),
                          {},
                          texture.is_srgb != 0,
                          {},
                          format};
        if (!identity.empty() && streamBackend && !resident(view, identity))
            pending.push_back({uint32_t(textures.size()), index, false, {}, format});
        else if (identity.empty() || !resident(view, identity)) {
            OvglTextureBytes storage, mips;
            if (!ovgl_scene_texture_storage(size_t(index), storage, mips) || !storage ||
                storage->data() != texture.pixels)
                return false;
            view.rgba = *storage;
            view.mips = mips ? std::span<const uint8_t>(*mips) : std::span<const uint8_t>{};
            // Keep both spans alive after collector scratch is released, including
            // later texture comparisons and incremental material publications.
            // Identified images release theirs after the upload instead.
            if (identity.empty()) {
                pixels.push_back(std::move(storage));
                if (mips && !mips->empty()) pixels.push_back(std::move(mips));
            }
        }
        textures.push_back(view);
        identities.push_back(identity);
        return true;
    };
    const char *normalSetting = std::getenv("OVR_NORMAL_MIP_VARIANCE");
    const bool filterNormals = !normalSetting || std::strcmp(normalSetting, "0");
    // Material-specific normal reader coefficients are part of the semantic
    // image key. Reuse source pixels and existing pyramids; never publish a
    // normal pyramid as an ordinary color/opacity image.
    std::map<std::tuple<int,std::array<float,3>,std::array<float,3>,std::array<float,3>>,int32_t> normalImages;
    const auto registerNormal=[&](int index,const ovr::NormalTextureConversion& conversion) {
      for(unsigned c=0;c<3;++c)
        if(!std::isfinite(conversion.scale[c]) || !std::isfinite(conversion.bias[c]) ||
           !std::isfinite(conversion.encodedZero[c]) || std::abs(conversion.encodedZero[c])>1)
          throw std::invalid_argument("Non-finite normal texture conversion");
      const auto key=std::make_tuple(index,conversion.scale,conversion.bias,conversion.encodedZero);
      if(auto found=normalImages.find(key);found!=normalImages.end()) return found->second;
      if(index<0 || index>=textureCount || deferredImages[size_t(index)])
        throw std::runtime_error("Direct normal image is unavailable");
      const auto& texture=decoded[index];
      if(texture.layers>1 || texture.width<=0 || texture.height<=0)
        throw std::runtime_error("Invalid direct normal image extent/layers");
      if (texture.is_srgb) throw std::runtime_error("Normal image must use raw color space");
      const auto format = ovr::materials::isMdlTexture(index) ? ovr::TextureFormat::Rgba16Float
                                                              : ovr::TextureFormat::Rgba8;
      const uint32_t width = uint32_t(texture.width), height = uint32_t(texture.height);
      const auto matches = [&](const NormalStorage &n) {
          const auto &view = n.pyramid ? n.pyramid->view() : n.view;
          return n.format == format && n.conversion == conversion && view.width == width &&
                 view.height == height;
      };
      // Reuse a pyramid of the same source image, by its identity or by its source bytes.
      const std::string source =
          releasePixels ? ovgl_scene_texture_identity(size_t(index)) : std::string();
      auto prior =
          std::find_if(residentNormals.begin(), residentNormals.end(), [&](const NormalStorage &n) {
              return !source.empty() && n.identity == source && matches(n);
          });
      const auto normalIdentity = [&] {
          char suffix[256];
          std::snprintf(suffix, sizeof(suffix), ":%d:%.9g,%.9g,%.9g:%.9g,%.9g,%.9g:%.9g,%.9g,%.9g",
                        int(format), conversion.scale[0], conversion.scale[1], conversion.scale[2],
                        conversion.bias[0], conversion.bias[1], conversion.bias[2],
                        conversion.encodedZero[0], conversion.encodedZero[1],
                        conversion.encodedZero[2]);
          return source.empty() ? std::string() : "normal:" + source + suffix;
      };
      if (prior == residentNormals.end() && streamBackend && !source.empty()) {
          // The pyramid is prepared when the backend receives its source image.
          const auto image = int32_t(textures.size());
          const ovr::Texture view{width, height, {}, false, {}, ovr::TextureFormat::Rgba16Float};
          textures.push_back(view);
          identities.push_back(normalIdentity());
          normalStorage.push_back({nullptr, format, nullptr, conversion, source, view});
          pending.push_back({uint32_t(image), index, true, conversion, format});
          normalImages.emplace(key, image);
          return image;
      }
      OvglTextureBytes storage;
      if (prior == residentNormals.end()) {
          OvglTextureBytes unusedMips;
          if (!ovgl_scene_texture_storage(size_t(index), storage, unusedMips) || !storage ||
              storage->data() != texture.pixels)
              throw std::runtime_error("Missing retained normal texture storage");
          prior = std::find_if(
              residentNormals.begin(), residentNormals.end(), [&](const NormalStorage &n) {
                  return n.source && matches(n) &&
                         (n.source == storage ||
                          (n.source->size() == storage->size() &&
                           std::memcmp(n.source->data(), storage->data(), storage->size()) == 0));
              });
      }
      const double begin=now();
      std::shared_ptr<const ovr::NormalTexture> pyramid;
      ovr::Texture view;
      if (prior != residentNormals.end()) {
          pyramid = prior->pyramid;
          view = pyramid ? pyramid->view() : prior->view;
      } else {
          pyramid = std::make_shared<const ovr::NormalTexture>(
              ovr::prepareNormalTexture({width, height, *storage, false, {}, format}, conversion));
          view = pyramid->view();
      }
      normalPreparationMs+=now()-begin;
      const auto image=int32_t(textures.size());
      textures.push_back(view);
      const std::string identity = normalIdentity();
      identities.push_back(identity);
      normalStorage.push_back(
          {std::move(storage), format, std::move(pyramid), conversion, source, view});
      normalImages.emplace(key,image);
      return image;
    };
    // Each page table and its tiles form one contiguous descriptor range.
    // Slices share a single retained owner across submissions and rebuilds.
    const auto appendSparse = [&](int index, const GpuTextureData &texture, bool normal) {
      OvglTextureBytes storage, unused;
      constexpr size_t lookupBytes = OVR_UDIM_COLUMNS * OVR_UDIM_ROWS * 4;
      const uint32_t width = uint32_t(texture.width), height = uint32_t(texture.height);
      const size_t stride = size_t(width) * height * 4;
      const auto ref = ovr::detail::udimReference(uint32_t(textures.size()), texture.layers);
      if (!ovgl_scene_texture_storage(size_t(index), storage, unused) || !storage ||
          storage->size() != stride * texture.layers + lookupBytes ||
          storage->data() != texture.pixels ||
          texture.udim_lookup != storage->data() + stride * texture.layers)
        throw std::runtime_error("Invalid sparse UDIM storage");
      const std::span<const uint8_t> data(*storage);
      textures.push_back({OVR_UDIM_COLUMNS, OVR_UDIM_ROWS, data.last(lookupBytes),
                          false, {}, ovr::TextureFormat::Rgba8, true});
      for (int i = 0; i < texture.layers; ++i) {
        ovr::Texture tile{width, height, data.subspan(i * stride, stride), texture.is_srgb != 0};
        if (normal) {
          auto pyramid = std::make_shared<const ovr::NormalTexture>(ovr::prepareNormalTexture(tile));
          tile = pyramid->view();
          normalStorage.push_back({nullptr, ovr::TextureFormat::Rgba8, std::move(pyramid), {}, {}, tile});
        }
        tile.udimTile = true;
        textures.push_back(tile);
      }
      identities.resize(textures.size());
      pixels.push_back(std::move(storage));
      return ref;
    };
    // Share normal pyramids independently: a source image may also be used as
    // color, opacity or roughness, whose channels must not be reinterpreted.
    for (size_t materialIndex=0;materialIndex<materials.size();++materialIndex) {
      const auto& material=materials[materialIndex];
      for (int slot : {0, 1, 2, 3, 4, 5, 6, 7}) {
        int index = material.tex_indices[slot];
        if (index < 0) continue;
#ifdef OVR_BUILD_MDL
        if(slot==1 && materialIndex<materialSlots.size() && materialSlots[materialIndex].collected &&
           materialSlots[materialIndex].collected->kind==OVR_MATERIAL_INSTANCE_RASTER) continue;
#endif
        if (index >= textureCount)
          throw std::runtime_error("Invalid material texture index");
        // Deferred registry entries carry identities, not final texels. Use
        // material constants until a successful worker publication binds them.
        if(deferredImages[size_t(index)]) continue;
        const auto &texture = decoded[index];
        if (texture.udim_lookup) {
          const bool normal = slot == 1 && filterNormals &&
                              (texture.width > 1 || texture.height > 1);
          auto &ref = (normal ? normalRemap : textureRemap)[index];
          if (ref < 0) ref = appendSparse(index, texture, normal);
          if (slot == 1) {
            normalRemap[index] = ref;
            normalVariance[index] = normal;
          }
          continue;
        }
        if (texture.layers > 1 || material.udim[slot].bounds[2] > 0) {
          // Only the explicit legacy layered path reaches this point.
          // Retain its existing backend policy.
          if (ovr::defaultBackend() != ovr::BackendKind::Vulkan) continue;
          // OVR_UDIM_CONSTANTS opts into untextured UDIM slots (material
          // constants) instead of rejecting the scene.
          static const bool udimConstants = [] {
            const char *value = std::getenv("OVR_UDIM_CONSTANTS");
            return value && *value && *value != '0';
          }();
          if (udimConstants) continue;
          throw std::runtime_error(
              "Dense layered UDIM textures require sparse raster sampling (unset OVR_UDIM_ATLAS)");
        }
        if (texture.width <= 0 || texture.height <= 0)
            throw std::runtime_error("Missing material texture pixels");
        const bool prepareNormal = slot == 1 && filterNormals &&
                                   (texture.width > 1 || texture.height > 1);
        auto &remap = prepareNormal ? normalRemap : textureRemap;
        if (remap[index] >= 0) {
          if (slot == 1) normalRemap[index] = remap[index];
          continue;
        }
        if(prepareNormal) {
          normalRemap[index]=registerNormal(index,{});
          normalVariance[index]=true;
          continue;
        }
        const int32_t image = int32_t(textures.size());
        if (!appendImage(index, texture,
                         ovr::materials::isMdlTexture(index) ? ovr::TextureFormat::Rgba16Float
                                                             : ovr::TextureFormat::Rgba8))
            throw std::runtime_error("Missing retained texture storage");
        remap[index] = image;
        if(slot==1)normalRemap[index]=remap[index];
      }
    }
    // Textures of camera-visible emitters (light.cameraTextureSource).
    for (const auto& light : ovr::lighting::sceneDirectLights()) {
      const int index = light.cameraTextureSource;
      if (index < 0 || index >= textureCount || textureRemap[size_t(index)] >= 0 ||
          deferredImages[size_t(index)])
        continue;
      const auto &texture = decoded[index];
      if (texture.layers > 1 || texture.width <= 0 || texture.height <= 0) continue;
      const int32_t image = int32_t(textures.size());
      if (appendImage(index, texture, ovr::TextureFormat::Rgba8))
          textureRemap[size_t(index)] = image;
    }
    // snapshotLights() ran before this remap existed: resolve emitter
    // textures now and republish the lights only if one changed.
    {
      bool emitterTextures=false;
      for(auto& light:directLights) {
        const int source=light.cameraTextureSource;
        const int32_t mapped=source>=0 && size_t(source)<textureRemap.size()?textureRemap[size_t(source)]:-1;
        emitterTextures|=mapped!=light.cameraTexture;
        light.cameraTexture=mapped;
      }
      if(emitterTextures) gpu->uploadLights(directLights);
    }
    double materialTexturesAt = now();
#ifdef OVR_BUILD_MDL
    std::unique_ptr<ovr::materials::MaterialScene> nextDirectScene;
    std::future<std::pair<std::shared_ptr<const ovr::detail::CompiledMaterialPrograms>, double>>
        compilingMaterialPrograms;
    std::future<std::pair<std::shared_ptr<const ovr::detail::CompiledRasterLitPrograms>, double>>
        compilingRasterLitPrograms;
    ovr::materials::resolveCollectedMaterialRecords(materialSlots,
        [&](const ovr::materials::CollectedMaterialImage& source) {
          const auto index=source.sceneImage;
          if(index<0 || size_t(index)>=textureRemap.size())
            throw std::invalid_argument("Direct material image outside scene registry");
          const auto image=source.normal ? registerNormal(index,*source.normal) : textureRemap[index];
          if(image<0 || size_t(image)>=textures.size())
            throw std::invalid_argument("Direct material image was not uploaded");
          const auto& view=textures[size_t(image)];
          return ovr::mdl::DiffuseResource{uint32_t(image),view.width,view.height,std::bit_cast<uint32_t>(1.f)};
        });
    materialTexturesAt=now();
    const bool residentMaterials=std::any_of(materialSlots.begin(),materialSlots.end(),
        [](const auto& slot){return bool(slot.resident);});
    if ((directMaterials || residentMaterials) && !materialSlots.empty()) {
      if (materialSlots.size()!=materials.size() || textures.size()>UINT32_MAX)
        throw std::runtime_error("Collected material table does not match scene textures");
      if (std::getenv("OVR_PROFILE_VISIBLE_MATERIALS")) {
        materialRecipeIds.reserve(materialSlots.size());
        materialImageIds.reserve(materialSlots.size());
        for (const auto& slot : materialSlots) {
          materialRecipeIds.push_back(reinterpret_cast<uintptr_t>(
              slot.program ? static_cast<const void*>(slot.program.get()) :
              static_cast<const void*>(slot.rasterProgram.get())));
          materialImageIds.emplace_back();
          auto visitImages = [&](const auto& program) {
            if (!program) return;
            for (const auto& texture : program->bindings.textures) {
              if (!texture || !texture->image) continue;
              const auto id=reinterpret_cast<uintptr_t>(texture->image.get());
              materialImageIds.back().push_back(id);
              materialImageBytes.try_emplace(id,texture->image->pixels.size());
            }
          };
          visitImages(slot.program);
          visitImages(slot.rasterProgram);
        }
      }
      const auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
      const char* commonSetting=std::getenv("OVR_MDL_COMMON_RECORDS");
      const bool tryCommon=!directLit && backend && backend->supportsCommonMaterialRecords() &&
          commonSetting && std::strcmp(commonSetting,"1")==0;
      auto common=tryCommon ? ovr::materials::commonDiffuseSlots(materialSlots) : std::nullopt;
      nextDirectScene=std::make_unique<ovr::materials::MaterialScene>(
          common ? std::span<const ovr::materials::MaterialSlot>(*common) :
                   std::span<const ovr::materials::MaterialSlot>(materialSlots),
          uint32_t(textures.size()),directLit,
          !directMaterials || common ? ovr::materials::MaterialEvaluation::CommonRecords :
                                       ovr::materials::MaterialEvaluation::SpecializedPrograms);
      if(profile)
        std::fprintf(stderr,"OVR scene material evaluation=%s\n",
            nextDirectScene->commonRecords()?"common-records":"generated");
      auto programTextures=nextDirectScene->textures();
      textures.insert(textures.end(),programTextures.begin(),programTextures.end());
      // Class compilation consumes only owned source strings and embedded
      // shader code. Run it while the render thread compares/uploads images.
      // Backend pipeline preparation can also overlap independent scene work;
      // scene and material publication remain on this thread.
      if(nextDirectScene->commonRecords()) {
        // Full General Lit retains the ordinary PBR channels and background
        // baking policy. Diffuse lookup records use built-in shared shaders.
      } else if(directLit) {
        auto dispatch=nextDirectScene->rasterDispatchSource();
        const bool multisample=backend && backend->wantsMultisampleSurfacePrograms();
        const bool ao=wantsAoPrograms();
        compilingRasterLitPrograms=std::async(std::launch::async,
            [this,dispatch=std::move(dispatch),shadows=renderEffects.shadows,multisample,ao,now] {
              const double start=now();
              auto compiled=materialPrograms.rasterLit(dispatch,shadows,multisample,ao);
              return std::make_pair(std::move(compiled),now()-start);
            });
      } else {
        auto classes=nextDirectScene->batch().shaderClasses;
        const bool deferred=wantsDiffusePrograms();
        const auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
        const bool cameraDepth=deferred && backend && backend->wantsCameraDepthPrograms();
        const bool ao=wantsAoPrograms();
        compilingMaterialPrograms=std::async(std::launch::async,
            [this,classes=std::move(classes),now,deferred,cameraDepth,ao] {
              const double start=now();
              auto compiled=materialPrograms.forward(classes,false,cameraDepth,{},deferred,ao);
              return std::make_pair(std::move(compiled),now()-start);
            });
      }
    }
#endif
    // Minimal shading and direct-only Lit consume neither filtered IBL nor
    // environment maps. Prepare lazily when an environment lobe is enabled.
    auto candidateEnvironment = ovr::lighting::EnvironmentResources{};
    // OVR_DIFFUSE_DOME_BACKGROUND=1 also uploads it in the simplified modes
    // for the camera-visible dome (adapter/lighting.cpp).
    const char *diffuseBackground = std::getenv("OVR_DIFFUSE_DOME_BACKGROUND");
    const bool prepareEnvironment =
        ovr::detail::usesEnvironmentLighting(renderEffects) ||
        (diffuseBackground && std::strcmp(diffuseBackground, "1") == 0 &&
         !ovr::lighting::sceneDomes().empty());
    if (prepareEnvironment) {
      candidateEnvironment = environment;
      candidateEnvironment.prepare(ovr::lighting::sceneDomes(), true, scene.up_axis,
                                   environmentVisibilityEnabled);
    }
    candidateEnvironment.appendReserved(textures);
    // Material program and environment images follow the identified ones and compare by bytes.
    identities.resize(textures.size());
    const double environmentPreparedAt = now();
    bool sameTextures = textures.size() == residentTextures.size();
    if (sameTextures) {
      for (size_t i = 0; i < textures.size(); ++i) {
          if (!sameTexture(textures[i], identities[i], residentTextures[i],
                           residentIdentities[i])) {
              sameTextures = false;
              break;
          }
      }
    }
    const double uploadBegin = now();
#ifdef OVR_BUILD_MDL
    if(deferredDiffuse && !deferredMaterials.jobs.empty())
      if(auto* uploads=gpu->backendInterface<ovr::detail::TextureReuseBackend>())
        // Fits one ordinary 2048-square RGBA8 fallback and several translated
        // images. Reserve during initial loading rather than an interactive
        // preload step; the retained window is independent of texture slots.
        uploads->reserveTextureUploadBytes(16u*1024u*1024u);
#endif
    size_t streamedImages = 0, streamedBatches = 0;
    double streamWaitMs = 0, streamReadMs = 0, streamWriteMs = 0;
    if (!sameTextures) {
        const auto reuse =
            textureReuseSources(textures, identities, residentTextures, residentIdentities);
        std::vector<bool> planned(textures.size(), false);
        for (const auto &image : pending) planned[image.table] = true;
        for (size_t i = 0; i < textures.size(); ++i)
            if (textures[i].rgba.empty() && !planned[i] &&
                (reuse.empty() || reuse[i] == UINT32_MAX))
                throw std::logic_error("Released texture has no resident GPU copy");
        try {
            uploadChangedTextures(*gpu, textures, reuse);
            // Decode, prepare and write the pending images a window at a time, dropping each
            // source's pixels once its entries are written. Entries sharing a source image are
            // written together.
            std::vector<std::string> order;
            std::unordered_map<std::string, std::vector<size_t>> groups;
            for (size_t i = 0; i < pending.size(); ++i) {
                auto identity = ovgl_scene_texture_identity(size_t(pending[i].source));
                auto &members = groups[identity];
                if (members.empty()) order.push_back(std::move(identity));
                members.push_back(i);
            }
            const auto sourceBytes = [&](size_t group) {
                const auto &texture = decoded[pending[groups[order[group]].front()].source];
                return size_t(texture.width) * size_t(texture.height) * 4;
            };
            std::vector<uint32_t> batchIndices;
            std::vector<ovr::Texture> batchImages;
            std::vector<std::shared_ptr<const void>> batchOwners;
            size_t batchBytes = 0, prefetched = 0, inFlight = 0;
            const auto flush = [&] {
                if (batchIndices.empty()) return;
                const double writeBegin = now();
                streamBackend->writeTextures(batchIndices, batchImages);
                streamWriteMs += now() - writeBegin;
                streamedImages += batchIndices.size();
                ++streamedBatches;
                batchIndices.clear();
                batchImages.clear();
                batchOwners.clear();
                batchBytes = 0;
            };
            for (size_t group = 0; group < order.size(); ++group) {
                // Keep a window of decodes queued ahead of the writes.
                while (prefetched < order.size() &&
                       (prefetched == group ||
                        inFlight + sourceBytes(prefetched) <= kStreamedImageBytes)) {
                    const double readBegin = now();
                    const bool queued = ovgl_scene_prefetch_texture(
                        size_t(pending[groups[order[prefetched]].front()].source));
                    streamReadMs += now() - readBegin;
                    if (!queued)
                        throw std::runtime_error(std::string("Cannot read streamed texture: ") +
                                                 ovgl_scene_last_error());
                    inFlight += sourceBytes(prefetched++);
                }
                const auto &members = groups[order[group]];
                const int source = pending[members.front()].source;
                const double waitBegin = now();
                OvglTextureBytes storage, mips;
                if (!ovgl_scene_texture_storage(size_t(source), storage, mips) || !storage)
                    throw std::runtime_error("Missing streamed texture storage");
                streamWaitMs += now() - waitBegin;
                const auto &texture = decoded[source];
                for (size_t member : members) {
                    const auto &image = pending[member];
                    if (image.normal) {
                        const double begin = now();
                        auto pyramid = std::make_shared<const ovr::NormalTexture>(
                            ovr::prepareNormalTexture({uint32_t(texture.width),
                                                       uint32_t(texture.height),
                                                       *storage,
                                                       false,
                                                       {},
                                                       image.format},
                                                      image.conversion));
                        normalPreparationMs += now() - begin;
                        batchImages.push_back(pyramid->view());
                        batchOwners.push_back(std::move(pyramid));
                    } else {
                        auto view = textures[image.table];
                        view.rgba = *storage;
                        view.mips =
                            mips ? std::span<const uint8_t>(*mips) : std::span<const uint8_t>{};
                        batchImages.push_back(view);
                    }
                    batchIndices.push_back(image.table);
                    batchBytes += batchImages.back().rgba.size() + batchImages.back().mips.size();
                }
                batchOwners.push_back(storage);
                batchOwners.push_back(mips);
                // The batch holds the pixels until it is written; the collection no longer needs
                // them.
                ovgl_scene_release_texture_storage(size_t(source));
                inFlight -= sourceBytes(group);
                if (batchBytes >= kStreamedImageBytes / 4) flush();
            }
            flush();
        } catch (...) {
            // The backend's table no longer matches the resident one: the next build uploads every
            // image.
            residentTextures.clear();
            residentIdentities.clear();
            residentImageSources.clear();
            residentNormals.clear();
            throw;
        }
    }
    std::unordered_set<std::string> imageSources;
    if (releasePixels) {
        // The GPU holds the identified images now: release their bytes, which a later build neither
        // decodes again nor compares.
        for (size_t i = 0; i < textures.size(); ++i)
            if (!identities[i].empty()) {
                textures[i].rgba = textures[i].mips = {};
                if (!identities[i].starts_with("normal:")) imageSources.insert(identities[i]);
            }
        for (auto &normal : normalStorage)
            if (!normal.identity.empty()) {
                normal.source.reset();
                normal.pyramid.reset();
                normal.view.rgba = normal.view.mips = {};
                imageSources.insert(normal.identity);
            }
    }
    const double uploadEnd = now();
#ifdef OVR_BUILD_MDL
    auto* materialBackend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
    if (nextDirectScene) {
      if (!materialBackend)
        throw std::runtime_error("Material program backend unavailable");
      const double waitBegin=now();
      double compileMs{};
      if(nextDirectScene->commonRecords()) {
        directLitCompiled.reset();
        directSelectionProgram=directDepthProgram=directDiffuseProgram=directAoProgram=false;
      } else if(directLit) {
        auto [compiled,elapsed]=compilingRasterLitPrograms.get();
        compileMs=elapsed;
        const double compiledAt=now();
        materialBackend->prepareRasterLitForwardProgram(
            uint32_t(nextDirectScene->batch().shaderClasses.size()),compiled->view());
        directDiffuseProgram=false;
        directLitCompiled=std::move(compiled);
        directAoProgram=!directLitCompiled->aoFragment.empty();
        directSelectionProgram=directDepthProgram=true;
        if (profile) std::fprintf(stderr,
            "OVR raster-lit-program classes=%zu compile=%.3f wait=%.3f pipeline=%.3f ms\n",
            nextDirectScene->batch().shaderClasses.size(),
            compileMs,compiledAt-waitBegin,now()-compiledAt);
      } else {
        directLitCompiled.reset();
        auto [compiled,elapsed]=compilingMaterialPrograms.get();
        compileMs=elapsed;
        const double compiledAt=now();
        materialBackend->prepareMaterialPrograms(compiled->views());
        directDiffuseProgram=!compiled->diffusePrepareFragments.empty();
        directSelectionProgram=!compiled->selectionFragments.empty();
        directDepthProgram=!compiled->depthFragments.empty();
        directAoProgram=!compiled->aoFragments.empty();
        if (profile) std::fprintf(stderr,
            "OVR material-program classes=%zu compile=%.3f wait=%.3f pipeline=%.3f ms\n",
            nextDirectScene->batch().shaderClasses.size(),
            compileMs,compiledAt-waitBegin,now()-compiledAt);
      }
      publishedMaterialIndices.clear();
    } else {
      if (materialBackend) materialBackend->clearMaterialRecords();
      directLitCompiled.reset();
      publishedMaterialIndices.clear();
      directSelectionProgram=directDepthProgram=directDiffuseProgram=directAoProgram=false;
    }
#endif
    residentTextures = std::move(textures);
    residentIdentities = std::move(identities);
    residentImageSources = std::move(imageSources);
    residentPixels = std::move(pixels);
    residentNormals = std::move(normalStorage);
#ifdef OVR_BUILD_MDL
    // A scene replacement drops the old inactive upload tail. Keep its
    // completed MDL owners alive through texture comparison and GPU reuse.
    backgroundReady={};
    backgroundDiffuseReady.reset();
    backgroundNeedsBlend=false;
    backgroundStagedViews.clear();
    backgroundStagedCount=0;
    backgroundTextureSlots.clear();
#endif
    environment=std::move(candidateEnvironment);
#ifdef OVR_BUILD_MDL
    // Texture views borrow the material scene's ProgramImage storage. Replace
    // those views before releasing the previous scene, and keep the next scene
    // alive through publication even if its program set is empty.
    directMaterialScene=std::move(nextDirectScene);
#endif
    environmentDirty = !prepareEnvironment;
    const double textured = now();
    if (profile) {
      profileResidentMemory("textures-ready");
      std::fprintf(
          stderr,
          "OVR texture-detail decode-wait=%.3f materials=%.3f normals=%.3f environment=%.3f "
          "compare=%.3f environment-compare=%.3f upload=%.3f ms streamed=%zu batches=%zu "
          "stream-wait=%.3f stream-read=%.3f stream-write=%.3f ms\n",
          decodedAt - backendReady, materialTexturesAt - decodedAt, normalPreparationMs,
          environmentPreparedAt - materialTexturesAt, uploadBegin - environmentPreparedAt,
          uploadBegin - materialTexturesAt, uploadEnd - uploadBegin, streamedImages,
          streamedBatches, streamWaitMs, streamReadMs, streamWriteMs);
      try {
        std::unordered_set<const void *> buffers;
        size_t textureBytes = 0;
        for (const auto &texture : residentTextures) {
          for (auto bytes : {texture.rgba, texture.mips})
            if (!bytes.empty() && buffers.insert(bytes.data()).second)
              textureBytes += bytes.size();
        }
        std::fprintf(
            stderr,
            "OVR texture-payload views=%zu unique-buffers=%zu bytes=%zu\n",
            residentTextures.size(), buffers.size(), textureBytes);
      } catch (const std::exception &) {
        std::fprintf(stderr, "OVR texture-payload unavailable\n");
      }
    }
    auto &vertices = buildVertices;
    auto &indices = buildIndices;
    vertices.clear();
    indices.clear();
    meshRanges.clear();
    struct MeshSpan {
      size_t first, count, firstIndex, indexCount, unique;
      std::vector<ovr::Vertex> localVertices;
      std::vector<uint32_t> localIndices;
      bool shared = false;
      bool orderSensitive = false;
      size_t owner{};
      std::vector<uint32_t> sourceTriangles;
      bool boundaryOwnershipKnown{};
      std::vector<uint8_t> boundaryLocks;
    };
    std::vector<MeshSpan> spans;
    size_t sourceVertices = 0, sourceIndices = 0;
    const char *cullSetting = std::getenv("OVR_FRUSTUM_CULL");
    const bool cull = !cullSetting || std::strcmp(cullSetting, "0");
    const char *backfaceSetting = std::getenv("OVGL_BACKFACE_CULL");
    const bool cullBackFaces = backfaceSetting && backfaceSetting[0] == '1';
    const char *shareSetting = std::getenv("OVR_SHARE_PROTOTYPE_GEOMETRY");
    const bool shareGeometry = !shareSetting || std::strcmp(shareSetting, "0");
    size_t sharedMeshes = 0;
    const char *identicalSetting = std::getenv("OVR_SHARE_IDENTICAL_GEOMETRY");
    const bool shareIdentical = shareGeometry &&
        (!identicalSetting || std::strcmp(identicalSetting, "0") != 0);
    std::unordered_multimap<uint64_t, int> geometryCandidates;
    if (shareIdentical) geometryCandidates.reserve(size_t(scene.nmeshes));
    for (int i = 0; i < scene.nmeshes; ++i) {
      const auto &mesh = scene.meshes[i];
      if (mesh.nvertices < 0 || mesh.nindices < 0 || mesh.nindices % 3)
        throw std::runtime_error("Invalid scene mesh dimensions");
      if (mesh.material_index < 0 || size_t(mesh.material_index) >= materials.size())
        throw std::runtime_error("Invalid mesh material");
      int sharedWith = -1;
      auto matches = [&](int owner) {
        const auto &candidate = scene.meshes[owner];
        return (shareIdentical || mesh.material_index == candidate.material_index) &&
            ovr::detail::sameGeometryInputs(mesh, materials[mesh.material_index],
                candidate, materials[candidate.material_index]);
      };
      if (shareGeometry && mesh.prototype_idx >= 0 && mesh.prototype_idx < i &&
          matches(mesh.prototype_idx))
        sharedWith = mesh.prototype_idx;
      if (shareIdentical && sharedWith < 0) {
        const uint64_t key = ovr::detail::geometryFingerprint(
            mesh, materials[mesh.material_index]);
        const auto [begin, end] = geometryCandidates.equal_range(key);
        for (auto candidate = begin; candidate != end; ++candidate) {
          if (matches(candidate->second)) {
            sharedWith = candidate->second;
            break;
          }
        }
        // Keep only unique owners. All streams are rechecked on every rebuild.
        if (sharedWith < 0) geometryCandidates.emplace(key, i);
      }
      const bool shared = sharedWith >= 0;
      if (!shared && (sourceVertices + size_t(mesh.nvertices) > UINT32_MAX ||
                      sourceIndices + size_t(mesh.nindices) > UINT32_MAX))
        throw std::runtime_error("Scene exceeds 32-bit geometry limits");
      spans.push_back({sourceVertices, size_t(mesh.nvertices), sourceIndices,
                       size_t(mesh.nindices), size_t(mesh.nvertices)});
      spans.back().shared = shared;
      spans.back().boundaryOwnershipKnown = mesh.geometry_boundaries_known != 0;
      spans.back().owner = shared ? spans[sharedWith].owner : size_t(i);
      const auto &geometryMaterial = materials[mesh.material_index];
      spans[spans.back().owner].orderSensitive |= geometryMaterial.opacity != 1 ||
          geometryMaterial.base_color[3] != 1 || geometryMaterial.tex_indices[6] >= 0;
#ifdef OVR_BUILD_MDL
      if (directMaterialScene)
        spans[spans.back().owner].orderSensitive |=
            directMaterialScene->blends(uint32_t(mesh.material_index));
#endif
      const auto firstIndex = shared ? meshRanges[sharedWith].firstIndex
                                     : uint32_t(sourceIndices);
      meshRanges.push_back({firstIndex, uint32_t(mesh.nindices), 0, 1});
      const char* regionalPrototypes = std::getenv("OVR_PROFILE_REGIONAL_PROTOTYPES");
      if(std::getenv("OVR_PROFILE_CULL") ||
          (regionalPrototypes && std::strcmp(regionalPrototypes, "1") == 0))
        std::fprintf(stderr,"OVRGEOMETRYSOURCE first-index=%u index-count=%u path=%s\n",
            firstIndex,uint32_t(mesh.nindices),mesh.path?mesh.path:"<unnamed>");
      meshRanges.back().cullBackFaces = cullBackFaces && !mesh.double_sided;
      meshRanges.back().frontFaceClockwise = mesh.front_face_cw != 0;
      if (cull) {
        std::copy_n(mesh.local_bounds_min, 3, meshRanges.back().boundsMin.begin());
        std::copy_n(mesh.local_bounds_max, 3, meshRanges.back().boundsMax.begin());
      }
      if (shared) {
        spans.back().unique = 0;
        ++sharedMeshes;
      } else {
        sourceVertices += size_t(mesh.nvertices);
        sourceIndices += size_t(mesh.nindices);
      }
    }
    // Collection scratch has gone out of scope, but glibc can retain its pages
    // in arenas while conversion workers allocate new buffers. Reclaim only
    // at a large rebuild boundary; no live source arrays are released here.
#ifdef __GLIBC__
    const size_t conversionBytes = sourceVertices * sizeof(ovr::Vertex) +
        sourceIndices * sizeof(uint32_t);
    if (conversionBytes >= (size_t(512) << 20)) {
      const double trimBegin = now();
      if (profile) profileResidentMemory("geometry-preparation-trim-begin");
      const int trimmed = malloc_trim(0);
      if (profile) {
        std::fprintf(stderr,
            "OVR geometry-preparation-trim conversion-bytes=%zu trim=%d ms=%.3f\n",
            conversionBytes, trimmed, now()-trimBegin);
        profileResidentMemory("geometry-preparation-trim-end");
      }
    }
#endif
    unsigned workers = std::clamp(std::thread::hardware_concurrency(), 1u, 8u);
    if (const char *setting = std::getenv("OVR_GEOMETRY_WORKERS")) {
      char *end = nullptr;
      const long requestedWorkers = std::strtol(setting, &end, 10);
      if (!*setting || *end || requestedWorkers < 1 || requestedWorkers > 8)
        throw std::invalid_argument("OVR_GEOMETRY_WORKERS must be 1 through 8");
      workers = unsigned(requestedWorkers);
    }
    workers = std::min(workers, unsigned(spans.size()));
    if (sourceVertices < 1000000) workers = std::min(workers, 1u);
    const char *localSetting = std::getenv("OVR_MESH_LOCAL_BUFFERS");
    const bool meshLocal = workers > 1 &&
        (!localSetting || std::strcmp(localSetting, "0") != 0);
    const char *chunksSetting = std::getenv("OVR_GEOMETRY_CHUNKS");
    const bool chunkUpload = meshLocal &&
        (!chunksSetting || std::strcmp(chunksSetting, "0") != 0);
    if (!meshLocal) {
      vertices.resize(sourceVertices);
      indices.resize(sourceIndices);
    }
    const char *dedupSetting = std::getenv("OVR_DEDUP");
    const bool dedup = !dedupSetting || std::strcmp(dedupSetting, "0") != 0;
    const char *hashSetting = std::getenv("OVR_WIDE_VERTEX_HASH");
    const bool wideHash = !hashSetting || std::strcmp(hashSetting, "0") != 0;
    const char *fetchSetting = std::getenv("OVR_GEOMETRY_FETCH_ORDER");
    const bool fetchOrder = fetchSetting && std::strcmp(fetchSetting, "0") != 0;
    const char *cacheSetting = std::getenv("OVR_GEOMETRY_CACHE_ORDER");
    const bool cacheOrder = cacheSetting && std::strcmp(cacheSetting, "0") != 0;
    struct ConversionTimes { double streams{}, dedup{}, reorder{}, boundaries{}; };
    auto convertMesh = [&](size_t i) {
      ConversionTimes times;
      const double streamBegin = now();
      const auto &mesh = scene.meshes[i];
      auto &span = spans[i];
      auto &outVertices = meshLocal ? span.localVertices : vertices;
      auto &outIndices = meshLocal ? span.localIndices : indices;
      if (meshLocal) {
        outVertices.reserve(span.count);
        outIndices.reserve(span.indexCount);
      }
      const size_t base = meshLocal ? 0 : span.first;
      const size_t firstIndex = meshLocal ? 0 : span.firstIndex;
      const auto &material = materials[mesh.material_index];
      const ovr::materials::MaterialVertexInputs vertexInputs(material);
      for (int v = 0; v < mesh.nvertices; ++v) {
        ovr::Vertex vertex;
        std::copy_n(mesh.positions + v * 3, 3, vertex.position);
        if (mesh.normals)
          std::copy_n(mesh.normals + v * 3, 3, vertex.normal);
        else
          std::fill_n(vertex.normal, 3, 0.f);
        const auto uv = vertexInputs.residentUv(mesh.texcoords ? mesh.texcoords + v * 2 : nullptr,
                                                mesh.positions + v * 3,
                                                mesh.normals ? mesh.normals + v * 3 : nullptr);
        std::copy(uv.begin(), uv.end(), vertex.uv);
        if (!vertexInputs.usesVertexColor())
          std::fill_n(vertex.color, 3, 1.f);
        else if (mesh.colors)
          std::copy_n(mesh.colors + v * 3, 3, vertex.color);
        else if (mesh.has_display_color)
          std::copy_n(mesh.display_color, 3, vertex.color);
        else
          std::fill_n(vertex.color, 3, .7f);
        if (meshLocal) outVertices.push_back(vertex);
        else outVertices[base + size_t(v)] = vertex;
      }
      for (int j = 0; j < mesh.nindices; ++j) {
        if (mesh.indices[j] >= uint32_t(mesh.nvertices))
          throw std::runtime_error("Scene index outside mesh");
        const uint32_t index = uint32_t(base) + mesh.indices[j];
        if (meshLocal) outIndices.push_back(index);
        else outIndices[firstIndex + size_t(j)] = index;
      }
      times.streams = now() - streamBegin;
      if (dedup) {
        const double compactBegin = now();
        span.unique -= ovr::compactMeshRange(outVertices,
            std::span(outIndices).subspan(firstIndex, span.indexCount),
            base, span.count, wideHash);
        times.dedup = now() - compactBegin;
      }
      if (fetchOrder || cacheOrder) {
        const double optimizeBegin = now();
        std::vector<uint32_t> localIndices(span.indexCount);
        for (size_t j = 0; j < span.indexCount; ++j)
          localIndices[j] = outIndices[firstIndex + j] - uint32_t(base);
        auto prepared = ovr::geometry::prepare(
            std::span<const ovr::Vertex>(outVertices).subspan(base, span.unique), localIndices,
            {cacheOrder && !span.orderSensitive, false});
        std::copy(prepared.vertices.begin(), prepared.vertices.end(), outVertices.begin() + base);
        for (size_t j = 0; j < span.indexCount; ++j)
          outIndices[firstIndex + j] = uint32_t(base) + prepared.indices[j];
        span.unique = prepared.vertices.size();
        span.sourceTriangles = std::move(prepared.sourceTriangles);
        times.reorder = now() - optimizeBegin;
      }
      const double boundaryBegin = now();
      if (mesh.vertex_boundary_locks && span.boundaryOwnershipKnown)
        span.boundaryLocks = ovr::geometry::remapBoundaryLocks(
            {mesh.positions,size_t(mesh.nvertices)*3},
            {mesh.vertex_boundary_locks,size_t(mesh.nvertices)},
            std::span<const ovr::Vertex>(outVertices).subspan(base,span.unique));
      times.boundaries = now() - boundaryBegin;
      return times;
    };
    std::vector<size_t> workOrder;
    workOrder.reserve(spans.size() - sharedMeshes);
    for (size_t i = 0; i < spans.size(); ++i)
      if (!spans[i].shared) workOrder.push_back(i);
    const char *orderSetting = std::getenv("OVR_LARGEST_MESH_FIRST");
    const bool largestFirst = workers > 1 &&
        (!orderSetting || std::strcmp(orderSetting, "0") != 0);
    if (largestFirst)
      std::sort(workOrder.begin(), workOrder.end(), [&](size_t a, size_t b) {
        const size_t costA = spans[a].count + spans[a].indexCount;
        const size_t costB = spans[b].count + spans[b].indexCount;
        return costA != costB ? costA > costB : a < b;
      });
    const double workersStarted = now();
    std::atomic<size_t> nextMesh{0};
    std::array<ConversionTimes, 8> workerTimes{};
    auto work = [&](unsigned worker) {
      ConversionTimes total;
      for (;;) {
        const size_t job = nextMesh.fetch_add(1, std::memory_order_relaxed);
        if (job >= workOrder.size()) {workerTimes[worker] = total; return;}
        // Each worker owns either its original span or its mesh-local buffers.
        const auto times = convertMesh(workOrder[job]);
        if (profile) {
          total.streams += times.streams; total.dedup += times.dedup;
          total.reorder += times.reorder; total.boundaries += times.boundaries;
        }
      }
    };
    {
        // Futures join before storage is packed, including during exceptions.
        // Workers take meshes from a shared counter; one that cannot start (a WebAssembly build's
        // fixed thread pool exhausted) leaves them to the others.
        std::vector<std::future<void>> tasks;
        for (unsigned i = 1; i < workers; ++i) {
            try {
                tasks.push_back(std::async(std::launch::async, work, i));
            } catch (const std::system_error &) {
                break;
            }
        }
      work(0);
      for (auto &task : tasks) task.get();
    }
    const double workersDone = now();
    size_t packed = 0;

    std::vector<GeometryStorage> chunks;
    bool boundaryOwnershipKnown = true;
    const bool hasBoundaryLocks = std::any_of(spans.begin(),spans.end(),
        [](const MeshSpan& span) { return !span.boundaryLocks.empty(); });
    std::vector<uint8_t> boundaryLocks;
    if (!chunkUpload && hasBoundaryLocks) boundaryLocks.reserve(sourceVertices);
    if (chunkUpload) chunks.reserve(spans.size());
    if (meshLocal && !chunkUpload) {
      size_t residentCount = 0;
      for (const auto &span : spans) residentCount += span.unique;
      vertices.reserve(residentCount);
      indices.reserve(sourceIndices);
    }
    for (auto &span : spans) {
      if (span.shared) continue;
      if (chunkUpload) {
        span.localVertices.resize(span.unique);
        for (auto &index : span.localIndices) index += uint32_t(packed);
        chunks.push_back({std::move(span.localVertices), std::move(span.localIndices)});
        chunks.back().boundaryOwnershipKnown = span.boundaryOwnershipKnown;
        chunks.back().boundaryLocks = std::move(span.boundaryLocks);
      } else if (meshLocal) {
        vertices.insert(vertices.end(), span.localVertices.begin(),
                        span.localVertices.begin() + span.unique);
        for (uint32_t index : span.localIndices)
          indices.push_back(uint32_t(index + packed));
        // Release each temporary as soon as its packed copy is complete.
        std::vector<ovr::Vertex>().swap(span.localVertices);
        std::vector<uint32_t>().swap(span.localIndices);
      } else {
        // Every destination begins at or before its source, so forward packing
        // cannot overwrite the unprocessed compacted range of a later mesh.
        if (span.unique && packed != span.first)
          std::memmove(vertices.data() + packed, vertices.data() + span.first,
                       span.unique * sizeof(ovr::Vertex));
        for (size_t j = span.firstIndex; j < span.firstIndex + span.indexCount; ++j)
          indices[j] = uint32_t(indices[j] - span.first + packed);
      }
      if (!chunkUpload) {
        boundaryOwnershipKnown &= span.boundaryOwnershipKnown;
        if (hasBoundaryLocks) {
          const size_t first=boundaryLocks.size();boundaryLocks.resize(first+span.unique);
          if (!span.boundaryLocks.empty())
            std::copy(span.boundaryLocks.begin(),span.boundaryLocks.end(),boundaryLocks.begin()+first);
        }
      }
      packed += span.unique;
    }
    if (!chunkUpload) vertices.resize(packed);
    if (!boundaryOwnershipKnown) boundaryLocks.clear();
    sourceTriangles.clear();
    if (cacheOrder) {
      sourceTriangles.resize(sourceIndices / 3);
      std::iota(sourceTriangles.begin(), sourceTriangles.end(), 0u);
      for (const auto &span : spans)
        for (size_t i = 0; i < span.sourceTriangles.size(); ++i)
          sourceTriangles[span.firstIndex / 3 + i] = uint32_t(span.firstIndex / 3) + span.sourceTriangles[i];
    }
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,
                   "OVR geometry source-vertices=%zu resident-vertices=%zu "
                   "indices=%zu bytes=%zu dedup=%d workers=%u shared-meshes=%zu fetch-order=%d cache-order=%d\n",
                   sourceVertices, packed, sourceIndices,
                   packed * sizeof(ovr::Vertex) + sourceIndices * sizeof(uint32_t),
                   int(dedup), workers, sharedMeshes, int(fetchOrder || cacheOrder), int(cacheOrder));
    static_assert(sizeof(ovr::Vertex) == 44);
    const double converted = now();
    if(profile) {
      profileResidentMemory("geometry-converted");
      size_t capacityBytes = vertices.capacity()*sizeof(ovr::Vertex) + indices.capacity()*sizeof(uint32_t);
      if(chunkUpload) {
        capacityBytes = 0;
        for(const auto& chunk : chunks)
          capacityBytes += chunk.vertices.capacity()*sizeof(ovr::Vertex) +
                           chunk.indices.capacity()*sizeof(uint32_t);
      }
      ConversionTimes total;
      for(const auto& times : workerTimes) {
        total.streams += times.streams; total.dedup += times.dedup;
        total.reorder += times.reorder; total.boundaries += times.boundaries;
      }
      std::fprintf(stderr,
          "OVR geometry-conversion planning-wall=%.3f workers-wall=%.3f packing-wall=%.3f "
          "streams-worker-sum=%.3f dedup-worker-sum=%.3f reorder-worker-sum=%.3f "
          "boundaries-worker-sum=%.3f buffer-capacity-bytes=%zu chunks=%zu ms\n",
          workersStarted-textured, workersDone-workersStarted, converted-workersDone,
          total.streams, total.dedup, total.reorder,
          total.boundaries, capacityBytes, chunks.size());
    }

    auto equalGeometry = [](const auto &v, const auto &idx,
                            const auto &oldV, const auto &oldIdx) {
      return v.size() == oldV.size() && idx == oldIdx &&
          (v.empty() || std::memcmp(v.data(), oldV.data(),
                                   v.size() * sizeof(ovr::Vertex)) == 0);
    };
    bool geometryReplaced=false;
    if (chunkUpload) {
      bool sameGeometry = chunks.size() == residentChunks.size();
      for (size_t i = 0; sameGeometry && i < chunks.size(); ++i)
        sameGeometry = equalGeometry(chunks[i].vertices, chunks[i].indices,
                                     residentChunks[i]->vertices, residentChunks[i]->indices) &&
            chunks[i].boundaryOwnershipKnown == residentChunks[i]->boundaryOwnershipKnown &&
            chunks[i].boundaryLocks == residentChunks[i]->boundaryLocks;
      if (!sameGeometry) {
        std::vector<std::shared_ptr<const GeometryStorage>> owned;
        std::vector<ovr::GeometryChunk> views;
        owned.reserve(chunks.size());
        views.reserve(chunks.size());
        for (auto &chunk : chunks) {
          owned.push_back(std::make_shared<const GeometryStorage>(std::move(chunk)));
          views.push_back(ovr::GeometryChunk::retained(owned.back()));
        }
        gpu->uploadChunks(views);
        geometryReplaced=true;
        residentChunks = std::move(owned);
        residentBoundaryOwnershipKnown=false;residentBoundaryLocks.clear();
        // A storage-mode change retires the previous contiguous CPU cache.
        std::vector<ovr::Vertex>().swap(this->vertices);
        std::vector<uint32_t>().swap(this->indices);
        std::vector<ovr::Vertex>().swap(buildVertices);
        std::vector<uint32_t>().swap(buildIndices);
      }
    } else {
      const bool sameGeometry = residentChunks.empty() &&
          equalGeometry(vertices, indices, this->vertices, this->indices) &&
          boundaryOwnershipKnown == residentBoundaryOwnershipKnown &&
          boundaryLocks == residentBoundaryLocks;
      if (!sameGeometry) {
        const ovr::GeometryChunk chunk{vertices,indices,{},boundaryLocks,boundaryOwnershipKnown};
        gpu->uploadChunks(std::span(&chunk,1));
        residentBoundaryOwnershipKnown=boundaryOwnershipKnown;
        residentBoundaryLocks=std::move(boundaryLocks);
        geometryReplaced=true;
        this->vertices.swap(vertices);
        this->indices.swap(indices);
        residentChunks.clear();
      }
    }
    if (geometryReplaced) meshEdgeCache.clear();
    residentIndexCount = sourceIndices;
    const double uploaded = now();
    const size_t releasedGeometryBytes = ovr_scene_release_geometry(&scene);
    const double releasedAt = now();
    int trimmed = 0;
#ifdef __GLIBC__
    // Bulk scene teardown can leave gigabytes in glibc arenas while the next
    // preparation worker needs fresh pages. Return free pages once after a
    // large retirement, never during ordinary transform/frame updates.
    if (releasedGeometryBytes >= (size_t(512) << 20)) trimmed = malloc_trim(0);
#endif
    if (profile) {
      std::fprintf(stderr,"OVR geometry-source-retire bytes=%zu trim=%d trim-ms=%.3f total-ms=%.3f\n",
                   releasedGeometryBytes, trimmed, now()-releasedAt, now()-uploaded);
      profileResidentMemory("geometry-source-retired");
    }
    // Geometry replacement invalidates backend correspondence. Within this
    // geometry generation, source path plus mesh range identifies a surface
    // even when the visible instance array is compacted or reordered.
    meshMotionKeys.clear();
    std::vector<std::tuple<std::string,uint32_t,uint32_t>> nextIdentities;
    nextIdentities.reserve(size_t(scene.nmeshes));
    bool unidentified=false;
    for (int i = 0; i < scene.nmeshes; ++i) {
      const auto *path = scene.meshes[i].path;
      const auto &range=meshRanges.at(i);
      nextIdentities.emplace_back(path?path:"",range.firstIndex,range.indexCount);
      if(!path)unidentified=true;
      if(!motionEnabled)continue;
      if (!path) { meshMotionKeys.push_back(0); continue; }
      // Selection handles retain owner + authored instance ID + geometry
      // identity. Prototype path/range alone aliases different placements
      // when geometry sharing is enabled, giving invalid motion history.
      meshMotionKeys.push_back(selectionIds.at(i));
    }
    if(nextIdentities!=surfaceIdentities) meshEdgeCache.clear();
    if(geometryReplaced || unidentified || selectionPopulationChanged || nextIdentities!=surfaceIdentities) {
      ++motionAssetGeneration;
      // A new caster population must not inherit a previous scene's key-shadow
      // fit. Keep hysteresis for ordinary motion within a stable population.
      shadowHalf = 0;
    }
    surfaceIdentities=std::move(nextIdentities);
    updateInstances();
    const double finished = now();
    if(profile) {
      profileResidentMemory("rebuild-finished");
      std::fprintf(stderr,"OVR load-detail textures=%.3f geometry=%.3f ms\n",textured-backendReady,converted-textured);
    }
    if (profile)
      std::fprintf(stderr,
                   "OVR load collect=%.3f backend-wait=%.3f convert=%.3f "
                   "upload=%.3f instances=%.3f total=%.3f ms\n",
                   collected - begin, backendReady - collected,
                   converted - backendReady, uploaded - converted,
                   finished - uploaded, finished - begin);

    ordinal = requested;
    // Both MDL evaluation and ordinary texture loading defer unused channels.
    minimalMaterials = prepareMinimalMaterials;
#ifdef OVR_BUILD_MDL
    directLitMaterials = directLit;
    directLitShadows = directLit && directLitCompiled && !directLitCompiled->depth.shadowCaptureFragment.empty();
    backgroundPreparationActive=backgroundMaterials && !deferredMaterials.jobs.empty();
    backgroundDiffuseMode=deferredDiffuse;
    backgroundPreparationPending=deferredMaterials.jobs.size();
    backgroundPreparationFirstFrame=backgroundPreparationActive;
    if(backgroundPreparationActive) {
      if(!backgroundPreparer)
        backgroundPreparer=std::make_unique<BackgroundMaterialWorker>();
      std::vector<ovr::materials::MaterialSlot> slots;
      std::vector<uint8_t> eligible;
      auto fallbackMaterials=materials;
      const auto* backend=gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
      const char* commonSetting=std::getenv("OVR_MDL_COMMON_RECORDS");
      const bool commonRecords=backend &&
          backend->supportsCommonMaterialRecords() &&
          commonSetting && std::strcmp(commonSetting,"1")==0;
      if(deferredDiffuse || commonRecords) {
        slots=materialSlots;
        slots.resize(materials.size());
        eligible.resize(materials.size());
        for(size_t i=0;i<materials.size();++i) {
          const auto& m=materials[i];
          slots[i].blending=m.opacity<1 || m.base_color[3]<1 || m.tex_indices[6]>=0;
          if(!mdlMaterials[i]) continue;
          // A collapsed UV or baked display-color stream cannot be inverted.
          // Retain its authored approximation rather than publish an evaluator
          // against incompatible geometry.
          const auto uv=ovr::materials::MaterialVertexInputs(m).authoredUvFromResident();
          if(!uv) continue;
          slots[i].uvTransform=*uv;
          eligible[i]=1;
        }
      }
      if(commonRecords && !deferredDiffuse) {
        // Use the final built-in shader family from the first provisional
        // frame. Kind-zero records preserve the ordinary instance material
        // while data prepares, avoiding a second full lighting compilation
        // and a material-publication switch between pipeline families.
        auto provisional=slots;
        for(size_t i=0;i<provisional.size();++i)
          if(mdlMaterials[i]) provisional[i].blending=false;
        directMaterialScene=std::make_unique<ovr::materials::MaterialScene>(
            provisional,uint32_t(residentTextures.size()),false,
            ovr::materials::MaterialEvaluation::CommonRecords);
        publishedMaterialIndices.clear();
        publishMaterialRecords();
      }
      backgroundPreparer->submit(assetGeneration,materialSession,
          std::move(deferredMaterials),deferredDiffuse,std::move(slots),
          std::move(eligible),uint32_t(residentTextures.size()),std::move(fallbackMaterials),
          wantsDiffusePrograms(),commonRecords);
    }
#endif
    built = true;
  }
