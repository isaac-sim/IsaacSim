// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene/collection/context.h"
#include "scene/collection/scene_assembly_plan.h"
#include "scene/collection/attribute_value.h"
#include "scene/collection/mesh_geometry.h"
#include "provider/mesh_conversion.h"
#include "provider/mesh_conversion_batch.h"
#include <tuple>
#include <cstdio>
#include <filesystem>
#include <thread>
#include "scene/collection/geometry_input_cache.h"
#include "scene/collection/material_binding_memo.h"
#include "scene/collection/material_capture.h"
#include "scene/collection/material_summary.h"
#include "scene/collection/inclusion.h"
#include "scene/collection/display_properties.h"
#include "scene/point_instance_transforms.h"
#include "scene/collection/material_coordinates.h"
#include <ovr/geometry_boundaries.h>
#include <ovr/backend.h>
#include <optional>
#ifdef OVR_BUILD_MDL
#include "scene/collection/direct_material.h"
#endif

using namespace ovr::provider::collection;
namespace {
struct PositionBitsHash {
    size_t operator()(const std::array<uint32_t, 3>& p) const noexcept {
        return (size_t(p[0]) * 0x9E3779B97F4A7C15ull) ^ (size_t(p[1]) * 0xC2B2AE3D27D4EB4Full) ^
               (size_t(p[2]) * 0x165667B19E3779F9ull);
    }
};
} // namespace

const std::vector<ovr::Light>& ovr::lighting::sceneDirectLights() {return g_direct_lights;}
const std::vector<ovr::lighting::LightDefinition>& ovr::lighting::sceneLightDefinitions() {return g_light_definitions;}

const std::vector<ovr::lighting::Dome>& ovr::lighting::sceneDomes() {return g_domes;}

namespace {
bool reserve_scene_texture_storage(size_t& reserved) {
    using namespace ovgl::detail;
    reserved=g_previous_texture_snapshot_bytes;
    std::set<const std::vector<uint8_t>*> owned;
    const auto account=[&](const OvglTextureBytes& bytes) {
        if(bytes && owned.insert(bytes.get()).second) {
            if(bytes->size()>g_texture_scene_budget_bytes-reserved) return false;
            reserved+=bytes->size();
        }
        return true;
    };
    if(reserved>g_texture_scene_budget_bytes) { g_err="UDIM prior snapshot exceeds scene budget"; return false; }
    for(const auto& bytes:g_previous_texture_snapshot_owners)
        if(!account(bytes)) { g_err="UDIM prior snapshot exceeds scene budget"; return false; }
    for(size_t i=0;i<g_texture_pixels.size();++i) {
        // Renderer snapshots share immutable storage with this build and
        // the memo; descriptors with different formats do not copy bytes.
        if(!account(g_texture_pixels[i]) || !account(g_texture_mips[i])) {
            g_err="UDIM scene texture budget exceeded"; return false;
        }
    }
    for(const auto& memo:g_texture_decode_memo)
        if(!account(memo.second.pixels.lock()) || !account(memo.second.mips.lock())) {
            g_err="UDIM retained ordinary decoder memo exceeds scene budget"; return false;
        }
    return true;
}

constexpr size_t kUdimAtlasEdge=8192;
bool udim_atlas_enabled() {
    static const bool enabled=[] {
        const char* value=std::getenv("OVR_UDIM_ATLAS");
        return !(value && *value=='0');
    }();
    return enabled;
}
std::map<int,GpuUdimLayout> g_udim_atlas_layouts;
bool finalize_udim_textures(const Scene& scene,ovgl::detail::UsdzArchiveCache& archives) {
    using namespace ovgl::detail;
    if(g_pending_udim.empty() && g_udim_error.empty()) return true;
    if(const char* fallback=std::getenv("OVR_UDIM_CONSTANTS"); fallback && *fallback && *fallback!='0') {
        // Explicit constants mode skips tile I/O and upload.
        GpuUdimLayout empty{};
        empty.bounds[2]=empty.bounds[3]=1;
        for(auto& item:g_pending_udim) {
            const int index=item.first;
            for(auto& material:g_materials) for(int slot=0;slot<8;++slot)
                if(material.tex_indices[slot]==index) material.udim[slot]=empty;
            g_texture_pixels[size_t(index)]=std::make_shared<const std::vector<uint8_t>>(4,0);
            g_textures[size_t(index)].pixels=g_texture_pixels[size_t(index)]->data();
            g_textures[size_t(index)].width=g_textures[size_t(index)].height=1;
            g_textures[size_t(index)].udim=empty;
        }
        // logging: allow fprintf - Carb-free provider reports the degraded UDIM path.
        std::fprintf(stderr,"[ovgl] UDIM constants fallback: %zu sets untextured%s%s\n",
            g_pending_udim.size(),g_udim_error.empty() ? "" : "; collection error: ",g_udim_error.c_str());
        return true;
    }
    // An unsupported set falls back to its material constants. Strict
    // and layered modes report the error to the scene builder.
    static const bool strict=[] {
        const char* value=std::getenv("OVR_UDIM_STRICT");
        return !udim_atlas_enabled() || (value && *value=='1');
    }();
    // The deadline started when the first UDIM texture was registered; a long
    // material phase (DSX) must not spend the tile coverage and I/O budget.
    if(!strict) g_udim_deadline=std::max(g_udim_deadline,UdimClock::now()+
        std::chrono::milliseconds(kUdimSceneTimeoutMs));
    // Keep the legacy atlas as a comparison path. Explicit layered and
    // constants modes retain their existing contracts.
    const char* sparseSetting=std::getenv("OVR_UDIM_SPARSE");
    const bool sparse=udim_atlas_enabled() && !(sparseSetting && *sparseSetting=='0');
    std::map<int,std::string> degraded;
    std::set<int> emptyAtlasSets;
    const auto degrade=[&](int index,const std::string& reason) {
        degraded.emplace(index,reason);
        GpuUdimLayout empty{};
        empty.bounds[2]=empty.bounds[3]=1;
        for(auto& material:g_materials) for(int slot=0;slot<8;++slot)
            if(material.tex_indices[slot]==index) { material.udim[slot]=empty; material.tex_indices[slot]=-1; }
        g_texture_pixels[size_t(index)]=std::make_shared<const std::vector<uint8_t>>(4,0);
        g_textures[size_t(index)].pixels=g_texture_pixels[size_t(index)]->data();
        g_textures[size_t(index)].width=g_textures[size_t(index)].height=1;
        g_textures[size_t(index)].udim={};
    };
    if(!g_udim_error.empty()) {
        if(strict) { g_err="UDIM: "+g_udim_error; return false; }
        for(auto& item:g_pending_udim) degrade(item.first,"collection: "+g_udim_error);
    }
    ovr::detail::WallProfile profile("udim-finalize", 0);
    // Coverage depends only on a mesh's UV and index arrays and the set:
    // instances sharing them (DSX) need one pass per (geometry, set).
    std::set<std::tuple<const void*,const void*,int,int,int>> covered;
    size_t visitedTriangles=0,sharedTriangles=0;
    for(int m=0;m<scene.nmeshes;++m) {
        const SceneMesh& mesh=scene.meshes[m];
        if(mesh.material_index<0 || size_t(mesh.material_index)>=g_materials.size()) continue;
        const auto& material=g_materials[size_t(mesh.material_index)];
        std::set<int> sets;
        for(int index:material.tex_indices) if(g_pending_udim.count(index) && !degraded.count(index)) sets.insert(index);
        if(sets.empty()) continue;
        if(!mesh.texcoords || mesh.nvertices<=0 || mesh.nindices<0 ||
           !(mesh.validation_flags&kHasAuthoredTexcoords) || (mesh.validation_flags&kInvalidTexcoords) ||
           std::any_of(std::begin(material.mdl_uv_transform),std::end(material.mdl_uv_transform),
                       [](float value){return value!=0;})) {
            if(strict) { g_err="UDIM requires triangle UVs and the supported identity material UV transform"; return false; }
            // Name the failing condition: the reason list groups by its first 80 characters.
            const char *why =
                !mesh.texcoords                                    ? "no texcoords"
                : mesh.nvertices <= 0 || mesh.nindices < 0         ? "no vertices"
                : !(mesh.validation_flags & kHasAuthoredTexcoords) ? "texcoords not authored"
                : (mesh.validation_flags & kInvalidTexcoords)      ? "invalid texcoords"
                                                                   : "material UV transform";
            for (int index : sets)
                degrade(index, std::string("mesh without UVs or with a material UV transform (") +
                                   why + "): " + (mesh.path ? mesh.path : "<unknown>"));
            continue;
        }
        const int count=mesh.indices ? mesh.nindices : mesh.nvertices;
        if(count%3) {
            if(strict) { g_err="UDIM mesh is not a triangle stream"; return false; }
            for(int index:sets) degrade(index,"mesh is not a triangle stream");
            continue;
        }
        for(auto it=sets.begin();it!=sets.end();)
            if(!covered.emplace(static_cast<const void*>(mesh.texcoords),static_cast<const void*>(mesh.indices),
                                count,mesh.nvertices,*it).second) it=sets.erase(it);
            else ++it;
        if(sets.empty()) { sharedTriangles+=size_t(count/3); continue; }
        visitedTriangles+=size_t(count/3);
        for(int first=0;first<count;first+=3) {
            if(first%3072==0 && UdimClock::now()>=g_udim_deadline) {
                if(strict) { g_err="UDIM scene coverage deadline exceeded"; return false; }
                for(auto& item:g_pending_udim)
                    if(!degraded.count(item.first)) degrade(item.first,"scene coverage deadline exceeded");
                break;
            }
            float uv[6];
            for(int corner=0;corner<3;++corner) {
                const size_t vertex=mesh.indices ? mesh.indices[first+corner] : size_t(first+corner);
                if(vertex>=size_t(mesh.nvertices)) { g_err="UDIM triangle index out of bounds"; return false; }
                uv[corner*2]=mesh.texcoords[vertex*2]; uv[corner*2+1]=mesh.texcoords[vertex*2+1];
            }
            for(int index:sets) if(!degraded.count(index) && !g_pending_udim.at(index).coverage.add_triangle(uv,g_err,sparse)) {
                if(!strict) { degrade(index,g_err); g_err.clear(); continue; }
                std::ostringstream detail;
                detail << g_err << "; mesh=" << (mesh.path ? mesh.path : "<unknown>")
                       << "; material=" << mesh.material_index << "; triangle=" << first/3
                       << "; texture=" << g_pending_udim.at(index).pattern << "; uv=";
                for(int component=0;component<6;++component)
                    detail << (component ? "," : "") << uv[component];
                g_err=detail.str();
                return false;
            }
        }
    }
    profile.mark("coverage");
    if(std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr,"OVR udim-coverage triangles=%zu shared=%zu geometries=%zu\n",
                     visitedTriangles,sharedTriangles,covered.size());
    join_texture_decodes();
    profile.mark("ordinary-decode-join");
    const UdimRead reader=[&](const std::string& path,std::vector<uint8_t>& bytes,std::string& error,
                              size_t limit,uint32_t timeout) {
        const size_t bracket=path.find('[');
        if(bracket!=std::string::npos && path.back()==']')
            return archives.read_entry(path.substr(0,bracket),path.substr(bracket+1,path.size()-bracket-2),
                bytes,error,limit,timeout,kUdimTileBytes);
        return read_asset_bytes(path,bytes,error,limit,timeout);
    };
    for(auto& item:g_pending_udim) {
        ovr::detail::WallProfile set_profile("udim-set", uint64_t(item.first));
        const int index=item.first;
        if(degraded.count(index)) continue;
        // Diagnostic: OVR_UDIM_ATLAS_SKIP=a,b leaves sets whose pattern
        // contains any listed substring on the material constants.
        if(const char* skip=std::getenv("OVR_UDIM_ATLAS_SKIP"); skip && *skip) {
            std::string list=skip; bool skipped=false;
            for(size_t at=0;at<=list.size();) {
                const size_t comma=std::min(list.find(',',at),list.size());
                const auto token=list.substr(at,comma-at);
                if(!token.empty() && item.second.pattern.find(token)!=std::string::npos) skipped=true;
                at=comma+1;
            }
            if(skipped) { degrade(index,"skipped (OVR_UDIM_ATLAS_SKIP)"); continue; }
        }
        auto &request = item.second;
        // Tiles the meshes reach that the set does not ship (a forklift set without tile 1012):
        // leave them out and keep the rest of the set, as RTX does, instead of untexturing every
        // mesh that binds it. Local files only; archive members and remote assets keep the strict
        // read.
        for (auto tile = request.coverage.tiles.begin(); tile != request.coverage.tiles.end();) {
            std::string path, error;
            std::error_code missing;
            if (request.pattern.find('[') == std::string::npos &&
                request.pattern.find("://") == std::string::npos &&
                expand_udim(request.pattern, *tile, path, error) &&
                !std::filesystem::exists(path, missing) && !missing)
                tile = request.coverage.tiles.erase(tile);
            else
                ++tile;
        }
        const auto assignEmpty=[&] {
            GpuUdimLayout empty{};
            if(!udim_atlas_enabled()) empty.bounds[2]=empty.bounds[3]=1;
            else if(!sparse) emptyAtlasSets.insert(index);
            for(auto& material:g_materials) for(int slot=0;slot<8;++slot)
                if(material.tex_indices[slot]==index) {
                    material.udim[slot]=empty;
                    // No normal tile means use the unperturbed surface normal.
                    if(sparse && slot==1) material.tex_indices[slot]=-1;
                }
            g_texture_pixels[size_t(index)]=
                std::make_shared<const std::vector<uint8_t>>(4,0);
            auto& texture=g_textures[size_t(index)];
            texture.pixels=g_texture_pixels[size_t(index)]->data();
            texture.width=texture.height=texture.layers=texture.mip_levels=1;
            texture.is_srgb=request.srgb;
            texture.udim=empty;
        };
        if(request.coverage.tiles.empty()) {
            // Unused materials and entirely missing-tile lookups need no I/O.
            // The 1x1 black image has the same value for every missing tile.
            // In atlas mode it needs neither a tile layout nor a UV transform.
            assignEmpty();
            continue;
        }
        size_t reserved=0;
        if(!reserve_scene_texture_storage(reserved)) return false;
        if(archives.retained_bytes()>g_texture_scene_budget_bytes-reserved) { g_err="UDIM archive scene budget exceeded"; return false; }
        reserved+=archives.retained_bytes();
        set_profile.mark("retained-storage-accounting");
        UdimTexture loaded;
        if(!load_udim(request.pattern,request.coverage,request.role,request.srgb,max_texture_size(),
                      reader,reserved,g_udim_deadline,loaded,g_err,g_texture_scene_budget_bytes,g_udim_set_budget_bytes,sparse)) {
            if(strict) { g_err="UDIM set unavailable: "+request.pattern+": "+g_err; return false; }
            degrade(index,"set unavailable: "+g_err); g_err.clear(); continue;
        }
        set_profile.mark("acquisition");
        // Legacy comparison path: pack the tile set into one
        // atlas (tile column x at x * width, row y with the highest v on top)
        // and let MaterialVertexInputs map UVs into it (udim_scale and the
        // material UV offset, set below once every set is known). The backend
        // blits the mips; seams bleed at coarse levels. OVR_UDIM_ATLAS=0
        // keeps the layered set (rejected by the raster build).
        if(!sparse && udim_atlas_enabled() && loaded.layers>=1) {
            const int columns=loaded.layout.bounds[2],rows=loaded.layout.bounds[3];
            const auto role=request.role;
            int w=loaded.width,h=loaded.height;
            std::vector<std::vector<uint8_t>> tiles(size_t(loaded.layers));
            for(int layer=0;layer<loaded.layers;++layer)
                tiles[size_t(layer)].assign(loaded.pixels.begin()+size_t(layer)*w*h*4,
                                            loaded.pixels.begin()+size_t(layer+1)*w*h*4);
            while(size_t(columns)*w>kUdimAtlasEdge || size_t(rows)*h>kUdimAtlasEdge) {
                for(auto& tile:tiles) tile=ovgl::detail::udim_downsample(tile,w,h,role,request.srgb);
                w=std::max(1,w/2); h=std::max(1,h/2);
            }
            const size_t atlasWidth=size_t(columns)*w,atlasHeight=size_t(rows)*h;
            std::vector<uint8_t> atlas(atlasWidth*atlasHeight*4,0);
            for(int y=0;y<rows;++y) for(int x=0;x<columns;++x) {
                const int layer=y*columns+x;
                if(!(loaded.layout.valid[layer/32]&(uint32_t{1}<<(layer%32)))) continue;
                const size_t band=size_t(rows-1-y);
                for(int row=0;row<h;++row)
                    std::memcpy(atlas.data()+((band*h+row)*atlasWidth+size_t(x)*w)*4,
                                tiles[size_t(layer)].data()+size_t(row)*w*4,size_t(w)*4);
            }
            loaded.pixels=std::move(atlas);
            loaded.mips.clear();
            loaded.width=int(atlasWidth); loaded.height=int(atlasHeight);
            loaded.layers=1; loaded.mip_levels=1;
            g_udim_atlas_layouts[index]=loaded.layout;
            loaded.layout={};
        }
        g_texture_pixels[size_t(index)]=
            std::make_shared<const std::vector<uint8_t>>(std::move(loaded.pixels));
        g_texture_mips[size_t(index)]=
            std::make_shared<const std::vector<uint8_t>>(std::move(loaded.mips));
        auto& texture=g_textures[size_t(index)];
        texture.pixels=g_texture_pixels[size_t(index)]->data();
        texture.mips=g_texture_mips[size_t(index)]->data();
        texture.width=loaded.width; texture.height=loaded.height; texture.layers=loaded.layers;
        texture.mip_levels=loaded.mip_levels; texture.is_srgb=request.srgb; texture.udim=loaded.layout;
        texture.udim_lookup=sparse ? texture.pixels+size_t(loaded.width)*loaded.height*4*loaded.layers : nullptr;
        for(auto& material:g_materials) for(int slot=0;slot<8;++slot)
            if(material.tex_indices[slot]==index) material.udim[slot]=loaded.layout;
        set_profile.mark("publication");
        // logging: allow fprintf - Carb-free provider reports authored UDIM acquisition.
        std::fprintf(stderr,"[ovgl] UDIM loaded %zu tiles, %d layers, %dx%d: %s\n",
            request.coverage.tiles.size(),loaded.layers,loaded.width,loaded.height,request.pattern.c_str());
    }
    // Atlas UVs are a per-material map, so every textured slot of the
    // material must be an atlas of one tile rectangle. A material that mixes
    // in an ordinary texture or another rectangle keeps constants for its
    // UDIM slots instead. Resident UV (u, 1 - v) maps to the atlas as
    // ((u - u0) / columns, (1 - v + rows + v0 - 1) / rows).
    if(!g_udim_atlas_layouts.empty()) {
        size_t mapped=0,dropped=0;
        for(auto& material:g_materials) {
            std::optional<GpuUdimLayout> shared;
            bool mixed=false,any=false;
            for(int slot=0;slot<8;++slot) {
                const int texture=material.tex_indices[slot];
                if(texture<0) continue;
                if(emptyAtlasSets.contains(texture)) continue;
                const auto atlas=g_udim_atlas_layouts.find(texture);
                if(atlas==g_udim_atlas_layouts.end()) { mixed=true; continue; }
                any=true;
                if(shared && std::memcmp(shared->bounds,atlas->second.bounds,sizeof(shared->bounds))) mixed=true;
                shared=atlas->second;
            }
            if(!any) continue;
            const bool identity=std::all_of(std::begin(material.mdl_uv_transform),std::end(material.mdl_uv_transform),
                                            [](float value){return value==0;});
            if(mixed || !identity || material.v_flip) {
                for(int slot=0;slot<8;++slot)
                    if(g_udim_atlas_layouts.count(material.tex_indices[slot])) {
                        material.tex_indices[slot]=-1; material.udim[slot]={};
                    }
                ++dropped; continue;
            }
            const float columns=float(shared->bounds[2]),rows=float(shared->bounds[3]);
            material.udim_scale_u=columns; material.udim_scale_v=rows;
            material.mdl_uv_transform[0]=1; material.mdl_uv_transform[1]=1;
            material.mdl_uv_transform[2]=-float(shared->bounds[0])/columns;
            material.mdl_uv_transform[3]=(rows+float(shared->bounds[1])-1)/rows;
            for(auto& layout:material.udim) layout={};
            ++mapped;
        }
        // logging: allow fprintf - Carb-free provider reports the atlas mapping.
        std::fprintf(stderr,"[ovgl] UDIM atlas: %zu sets, %zu materials mapped, %zu mixed materials untextured\n",
            g_udim_atlas_layouts.size(),mapped,dropped);
        for(const auto& [index,layout]:g_udim_atlas_layouts) g_textures[size_t(index)].udim={};
    }
    if(!degraded.empty()) {
        std::map<std::string,size_t> reasons;
        for (const auto &[index, reason] : degraded) ++reasons[reason.substr(0, 200)];
        // logging: allow fprintf - Carb-free provider reports untextured UDIM sets.
        std::fprintf(stderr,"[ovgl] UDIM sets untextured (material constants): %zu\n",degraded.size());
        for(const auto& [reason,count]:reasons) std::fprintf(stderr,"[ovgl]   %zu: %s\n",count,reason.c_str());
    }
    return true;
}
} // namespace

extern "C" void ovgl_scene_set_prior_texture_bytes(size_t bytes) {
    g_previous_texture_snapshot_owners.clear();
    g_previous_texture_snapshot_bytes=bytes;
    g_texture_scene_budget_bytes=ovgl::detail::kDefaultTextureSceneBytes;
    g_udim_set_budget_bytes=ovgl::detail::kDefaultUdimSetBytes;
}

bool ovgl_scene_set_prior_texture_storage(const std::vector<OvglTextureBytes>& pixels,
                                          const std::vector<OvglTextureBytes>& mips, size_t budget, size_t set_budget) {
    if(!ovgl::detail::valid_texture_scene_budget(budget) ||
       !ovgl::detail::valid_udim_set_budget(set_budget)) {
        g_err="invalid scene texture memory budget"; return false;
    }
    std::string& failure=g_err; // never touch g_err in a handler (see api/error.h)
    try {
        std::vector<OvglTextureBytes> owners=pixels;
        owners.insert(owners.end(),mips.begin(),mips.end());
        g_previous_texture_snapshot_owners.swap(owners);
        g_previous_texture_snapshot_bytes=0;
        g_texture_scene_budget_bytes=budget;
        g_udim_set_budget_bytes=set_budget;
        return true;
    } catch(const std::bad_alloc&) {
        failure="retaining prior scene texture storage failed";
        return false;
    }
}

static int build_scene(const ovr::source::SceneReadContext& source_context, Scene* out,
                       std::vector<ovr::scene::SelectionIdentity>* identities, bool minimalMaterials = false,
                       const ovr::source::SceneReadContext* viewport_context = nullptr,
                       std::shared_ptr<ovr::materials::MaterialSystem>* materialSession = nullptr,
                       std::vector<ovr::materials::MaterialSlot>* materialSlots = nullptr
#ifdef OVR_BUILD_MDL
                       , ovr::materials::BackgroundMaterialScene* backgroundBake = nullptr
                       , bool specializedMaterials = true
#endif
                       , SceneAssemblyPlan* prepared = nullptr) {
#ifdef OVR_BUILD_MDL
    std::lock_guard materialLock(ovr::materials::materialPreparationMutex());
#endif
    ovr::detail::WallProfile wall("scene-build", source_context.readOrdinal());
    auto* stage = source_context.sourceStage();
    if (!stage || !out) { g_err = "null arg"; return 0; }
    if (prepared) {
        if (prepared->owner != stage || prepared->ordinal != source_context.readOrdinal() ||
            prepared->minimal != minimalMaterials || !source_context.hasSnapshot()) {
            g_err = "scene assembly plan does not match source/profile or was already consumed";
            return 0;
        }
        prepared->owner = nullptr; // Consume once, including failed build attempts.
    }
    auto read_context = source_context.indexedSnapshot();
    wall.mark("snapshot-index");
    /* A rebuild clears the texture registries below while a previous build's
     * decode jobs may still be writing into their (shared_ptr-kept) buffers,
     * and the memo can hand a not-yet-decoded buffer to this build. Barrier
     * first so every buffer this build can see is fully decoded or fresh. */
    join_texture_decodes();
    ovgl_scene_free(out);

    /* Textures live for the lifetime of the built scene: drop the previous set (and its
     * negative-cache entries) so a rebuild re-resolves against the current stage. */
    g_textures.clear();
    g_mdl_textures.clear();
    g_mdl_materials.clear(); g_mdl_shaders.clear();
    g_minimal_materials = minimalMaterials;
#ifdef OVR_BUILD_MDL
    g_prepared_mdl.clear();
    g_resolved_mdl.clear();
    g_direct_mdl.clear();
    g_direct_raster_mdl.clear();
    g_failed_direct_recipes.clear();
    g_reported_direct_failures.clear();
    g_program_collection=materialSlots!=nullptr && specializedMaterials;
    g_background_bake_collection=backgroundBake!=nullptr;
    g_deferred_texture_capture=false;
    g_deferred_material_textures.clear();
    g_capture_mdl_sources=backgroundBake && read_context.hasSnapshot();
    // Legacy direct collector calls own a temporary session. Provider renderers
    // retain theirs across rebuilds and share the SDK with overlapping users.
    std::shared_ptr<ovr::materials::MaterialSystem> temporarySession;
    g_mdl_session = materialSession ? materialSession : &temporarySession;
    g_mdl_system = g_mdl_session->get();
    struct MdlSceneGuard {
        ~MdlSceneGuard() {
            g_resolved_mdl.clear();
            g_direct_mdl.clear();
            g_direct_raster_mdl.clear();
            g_failed_direct_recipes.clear();
            g_reported_direct_failures.clear();
            g_program_collection=false;
            g_background_bake_collection=false;
            g_deferred_texture_capture=false;
            g_deferred_material_textures.clear();
            if(g_mdl_system && !g_capture_mdl_sources)
                g_mdl_system->endScene();
            g_capture_mdl_sources=false;
            g_mdl_system = nullptr;
            g_mdl_session = nullptr;
        }
    } mdlSceneGuard;
    if(g_mdl_system && !g_capture_mdl_sources)
        g_mdl_system->beginScene();
#endif
    g_texture_pixels.clear();
    g_texture_mips.clear();
    g_texture_index.clear();
    g_pending_udim.clear(); g_udim_index.clear(); g_udim_error.clear(); g_udim_atlas_layouts.clear();
    g_texture_reg.clear();
    g_texture_content_index.clear();
    g_skipped_texture_sources.clear();
    g_texture_decode_window_used = 0;
    g_texture_decodes = 0;
    /* Pipelined-upload scratch. The join above already barriered every decode
     * job that could still be running, so dropping the completion flags here
     * can never orphan a live one; the untaken list restarts with the fresh
     * registry. */
    g_decode_done_by_buffer.clear();
    g_texture_untaken.clear();
    // Keep entries whose pixels the renderer released after uploading them: a later build skips
    // their decode.
    std::erase_if(g_texture_decode_memo, [](const auto &entry) {
        return (entry.second.pixels.expired() || entry.second.mips.expired()) &&
               !g_resident_texture_identities.contains(
                   texture_decode_identity(entry.second.content));
    });

    /* Every prefetched value below belongs only to this sealed ordinal. Clear before discovery
     * as well as after the build so an earlier failed/aborted consumer cannot influence it. */
    batch_clear();
    material_summary().reset();
#ifdef OVR_BUILD_MDL
    g_mdl_scene_units=read_scalar(read_context,"/","usd-metadata:metersPerUnit",.01f);
#endif
    // Attached ingestion already acquired this census for the sealed source
    // step. Keep collection's owned copy, including prototype target remaps,
    // instead of repeating every public per-prototype enumeration call.
    if (const auto* instances = read_context.nativeInstances())
        g_native_instances = *instances;
    else if (!refresh_native_instances(stage)) return 0;

    // Ingestion already resolved namespace policy for represented source prims.
    // Other paths retain ordinary reads and a collection-local inheritance memo,
    // preserving logical opinions and the existing prototype fallback rules.
    InclusionMemo inclusion;
    const auto included = [&](const std::string& path) {
        if (const auto resolved = read_context.resolvedVisibility(path)) return *resolved;
        return inclusion.resolve(path, [&](const std::string& local_path) {
            InclusionMemo::Local local;
            // Both policy fields belong to the same logical prim. Resolve its
            // numeric identity once; unmapped reads must not use prototypes.
            std::optional<ovr::source::SceneReadContext> local_context;
            if (read_context.numericSnapshot())
                local_context.emplace(read_context.bindInstancePath(local_path, local_path));
            const auto& policy_source = local_context ? *local_context : read_context;
            const auto purpose = read_str_attr_unmapped(policy_source, local_path, "purpose");
            if (purpose == "default" || purpose == "render") local.purpose = true;
            else if (purpose == "guide" || purpose == "proxy") local.purpose = false;
            local.invisible = read_str_attr_unmapped(policy_source, local_path, "visibility") == "invisible";
            return local;
        }).included();
    };

    /* Collect graph roots without reading their attributes yet. GeomSubset material bindings
     * join the geometry/ancestor batch instead of doing one point query per subset. */
    g_subset_binding.clear();
    g_tex_bound = g_tex_unresolved = g_tex_failed = 0;
    g_tex_unresolved_example.clear();
    g_tex_failed_example.clear();
    auto census = prepared ? std::optional<SceneSchemaCensus>(std::move(prepared->schemas))
                           : collect_scene_schema_census(read_context);
    if (!census) return 0;
    if (read_context.numericSnapshot())
        read_context = read_context.withSourceIdentities(census->identities);
    auto subsets = std::move(census->subsets);
    auto prims = std::move(census->geometry);
    auto gaussian_prims = std::move(census->gaussians);
    g_material_child_shader = std::move(census->child_shaders);
    wall.mark("schema-census");
    // Nested attribution preserves the enclosing historical frontier timing.
    std::optional<ovr::detail::WallProfile> frontier_profile;
    frontier_profile.emplace("collection-frontiers", source_context.readOrdinal());

    // Only live reads need a prefetch frontier. A complete snapshot already
    // answers inherited and local attributes, including absence; constructing
    // millions of paths for its no-op prefetch wastes time and memory.
    std::vector<std::string> geometry_paths;
    if (!read_context.hasSnapshot()) {
        geometry_paths.reserve(prims.size() + gaussian_prims.size() + subsets.size());
        for (const auto& ps : prims) geometry_paths.push_back(ps.first);
        for (const auto& ps : gaussian_prims) geometry_paths.push_back(ps.first);
        {
            std::unordered_set<std::string> covered(geometry_paths.begin(), geometry_paths.end());
            const size_t n_geometry = geometry_paths.size();
            for (size_t p = 0; p < n_geometry; ++p) {
                std::string cur = geometry_paths[p];
                for (;;) {
                    const size_t slash = cur.rfind('/');
                    if (slash == std::string::npos || slash == 0) break;
                    cur.resize(slash);
                    if (!covered.insert(cur).second) break;
                    geometry_paths.push_back(cur);
                }
            }
        }
        for (const auto& subset : subsets) geometry_paths.push_back(subset.first);
    }
    frontier_profile->mark("geometry-paths");
    static const char* kGeometryAttrs[] = {
        "points", "faceVertexCounts", "faceVertexIndices", "normals", "primvars:normals",
        "primvars:st", "primvars:st:indices", "primvars:st_0", "primvars:st_0:indices",
        "primvars:st0", "primvars:st0:indices",
        "primvars:UVMap", "primvars:UVMap:indices", "primvars:uv", "primvars:uv:indices",
        "primvars:displayColor", "primvars:displayOpacity",
        "primvars:displayOpacity:indices", "primvars:displayOpacity:interpolation",
        "omni:fabric:worldMatrix", "worldMatrix",
        "material:binding",
        "skel:skeleton", "skel:joints", "primvars:skel:jointIndices",
        "primvars:skel:jointWeights", "primvars:skel:geomBindTransform",
        "doubleSided", "orientation", "purpose", "visibility",
        /* GeomSubset face partition: `indices` is the authored face list and
         * `elementType` qualifies it (only "face" partitions a Mesh). Batched
         * with the geometry paths so per-subset splitting costs no extra
         * point queries. */
        "indices", "elementType",
        "usd-schemas",
        "size", "radius", "height", "axis", "width", "length",
        "usd-stage-up-axis",
        "positions", "orientations", "scales", "opacities",
        "positionsh", "orientationsh", "scalesh", "opacitiesh",
        "radiance:sphericalHarmonicsDegree",
        "radiance:sphericalHarmonicsCoefficients",
        "radiance:sphericalHarmonicsCoefficientsh",
    };
    batch_prefetch_attributes(read_context, geometry_paths, kGeometryAttrs,
                              sizeof(kGeometryAttrs) / sizeof(kGeometryAttrs[0]));
    frontier_profile->mark("geometry-prefetch");

    auto partitions = prepared ? std::move(prepared->subsets)
                               : collect_scene_subsets(read_context, subsets);
    g_subset_binding = std::move(partitions.fallback_bindings);
    g_mesh_subsets = std::move(partitions.meshes);

    frontier_profile->mark("subset-partitions");
    /* Phase 2: walk only cached mesh/ancestor bindings, then prefetch terminal outputs once for
     * each distinct material. These maps are local to this build and never cross ordinals. */
    std::unordered_map<std::string, std::string> material_by_prim;
    std::vector<std::string> material_paths;
    std::unordered_set<std::string> distinct_materials;
    if (prepared) {
        material_by_prim = std::move(prepared->material_by_prim);
        // Terminal planning already deduplicated the bound materials. Do not
        // walk the potentially million-entry per-prim map a second time.
        material_paths.reserve(prepared->shader_by_material.size());
        for (const auto& [material, shader] : prepared->shader_by_material)
            material_paths.push_back(material);
    } else {
        material_by_prim.reserve(prims.size());
        MaterialBindingMemo material_bindings;
        for (const auto& prim : prims) {
            const std::string material = bound_material_path(read_context, prim.first, g_subset_binding, material_bindings);
            material_by_prim.emplace(prim.first, material);
            if (!material.empty() && distinct_materials.insert(material).second)
                material_paths.push_back(material);
        }
        /* A split mesh resolves its material from the SUBSET path, so those bindings
         * must join the same prefetch batch -- otherwise every per-subset draw would
         * fall back to the displayColor default and the split would buy nothing. */
        for (const auto& entry : g_mesh_subsets) {
            for (const MeshSubsetPartition& partition : entry.second) {
                const std::string material =
                    bound_material_path(read_context, partition.subset_path, g_subset_binding, material_bindings);
                material_by_prim.emplace(partition.subset_path, material);
                if (!material.empty() && distinct_materials.insert(material).second)
                    material_paths.push_back(material);
            }
        }
    }
    frontier_profile->mark("material-bindings");
    batch_prefetch_attributes(read_context, material_paths, kMaterialOutputAttrs,
                              sizeof(kMaterialOutputAttrs) / sizeof(kMaterialOutputAttrs[0]));
    frontier_profile->mark("material-outputs");

    /* A connection on an active Material can still point at an inactive shader. Gather every
     * authored context target, then batch its reserved existence metadata before selecting a
     * terminal. This preserves active-only population semantics without adding point reads. */
    std::vector<std::string> surface_candidates;
    std::unordered_set<std::string> distinct_surface_candidates;
    if (!prepared) for (const std::string& material : material_paths) {
        for (std::string candidate : material_shader_candidates(read_context, material)) {
            if (distinct_surface_candidates.insert(candidate).second)
                surface_candidates.push_back(std::move(candidate));
        }
    }
    static const char* kSurfaceCandidateAttrs[] = { "usd-prim-type" };
    frontier_profile->mark("terminal-candidates");
    batch_prefetch_attributes(read_context, surface_candidates, kSurfaceCandidateAttrs,
                              sizeof(kSurfaceCandidateAttrs) /
                                  sizeof(kSurfaceCandidateAttrs[0]));
    frontier_profile->mark("terminal-prefetch");

    std::unordered_map<std::string, std::string> shader_by_material;
    std::vector<std::string> shader_paths;
    std::unordered_set<std::string> distinct_shaders;
    if (prepared) shader_by_material = std::move(prepared->shader_by_material);
    else {
        shader_by_material.reserve(material_paths.size());
        for (const auto& material : material_paths)
            shader_by_material.emplace(material,
                material_shader_path(read_context, material, g_material_child_shader));
    }
    for (const auto& material : material_paths) {
        const auto& shader = shader_by_material.at(material);
        if (!shader.empty() && distinct_shaders.insert(shader).second)
            shader_paths.push_back(shader);
    }
    if (std::getenv("OVR_DEBUG_MDL_SOURCES")) {
        // Materials without a usable surface terminal render with display
        // color; material_shader_path reports only the first three.
        size_t missing = 0;
        for (const auto& material : material_paths) {
            if (!shader_by_material.at(material).empty()) continue;
            if (missing++ < 12) {
                std::string outputs;
                for (const char* output : kMaterialOutputAttrs) {
                    const std::string target = read_str_attr(read_context, material, output);
                    if (!target.empty()) outputs += std::string(" ") + output + "=" + target;
                }
                std::fprintf(stderr, "OVR material-terminal missing material=%s outputs:%s\n",
                             material.c_str(), outputs.empty() ? " <none readable>" : outputs.c_str());
            }
        }
        std::fprintf(stderr, "OVR material-terminals materials=%zu without-shader=%zu shaders=%zu\n",
                     material_paths.size(), missing, shader_paths.size());
        // A value other than "1" is a path substring: report how each matching
        // bound material resolved (at most 40).
        const std::string filter = std::getenv("OVR_DEBUG_MDL_SOURCES");
        if (filter != "1") {
            size_t reported = 0, matched = 0;
            for (const auto& material : material_paths) {
                if (material.find(filter) == std::string::npos) continue;
                ++matched;
                if (reported++ >= 40) continue;
                const auto& shader = shader_by_material.at(material);
                std::string outputs;
                for (const char* output : kMaterialOutputAttrs) {
                    const std::string target = read_str_attr(read_context, material, output);
                    if (!target.empty()) outputs += std::string(" ") + output + "=" + target;
                }
                std::fprintf(stderr,
                    "OVR material-terminal match material=%s shader=%s source=%s id=%s outputs:%s\n",
                    material.c_str(), shader.empty() ? "<none>" : shader.c_str(),
                    shader.empty() ? "" : read_asset_resolved(read_context, shader, "info:mdl:sourceAsset").c_str(),
                    shader.empty() ? "" : read_str_attr(read_context, shader, "info:id").c_str(),
                    outputs.empty() ? " <none readable>" : outputs.c_str());
            }
            std::fprintf(stderr, "OVR material-terminal filter=%s bound-materials-matching=%zu\n",
                         filter.c_str(), matched);
            // The same substring against geometry paths: what each matching
            // prim binds, and the raw relationship this reader sees for it.
            size_t prims_matched = 0;
            for (const auto& [prim, material] : material_by_prim) {
                if (prim.find(filter) == std::string::npos) continue;
                if (prims_matched++ >= 12) continue;
                std::string chain;
                std::string cursor = prim;
                for (int depth = 0; depth < 6 && cursor.size() > 1; ++depth) {
                    const std::string raw = read_str_attr(read_context, cursor, "material:binding");
                    chain += " [" + cursor.substr(cursor.rfind('/') + 1) + ": " +
                             (raw.empty() ? "-" : raw) + "]";
                    cursor.resize(cursor.rfind('/'));
                }
                std::fprintf(stderr,
                    "OVR material-binding prim=%s material=%s backing=%s chain:%s\n",
                    prim.c_str(), material.empty() ? "<none>" : material.c_str(),
                    native_instances_for(read_context).backing_path(prim).c_str(), chain.c_str());
            }
            std::fprintf(stderr, "OVR material-binding filter=%s prims-matching=%zu\n",
                         filter.c_str(), prims_matched);
        }
    }

    frontier_profile->mark("terminal-selection");
    /* Phase 3: prefetch every scalar, switch, asset, and direct connection consumed by the
     * supported PreviewSurface/MaterialX/MDL bridge. New fields remain correctness-safe: an
     * attribute omitted here simply takes the coverage-aware point-read fallback. */
    static const char* kShaderAttrs[] = {
        "inputs:diffuseColor", "inputs:metallic", "inputs:roughness", "inputs:ior",
        "inputs:opacity", "inputs:opacityThreshold", "inputs:emissiveColor",
        "inputs:normal", "inputs:occlusion",
        "inputs:clearcoat", "inputs:clearcoatRoughness", "inputs:useSpecularWorkflow",
        "inputs:specularColor", "info:id",
        "inputs:emission", "inputs:emission_luminance", "inputs:base_color", "inputs:base",
        "inputs:base_weight", "inputs:metalness", "inputs:base_metalness",
        "inputs:specular_roughness", "inputs:specular_IOR", "inputs:specular_ior",
        "inputs:geometry_opacity", "inputs:coat", "inputs:coat_weight", "inputs:coat_roughness",
        "inputs:emission_color", "inputs:transmission_color", "inputs:transmission_weight",
        "inputs:transmission", "info:mdl:sourceAsset", "inputs:diffuse_color_constant",
        "inputs:diffuse_tint", "inputs:metallic_constant", "inputs:reflection_roughness_constant",
        /* OmniPBR-family fingerprints: present on OmniPBR and its Base-library
         * wrappers, used to pick the 0.2 diffuse_color_constant default. */
        "inputs:albedo_add", "inputs:reflection_roughness_texture_influence",
        "inputs:metallic_texture_influence",
        "inputs:roughness_constant", "inputs:enable_emission", "inputs:emissive_color",
        "inputs:emissive_intensity", "inputs:emission_intensity", "inputs:enable_alpha",
        "inputs:enable_opacity", "inputs:alpha", "inputs:alpha_constant", "inputs:opacity_constant",
        "inputs:enable_alpha_cutout", "inputs:enable_opacity_cutout", "inputs:alpha_cutout_cutoff",
        "inputs:diffuse_texture", "inputs:enable_diffuse_texture", "inputs:normalmap_texture",
        "inputs:enable_normalmap_texture", "inputs:reflectionroughness_texture",
        "inputs:metallic_texture", "inputs:ORM_texture", "inputs:enable_ORM_texture",
        "inputs:orm_texture", "inputs:enable_orm_texture", "inputs:emissive_color_texture",
        "inputs:emissive_mask_texture", "inputs:ao_texture", "inputs:opacity_texture",
        "inputs:enable_opacity_texture", "inputs:AlbedoTexture", "inputs:BaseColor_Texture",
        "inputs:TextureSelection", "inputs:MainNormalInput", "inputs:MergeMapInput",
        /* Isaac MDL roughness remap + MDL bump strength + OmniGlass. */
        "inputs:RoughnessMin", "inputs:Roughness_Min", "inputs:roughnessMin",
        "inputs:roughness_min", "inputs:RoughnessMax", "inputs:Roughness_Max",
        "inputs:roughnessMax", "inputs:roughness_max", "inputs:Roughness",
        "inputs:normal_scale", "inputs:bump_factor", "inputs:bump_scale",
        "info:mdl:sourceAsset:subIdentifier", "inputs:glass_color", "inputs:glass_ior",
        "inputs:frosting_roughness",
        "inputs:diffuseColor.connect", "inputs:normal.connect", "inputs:roughness.connect",
        "inputs:metallic.connect", "inputs:emissiveColor.connect", "inputs:occlusion.connect",
        "inputs:opacity.connect",
    };
    batch_prefetch_attributes(read_context, shader_paths, kShaderAttrs,
                              sizeof(kShaderAttrs) / sizeof(kShaderAttrs[0]));
    frontier_profile->mark("shader-prefetch");

    /* Phase 4: prefetch direct texture nodes plus the exact active Apple normal remap consumed
     * above. This remains three fixed batched frontiers, not arbitrary MaterialX evaluation. */
    std::vector<std::string> texture_paths;
    std::vector<std::string> unknown_output_paths;
    std::vector<std::string> normal_roots;
    std::unordered_set<std::string> distinct_texture_paths;
    std::unordered_set<std::string> distinct_unknown_output_paths;
    std::unordered_set<std::string> distinct_normal_roots;
    for (const std::string& shader : shader_paths) {
        for (const TextureSlotDesc& desc : kTextureSlots) {
            const std::string target = texture_input_connection(read_context, shader, desc.input);
            const std::string node = connection_prim_path(target);
            if (node.empty()) continue;
            if (distinct_texture_paths.insert(node).second) texture_paths.push_back(node);
            if (texture_output_channel(target, -1) < 0 &&
                distinct_unknown_output_paths.insert(node).second)
                unknown_output_paths.push_back(node);
            if (desc.slot == TEX_NORMAL && distinct_normal_roots.insert(node).second)
                normal_roots.push_back(node);
        }
    }
    frontier_profile->mark("texture-edges");
    static const char* kTextureImageAttrs[] = {
        "inputs:file", "inputs:sourceColorSpace", "inputs:scale", "inputs:bias",
    };
    static const char* kTextureNodeIdAttrs[] = { "info:id" };
    static const char* kTextureArithmeticAttrs[] = {
        "info:id", "inputs:in1.connect", "inputs:in2", "inputs:in2.connect",
    };
    batch_prefetch_attributes(read_context, texture_paths, kTextureImageAttrs,
                              sizeof(kTextureImageAttrs) /
                                  sizeof(kTextureImageAttrs[0]));
    /* Only outputs:out-style edges need their leaf ID to derive scalar-channel semantics. */
    batch_prefetch_attributes(read_context, unknown_output_paths, kTextureNodeIdAttrs,
                              sizeof(kTextureNodeIdAttrs) /
                                  sizeof(kTextureNodeIdAttrs[0]));
    frontier_profile->mark("texture-prefetch");

    std::vector<std::string> unresolved_normal_roots;
    for (const std::string& root : normal_roots) {
        if (read_asset_resolved(read_context, root, "inputs:file").empty())
            unresolved_normal_roots.push_back(root);
    }
    batch_prefetch_attributes(read_context, unresolved_normal_roots,
                              kTextureArithmeticAttrs,
                              sizeof(kTextureArithmeticAttrs) /
                                  sizeof(kTextureArithmeticAttrs[0]));
    frontier_profile->mark("normal-roots");

    std::vector<std::string> multiply_paths;
    std::unordered_set<std::string> distinct_multiply_paths;
    for (const std::string& root : unresolved_normal_roots) {
        std::string multiply;
        if (exact_texture_arithmetic_input(read_context, root, "ND_subtract_vector3FA", 1.0f, multiply) &&
            distinct_multiply_paths.insert(multiply).second)
            multiply_paths.push_back(std::move(multiply));
    }
    batch_prefetch_attributes(read_context, multiply_paths, kTextureArithmeticAttrs,
                              sizeof(kTextureArithmeticAttrs) /
                                  sizeof(kTextureArithmeticAttrs[0]));
    frontier_profile->mark("normal-subtract");

    std::vector<std::string> image_paths;
    std::unordered_set<std::string> distinct_image_paths;
    for (const std::string& multiply : multiply_paths) {
        std::string image;
        if (exact_texture_arithmetic_input(read_context, multiply, "ND_multiply_vector3FA", 2.0f, image) &&
            distinct_image_paths.insert(image).second)
            image_paths.push_back(std::move(image));
    }
    batch_prefetch_attributes(read_context, image_paths, kTextureImageAttrs,
                              sizeof(kTextureImageAttrs) /
                                  sizeof(kTextureImageAttrs[0]));
    batch_prefetch_attributes(read_context, image_paths, kTextureNodeIdAttrs,
                              sizeof(kTextureNodeIdAttrs) /
                                  sizeof(kTextureNodeIdAttrs[0]));
    frontier_profile->mark("normal-multiply");
    if (frontier_profile->enabled())
        std::fprintf(stderr,
            "OVR collection-frontiers geometry-paths=%zu subsets=%zu bindings=%zu materials=%zu terminals=%zu shaders=%zu textures=%zu normal-roots=%zu\n",
            geometry_paths.size(), subsets.size(), material_by_prim.size(),
            material_paths.size(), surface_candidates.size(), shader_paths.size(),
            texture_paths.size(), normal_roots.size());
    frontier_profile.reset();
    wall.mark("attribute-frontiers");
    int authored_up_axis = 2;
    const auto accept_axis = [&](const std::string& axis) {
        if (axis == "Y" || axis == "y") { authored_up_axis = 1; return true; }
        if (axis == "Z" || axis == "z") { authored_up_axis = 2; return true; }
        return false;
    };
    // Stage metadata is independent of mesh count. This untagged uint64 is
    // a token, never a path ID; preserve token-only decoding. Producers that
    // do not populate requested metadata retain the per-prim compatibility
    // path, including the Z default when neither representation is available.
    bool root_axis = false;
    std::vector<uint8_t> axis_row;
    if (read_attr_host(read_context, "/", "usd-metadata:upAxis", axis_row) &&
        axis_row.size() == sizeof(uint64_t)) {
        uint64_t token = 0;
        std::memcpy(&token, axis_row.data(), sizeof(token));
        root_axis = accept_axis(resolve_token_id(stage, token));
    }
    size_t axis_rows = 0;
    if (!root_axis) {
        for (const auto& prim : prims) {
            ++axis_rows;
            if (accept_axis(read_str_attr(read_context, prim.first, "usd-stage-up-axis"))) break;
        }
    }
    if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr, "OVR stage-axis root=%u fallback-rows=%zu axis=%d\n",
                     unsigned(root_axis), axis_rows, authored_up_axis);

    wall.mark("stage-up-axis");
#ifdef OVR_BUILD_MDL
    // Resolve bound shaders once and prepare in bounded transactions. Scene
    // assembly consumes retained records; texture registration stays in draw order.
    std::unordered_set<std::string> neededMdlShaders;
    // Snapshot background capture discovers the actually used shaders while
    // assembling meshes, then captures their inputs from backgroundSlots.
    // It never consumes this synchronous preparation set. Do not traverse all
    // bindings or prewarm inclusion for an otherwise discarded result.
    if (!g_capture_mdl_sources) {
        for (const auto& [path, material] : material_by_prim) {
            const auto shader=shader_by_material.find(material);
            if (shader==shader_by_material.end() || neededMdlShaders.count(shader->second))
                continue;
            if (!included(path)) continue;
            neededMdlShaders.insert(shader->second);
        }
    }
    wall.mark("mdl-needed-shaders");
    if (!g_capture_mdl_sources && !neededMdlShaders.empty()) {
        // The directories of local modules anchor the search for modules the
        // stage names only by URL (MaterialSystem::setModuleMirrorHints).
        std::vector<std::string> moduleDirectories;
        std::unordered_set<std::string> seenDirectories;
        bool remote = false;
        for (const auto& shader : shader_paths) {
            if (!neededMdlShaders.count(shader)) continue;
            const std::string module =
                read_asset_resolved(read_context, shader, "info:mdl:sourceAsset");
            if (module.find("://") != std::string::npos) { remote = true; continue; }
            const size_t slash = module.find_last_of('/');
            if (module.empty() || module[0] != '/' || slash == 0) continue;
            std::string directory = module.substr(0, slash);
            if (seenDirectories.insert(directory).second)
                moduleDirectories.push_back(std::move(directory));
        }
        if (remote && !g_mdl_system) g_mdl_system = &mdl_system();
        if (g_mdl_system) g_mdl_system->setModuleMirrorHints(moduleDirectories);
        if (std::getenv("OVR_DEBUG_MDL_SOURCES")) {
            // Which module every bound shader names, as this reader sees it:
            // a material that never reaches the MDL path leaves no other trace.
            std::map<std::string, std::pair<size_t, std::string>> modules;
            for (const auto& shader : shader_paths) {
                std::string module =
                    read_asset_resolved(read_context, shader, "info:mdl:sourceAsset");
                if (module.empty()) {
                    const std::string id = read_str_attr(read_context, shader, "info:id");
                    module = "<no MDL source> info:id=" + (id.empty() ? "<none>" : id);
                }
                if (!neededMdlShaders.count(shader)) module += " (not bound to included geometry)";
                auto& entry = modules[module];
                if (!entry.first++) entry.second = shader;
            }
            for (const auto& [module, entry] : modules)
                std::fprintf(stderr, "OVR MDL source-asset shaders=%zu module=%s example=%s\n",
                             entry.first, module.c_str(), entry.second.c_str());
        }
    }
    std::vector<ovr::mdl::MaterialSource> mdlSources;
    std::vector<std::string> mdlShaderPaths;
    mdlSources.reserve(neededMdlShaders.size());
    mdlShaderPaths.reserve(neededMdlShaders.size());
    for (const auto& shader : shader_paths) {
        if (g_capture_mdl_sources) break;
        if (!neededMdlShaders.count(shader)) continue;
        if (read_asset_resolved(read_context,shader,"info:mdl:sourceAsset").empty()) continue;
        if (!g_mdl_system) g_mdl_system=&mdl_system();
        try {
            auto source=resolve_mdl_material(read_context,shader);
            mdlShaderPaths.push_back(shader);
            mdlSources.push_back(std::move(source));
        } catch (const std::exception&) {
            // Preserve lazy errors for shaders of empty/invalid geometry.
            // If assembly uses this shader, normal resolution reports it.
        }
    }
    ovr::materials::reportMdlSourceProfile();
    wall.mark("mdl-source-resolution");
    if (!mdlSources.empty()) {
        g_mdl_system->setSceneUnits(g_mdl_scene_units);
        if(g_program_collection && !g_background_bake_collection) {
            // Keep failure isolation: a shader that only belongs to empty
            // geometry must not prevent usable materials from loading.
            auto rememberUnsupported = [](const ovr::mdl::MaterialSource& source) {
                try {
                    g_failed_direct_recipes.insert(
                        ovr::materials::MaterialSystem::key(source));
                } catch(const std::bad_alloc&) { throw; }
                catch(const std::exception&) { /* A later used path retries. */ }
            };
            if(g_minimal_materials) {
                auto programs=g_mdl_system->prewarmDiffusePrograms(
                    mdlSources,initial_mdl_image_dimension());
                for(size_t i=0;i<programs.size();++i)
                    if(programs[i])
                        g_direct_mdl.emplace(mdlShaderPaths[i],std::move(programs[i]));
                    else
                        rememberUnsupported(mdlSources[i]);
            } else {
                auto programs=g_mdl_system->prewarmRasterPrograms(
                    mdlSources,initial_mdl_image_dimension());
                for(size_t i=0;i<programs.size();++i)
                    if(programs[i])
                        g_direct_raster_mdl.emplace(mdlShaderPaths[i],std::move(programs[i]));
                    else
                        rememberUnsupported(mdlSources[i]);
            }
        } else if(!g_background_bake_collection) {
            g_mdl_system->setMinimalShading(g_minimal_materials);
            GpuMaterialParams defaults;
            default_material(&defaults);
            g_mdl_system->prepareBatch(mdlSources,defaults);
        }
        // The prewarm batch borrows these sources until it returns. Transfer
        // them into the build-local shader memo afterward instead of copying
        // every argument graph before prewarming the same records.
        g_resolved_mdl.reserve(g_resolved_mdl.size()+mdlSources.size());
        for(size_t i=0;i<mdlSources.size();++i)
            g_resolved_mdl.emplace(mdlShaderPaths[i],std::move(mdlSources[i]));
    }
#endif

    wall.mark("material-programs");
    std::vector<SceneMesh> meshes;
    std::map<std::string, std::string, std::less<>> subset_transform_sources;
    meshes.reserve(prims.size());
    std::vector<SceneGaussianField> gaussian_fields;
    gaussian_fields.reserve(gaussian_prims.size());
    // Coordinate/material validation can fail after earlier meshes were
    // assembled. Until ownership moves into Scene, retire those raw payloads
    // on every exception/early return instead of leaking a partial rebuild.
    struct PendingGeometry {
        std::vector<SceneMesh>& meshes;
        std::vector<SceneGaussianField>& fields;
        bool transferred = false;
        ~PendingGeometry() {
            // References must retire before their immutable geometry owners,
            // including an exception during a partially collected scene.
            for (size_t i = meshes.size(); i-- > 0;) {
                auto& mesh = meshes[i];
                const auto* owner = mesh.prototype_idx >= 0 && size_t(mesh.prototype_idx) < i
                    ? &meshes[size_t(mesh.prototype_idx)] : nullptr;
                release_scene_mesh_payload(mesh, owner);
            }
            for (auto& field : fields) release_gaussian_field(field);
            if (!transferred) g_materials.clear();
            batch_clear();
        }
    } pending_geometry{meshes, gaussian_fields};
    g_materials.clear();
    std::unordered_map<std::string, MaterialCoordinates> coordinates_by_shader;
    const auto coordinates_for_shader = [&](const std::string& shader) -> const MaterialCoordinates& {
        const auto [entry, inserted] = coordinates_by_shader.try_emplace(shader);
        if (inserted) entry->second = material_coordinates(read_context, shader, minimalMaterials);
        // Collections without material records (builds without MDL, such as WebAssembly) cannot
        // publish a lookup transform per texture. They bake one transform into the material's UVs
        // (publish_material); textures whose own transform differs from it share that one.
        if (inserted && !materialSlots && entry->second.transformed()) {
            const TextureAffine *first = nullptr;
            for (const auto &texture : entry->second.textures)
                if (texture.affine) {
                    if (first && *first != *texture.affine) {
                        std::fprintf(stderr,
                                     "OVR warning: textures of %s have different coordinate "
                                     "transforms; they share "
                                     "one without material records\n",
                                     shader.c_str());
                        break;
                    }
                    first = &*texture.affine;
                }
        }
        return entry->second;
    };
    const auto uv_for_shader = [&](const std::string& shader) -> const std::string& {
        return coordinates_for_shader(shader).primvar;
    };
#ifdef OVR_BUILD_MDL
    std::unordered_map<std::string, std::shared_ptr<const ovr::materials::CollectedMaterialRecord>> direct_records;
    auto prepare_material_slot = [&](const std::string& shader,
                                     const GpuMaterialParams& material) {
        ovr::materials::MaterialSlot slot;
        if (!materialSlots) return slot;
        if (g_minimal_materials) {
            const auto program = g_direct_mdl.find(shader);
            if(program != g_direct_mdl.end())
                slot.program = program->second;
            else if(g_mdl_shaders.count(shader) && !g_background_bake_collection)
                throw std::logic_error("Resolved diffuse MDL material has no retained program");
        } else {
            const auto program = g_direct_raster_mdl.find(shader);
            if(program != g_direct_raster_mdl.end())
                slot.rasterProgram = program->second;
        }
        if (!g_mdl_shaders.count(shader)) {
            const auto [entry, inserted] = direct_records.try_emplace(shader);
            if (inserted) entry->second = direct_material_record(
                read_context, shader, coordinates_for_shader(shader), material);
            slot.collected = entry->second;
        }
        slot.blending = material.opacity < 1.f || material.base_color[3] < 1.f ||
                        material.tex_indices[6] >= 0;
        if(g_background_bake_collection && g_minimal_materials && g_mdl_shaders.count(shader))
            slot.blending=false; // Provisional records use opaque defaults.
        return slot;
    };
#endif
    /* A package can contain many textures. Keep exactly one immutable archive
     * snapshot for this build instead of reopening and rereading the whole USDZ
     * for every image; decoded pixels remain in the existing per-build stores. */
    ovgl::detail::UsdzArchiveCache usdz_archives;
    /* Resolved-material memo for THIS build, keyed by shader-prim path (see the call site). */
    std::unordered_map<std::string, GpuMaterialParams> material_cache;
#ifdef OVR_BUILD_MDL
    std::vector<std::pair<std::string,uint32_t>> backgroundSlots;
#endif
    // A resolved shader already has one set of parameters per collection.
    // Publish one slot for that identity too, rather than duplicating its
    // records and background completion targets for every placement.
    // Literal fallbacks can also share identical immutable parameters. Prim
    // edits rebuild these bindings, splitting changed values into another slot.
    std::unordered_map<std::string, int> resolved_material_slots;
    std::unordered_multimap<size_t, int> literal_material_slots;
    size_t reused_material_slots = 0, reused_literal_slots = 0;
    const auto publish_material = [&](const std::string &shader, const GpuMaterialParams &source,
                                      bool resolved) {
        GpuMaterialParams material = source;
        // Without material records, the material's UVs carry its textures' coordinate transform:
        // the diffuse texture's, else the first transformed texture's (MaterialVertexInputs).
        if (!materialSlots && !shader.empty() && !material.uv_affine_set &&
            read_asset_resolved(read_context, shader, "info:mdl:sourceAsset").empty()) {
            const auto &coordinates = coordinates_for_shader(shader);
            const auto &diffuse = coordinates.textures[TEX_DIFFUSE_COLOR].affine;
            const TextureAffine *affine = diffuse ? &*diffuse : nullptr;
            for (const auto &texture : coordinates.textures)
                if (!affine && texture.affine) affine = &*texture.affine;
            if (affine) {
                material.uv_affine_set = 1;
                for (int row = 0; row < 2; ++row)
                    for (int column = 0; column < 3; ++column)
                        material.uv_affine[row * 3 + column] = (*affine)[row][column];
            }
        }
        const bool share = resolved && !shader.empty();
        if (share) {
            const auto found = resolved_material_slots.find(shader);
            if (found != resolved_material_slots.end()) {
                ++reused_material_slots;
                return found->second;
            }
        }
        bool literal = !resolved && !g_mdl_shaders.count(shader);
#ifdef OVR_BUILD_MDL
        auto slot = prepare_material_slot(shader, material);
        literal = literal && !slot.program && !slot.rasterProgram && !slot.collected &&
            !slot.resident && !slot.common.bindings && !slot.common.kind &&
            slot.uvTransform == std::array<float, 4>{1, 1, 0, 0};
#endif
        size_t literal_hash = 0;
        if (literal) {
            // Fallback parameters are initialized by default_material before
            // display color/opacity overrides. Compare every byte, including
            // texture and coverage fields; a hash collision never merges values.
            // Store indices, not pointers into the growing material vector.
            literal_hash = std::hash<std::string_view>{}({
                reinterpret_cast<const char*>(&material), sizeof(material)});
            const auto [first, last] = literal_material_slots.equal_range(literal_hash);
            for (auto found = first; found != last; ++found)
                if (std::memcmp(&g_materials[size_t(found->second)], &material, sizeof(material)) == 0) {
                    ++reused_literal_slots;
                    return found->second;
                }
        }
        const int index = int(g_materials.size());
        g_materials.push_back(material);
#ifdef OVR_BUILD_MDL
        if (materialSlots) materialSlots->push_back(std::move(slot));
        if (backgroundBake && g_mdl_shaders.count(shader))
            backgroundSlots.emplace_back(shader, uint32_t(index));
#endif
        if (g_mdl_shaders.count(shader)) g_mdl_materials.insert(index);
        if (share) resolved_material_slots.emplace(shader, index);
        if (literal) literal_material_slots.emplace(literal_hash, index);
        return index;
    };
    /* kit-ovlibs divergence (shading round 1): shaders that resolved to a path
     * but served ZERO readable inputs this build — memoised so every other
     * mesh sharing the phantom shader skips straight to its displayColor
     * fallback instead of re-running the whole read_material miss. */
    std::unordered_set<std::string> unresolved_shader_cache;
    // Without a skeleton relationship anywhere in the complete source, no
    // mesh (including a native prototype) can inherit a skinning binding.
    // Live sources and any recorded relationship retain the ordinary evaluator.
    const bool may_have_skinning = read_context.mayHaveAttribute("skel:skeleton");
    ovr::scene::UsdSkelDeformer skel_deformer(
        [&](const std::string& prim_path, const std::string& attribute,
            std::vector<uint8_t>& bytes) {
            if (!read_attr_host(read_context, prim_path, attribute, bytes))
                return false;
            /* Official ID columns (P1.3): the skel string attributes now carry
             * u64 token/path ids; the deformer's own decoders expect the
             * legacy NUL-separated UTF-8 rows, so translate here (numeric
             * attrs are untouched — gated by name).
             *
             * Token ids and path ids are SEPARATE handle spaces in the same
             * dictionary, and both are small sequential counters, so the
             * ATTRIBUTE — not a successful resolution — must pick the space.
             * `joints` / `skel:joints` are VtArray<TfToken> columns
             * (SEMANTIC_TOKEN_ID, ovpopulation serialize_value) and decode
             * token-ONLY; `skel:skeleton` / `skel:animationSource` are
             * relationship targets and keep the path-first decode. Decoding
             * the joint tokens path-first returned unrelated prim paths,
             * collapsing the joint hierarchy (every joint parentless), which
             * drew every mesh bound to a depth>=2 joint without its ancestor
             * joints' transforms. */
            static const std::unordered_set<std::string> kSkelTokenAttrs = {
                "joints", "skel:joints"};
            static const std::unordered_set<std::string> kSkelPathAttrs = {
                "skel:skeleton", "skel:animationSource"};
            const bool is_token_attr = kSkelTokenAttrs.count(attribute) != 0;
            if ((is_token_attr || kSkelPathAttrs.count(attribute)) &&
                !bytes.empty() && bytes.size() % 8 == 0) {
                std::vector<uint8_t> decoded;
                bool all = true;
                for (size_t off = 0; off < bytes.size(); off += 8) {
                    uint64_t v = 0;
                    std::memcpy(&v, bytes.data() + off, 8);
                    const std::string sv = is_token_attr
                        ? resolve_token_id(stage, v)
                        : resolve_u64_id(stage, v, 0);
                    if (sv.empty()) { all = false; break; }
                    decoded.insert(decoded.end(), sv.begin(), sv.end());
                    decoded.push_back('\0');
                }
                if (all) bytes = std::move(decoded);
            }
            return true;
        });
    /* Resolve one material slot for an arbitrary bound prim path, reusing this
     * build's shader memos. The mesh loop below resolves its own material inline
     * (it also feeds displayColor fallbacks and the OVGL_DEBUG_MATERIALS line);
     * this is the same resolution for a GeomSubset path, where the only input is
     * the binding and the mesh's displayColor fallback. */
    const auto shader_for_binding = [&](const std::string& path) -> std::string {
        const auto material = material_by_prim.find(path);
        if (material == material_by_prim.end()) return {};
        const auto shader = shader_by_material.find(material->second);
        return shader == shader_by_material.end() ? std::string{} : shader->second;
    };
    const bool profile_mesh_assembly = std::getenv("OVR_PROFILE_MESH_ASSEMBLY") != nullptr;
    using MeshClock = std::chrono::steady_clock;
    const auto mesh_ms = [](MeshClock::duration duration) {
        return std::chrono::duration<double, std::milli>(duration).count();
    };
    double shader_evaluation_ms = 0, fallback_opacity_ms = 0;
    size_t shader_evaluations = 0, fallback_opacity_reads = 0;
    const auto evaluate_shader = [&](const ovr::source::SceneReadContext& context,
                                     const std::string& shader, GpuMaterialParams* material,
                                     float color[3]) {
        const auto started = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        const bool resolved = read_material(context, shader, material, color, usdz_archives);
        if (profile_mesh_assembly) {
            shader_evaluation_ms += mesh_ms(MeshClock::now() - started);
            ++shader_evaluations;
        }
        return resolved;
    };
    DisplayOpacityReader display_opacity(read_context);
    const auto fallback_opacity = [&](const std::string& path) {
        const auto started = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        const float opacity = display_opacity.read(path);
        if (profile_mesh_assembly) {
            fallback_opacity_ms += mesh_ms(MeshClock::now() - started);
            ++fallback_opacity_reads;
        }
        return opacity;
    };
    auto resolve_bound_material_index = [&](const std::string& bound_prim_path,
                                            float fallback_color[3]) -> int {
        GpuMaterialParams subset_material;
        const std::string shader_key = shader_for_binding(bound_prim_path);
        bool resolved = false;
        const auto memo = shader_key.empty() ? material_cache.end() : material_cache.find(shader_key);
        if (memo != material_cache.end()) {
            resolved = true;
            subset_material = memo->second;
        } else if (!shader_key.empty() && !unresolved_shader_cache.count(shader_key) &&
                   evaluate_shader(read_context, shader_key, &subset_material, fallback_color)) {
            resolved = true;
            if (!shader_key.empty()) material_cache.emplace(shader_key, subset_material);
        } else {
            if (!shader_key.empty()) unresolved_shader_cache.insert(shader_key);
            default_material(&subset_material);
            subset_material.base_color[0] = fallback_color[0];
            subset_material.base_color[1] = fallback_color[1];
            subset_material.base_color[2] = fallback_color[2];
            subset_material.opacity = fallback_opacity(bound_prim_path);
        }
        return publish_material(shader_key, subset_material, resolved);
    };
    double mesh_pump_ms = 0.0, mesh_policy_ms = 0.0, mesh_geometry_ms = 0.0,
           mesh_color_ms = 0.0, mesh_resolve_ms = 0.0,
           mesh_slot_ms = 0.0, mesh_transform_ms = 0.0,
           mesh_payload_ms = 0.0;
    double mesh_inputs_ms = 0.0, mesh_coordinates_ms = 0.0,
           mesh_skinning_ms = 0.0, mesh_triangulation_ms = 0.0,
           mesh_sharing_lookup_ms = 0.0;
    double payload_reference_ms = 0.0, payload_partition_ms = 0.0,
           payload_boundary_ms = 0.0, payload_copy_ms = 0.0,
           payload_make_ms = 0.0, payload_cache_ms = 0.0;
    double reference_material_ms = 0.0, reference_record_ms = 0.0,
           reference_policy_ms = 0.0, reference_publish_ms = 0.0;
    size_t reference_parts = 0;
    MeshPreparationMetrics mesh_preparation_metrics;
    const auto payload_clock = [&] {
        return profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
    };
    const auto payload_elapsed = [&](MeshClock::time_point start, double& total) {
        if (profile_mesh_assembly) total += mesh_ms(MeshClock::now() - start);
    };
    size_t profiled_meshes = 0;
    struct PreparedGeometry {
        // A negative mesh records an empty subset's material resolution. A
        // negative partition selects the mesh/remainder binding instead.
        struct Part { int mesh; int partition; };
        std::vector<Part> parts;
        ovgl::detail::MeshSourceDiagnostics diagnostics;
        size_t uv_count{};
    };
    struct CollectedMeshGeometry {
        ovr::provider::MeshConversionResult converted;
        std::string uv_source;
        std::vector<int> face_counts;
        std::optional<GeometryInputKey> key;
        const PreparedGeometry* shared = nullptr;
    };
    GeometryInputCache<PreparedGeometry> prepared_geometry;
    const auto conversion_settings = ovr::provider::mesh_conversion_settings();
    size_t shared_placements = 0, avoided_vertices = 0, avoided_indices = 0;
    size_t unique_payload_bytes = 0, logical_payload_bytes = 0;
    size_t unique_vertices = 0, unique_indices = 0;
    const auto report_mesh_progress = [&] {
        std::fprintf(stderr,
            "OVR mesh-progress processed=%zu emitted=%zu prepared=%zu shared=%zu unique-payload-bytes=%zu logical-payload-bytes=%zu unique-vertices=%zu unique-indices=%zu geometry-ms=%.3f payload-ms=%.3f\n",
            profiled_meshes, meshes.size(), prepared_geometry.size(), shared_placements,
            unique_payload_bytes, logical_payload_bytes, unique_vertices, unique_indices,
            mesh_geometry_ms, mesh_payload_ms);
    };
    // Serial publication owns material-slot order, subset splitting and shared
    // mesh indices. Conversion may be scheduled independently; this phase may not.
    const auto publish_mesh = [&](const ovr::source::SceneReadContext& mesh_context,
                                  const std::string& path, const std::string& shader_key,
                                  bool beauty_visible, CollectedMeshGeometry& geometry,
                                  double geometry_elapsed_ms) {
        auto& P = geometry.converted.points;
        auto& N = geometry.converted.normals;
        auto& UV = geometry.converted.texcoords;
        auto& point_indices = geometry.converted.indices;
        auto& source_diagnostics = geometry.converted.diagnostics;
        auto& split_face_counts = geometry.face_counts;
        auto& geometry_key = geometry.key;
        const auto* shared_geometry = geometry.shared;
        const auto& uv_source = geometry.uv_source;
        if (P.empty() && !shared_geometry) return;
        const auto mesh_geometry_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};

        float color[3] = { 0.7f, 0.7f, 0.7f }; int has_color = 0;
        std::vector<uint8_t> col;
        if (read_attr_host(mesh_context, path, "primvars:displayColor", col) &&
            col.size() >= 3 * sizeof(float)) {
            const float* c = (const float*)col.data();
            color[0]=c[0]; color[1]=c[1]; color[2]=c[2]; has_color = 1;
        }
        /* Per-point displayColor (vertex/varying interpolation, one colour per
         * source point, unindexed): converted vertices copy their source
         * point's position exactly, so each one finds its colour by position
         * (core/geometry/display_color). Other interpolations keep the first
         * colour as a constant. */
        std::unordered_map<std::array<uint32_t, 3>, std::array<float, 3>, PositionBitsHash> point_colors;
        if (has_color && col.size() % (3 * sizeof(float)) == 0 && col.size() > 3 * sizeof(float)) {
            const auto interpolation = read_str_attr(mesh_context, path, "primvars:displayColor:interpolation");
            std::vector<uint8_t> indexed, points;
            if ((interpolation == "vertex" || interpolation == "varying") &&
                !read_attr_host(mesh_context, path, "primvars:displayColor:indices", indexed) &&
                read_attr_host(mesh_context, path, "points", points) &&
                points.size() == col.size()) {
                const size_t count = col.size() / (3 * sizeof(float));
                point_colors.reserve(count);
                for (size_t i = 0; i < count; ++i) {
                    std::array<uint32_t, 3> key;
                    std::array<float, 3> value;
                    std::memcpy(key.data(), points.data() + i * 12, 12);
                    std::memcpy(value.data(), col.data() + i * 12, 12);
                    point_colors.emplace(key, value);
                }
            }
        }
        const auto attach_point_colors = [&](SceneMesh& mesh) {
            if (point_colors.empty() || !mesh.positions || mesh.nvertices <= 0 || mesh.colors) return;
            mesh.colors = static_cast<float*>(std::malloc(size_t(mesh.nvertices) * 3 * sizeof(float)));
            if (!mesh.colors) throw std::bad_alloc();
            for (int v = 0; v < mesh.nvertices; ++v) {
                std::array<uint32_t, 3> key;
                std::memcpy(key.data(), mesh.positions + size_t(v) * 3, 12);
                const auto found = point_colors.find(key);
                std::copy_n(found != point_colors.end() ? found->second.data() : color, 3,
                            mesh.colors + size_t(v) * 3);
            }
        };
        const auto mesh_color_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        /* PBR material: a bound UsdPreviewSurface/MDL shader drives base/metallic/roughness;
         * else a default material whose base color is the displayColor. Resolved
         * shader identities and identical literal fallback values share slots.
         *
         * The graph inputs above were batched at this ordinal. Memoise the final resolved
         * material by shader identity as well (the graph is shared; only the mesh's own
         * displayColor fallback differs, and that applies only when there is no material). */
        GpuMaterialParams mat;
        /* kit-ovlibs divergence (shading round 1): read_material now reports
         * whether ANY shader attribute was actually read; a shader path with
         * nothing readable behind it is UNRESOLVED, so the displayColor-tinted
         * default below applies instead of overriding authored color with the
         * flat 0.62 grey default. */
        bool material_resolved = false;
        auto mc = shader_key.empty() ? material_cache.end() : material_cache.find(shader_key);
        if (mc != material_cache.end()) {
            mat = mc->second;
            has_color = 1;
            material_resolved = true;
        } else if (!shader_key.empty() && !unresolved_shader_cache.count(shader_key) &&
                   evaluate_shader(mesh_context, shader_key, &mat, color)) {
            has_color = 1;
            material_resolved = true;
            if (!shader_key.empty()) material_cache.emplace(shader_key, mat);
        } else {
            if (!shader_key.empty()) unresolved_shader_cache.insert(shader_key);
            default_material(&mat);
            mat.base_color[0]=color[0]; mat.base_color[1]=color[1]; mat.base_color[2]=color[2];
            if (!point_colors.empty() && !shared_geometry) {
                mat.base_color[0]=mat.base_color[1]=mat.base_color[2]=1.f;
                mat.use_vertex_color=1;
            }
            mat.opacity = fallback_opacity(path);
        }
        const auto mesh_resolve_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        const int mat_idx = publish_material(shader_key, mat, material_resolved);
        {
            const auto bound_material = material_by_prim.find(path);
            material_summary().mesh(bound_material != material_by_prim.end() &&
                                        !bound_material->second.empty(),
                                    material_resolved);
        }
        const auto mesh_slot_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        /* Debug aid (OVGL_DEBUG_MATERIALS=1): one line per mesh showing how its
         * material graph resolved. Diagnoses binding/terminal/texture gaps. */
        static const bool debug_materials =
            std::getenv("OVGL_DEBUG_MATERIALS") != nullptr;
        if (debug_materials) {
            const auto dbg_material = material_by_prim.find(path);
            /* resolved=0 means the shader path served no readable attribute and
             * the mesh fell back to its displayColor-tinted default material. */
            /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
            std::fprintf(stderr,
                "[mat] %s material=%s shader=%s resolved=%d base=(%.3f,%.3f,%.3f) diffuse_tex=%d normal_tex=%d roughness=%.3f roughness_tex=%d metallic=%.3f metallic_tex=%d uv=%zu uv_source=%s\n",
                path.c_str(),
                dbg_material != material_by_prim.end() ? dbg_material->second.c_str() : "<none>",
                shader_key.empty() ? "<none>" : shader_key.c_str(),
                material_resolved ? 1 : 0,
                mat.base_color[0], mat.base_color[1], mat.base_color[2],
                mat.tex_indices[0], mat.tex_indices[1], mat.roughness,
                mat.tex_indices[2], mat.metallic, mat.tex_indices[3],
                shared_geometry ? shared_geometry->uv_count : UV.size() / 2,
                uv_source.empty() ? "<none>" : uv_source.c_str());
        }

        double world16[16];
        read_world_matrix(mesh_context, path, world16);

        const int double_sided = read_bool_attr(mesh_context, path, "doubleSided", false) ? 1 : 0;
        const std::string orientation = read_str_attr(mesh_context, path, "orientation");
        const int front_face_cw = (orientation == "leftHanded") ? 1 : 0;

        uint32_t validation_flags = 0;
        if (source_diagnostics.has_authored_normals)
            validation_flags |= kHasAuthoredNormals;
        if (source_diagnostics.has_authored_texcoords)
            validation_flags |= kHasAuthoredTexcoords;
        if (source_diagnostics.invalid_normals)
            validation_flags |= kInvalidNormals;
        if (source_diagnostics.non_unit_normals)
            validation_flags |= kNonUnitNormals;
        if (source_diagnostics.invalid_texcoords)
            validation_flags |= kInvalidTexcoords;
        const auto mesh_transform_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};

        /* GeomSubset material partition -> one draw per subset. build_mesh_soup
         * walks faces in order and emits a (count - 2) fan per face, skipping
         * count < 3, so face -> triangle range is reproducible here. Only split
         * when that reconstruction accounts for EVERY emitted triangle: an early
         * break on short faceVertexIndices (which build_mesh_soup also does) or
         * any synthesized primitive leaves the mesh whole, exactly as before. */
        bool split_emitted = false;
        const auto subset_it = g_mesh_subsets.find(path);
        PreparedGeometry prepared;
        const auto append_mesh = [&](SceneMesh mesh, int partition) {
            const int index = int(meshes.size());
            try { meshes.push_back(mesh); }
            catch (...) {
                const auto* owner = mesh.prototype_idx >= 0 && mesh.prototype_idx < index
                    ? &meshes[size_t(mesh.prototype_idx)] : nullptr;
                release_scene_mesh_payload(mesh, owner);
                throw;
            }
            if (geometry_key && !shared_geometry) prepared.parts.push_back({index, partition});
            if (profile_mesh_assembly) {
                // Requested array bytes, not allocator overhead, retained input
                // storage, temporary triangulation buffers or total process RSS.
                const size_t vertices = size_t(mesh.nvertices);
                const size_t bytes = vertices * (
                    (mesh.positions ? 3 * sizeof(float) : 0) +
                    (mesh.normals ? 3 * sizeof(float) : 0) +
                    (mesh.colors ? 3 * sizeof(float) : 0) +
                    (mesh.texcoords ? 2 * sizeof(float) : 0) +
                    (mesh.vertex_boundary_locks ? sizeof(uint8_t) : 0)) +
                    (mesh.indices ? size_t(mesh.nindices) * sizeof(uint32_t) : 0);
                logical_payload_bytes += bytes;
                if (!shared_geometry) {
                    unique_payload_bytes += bytes;
                    unique_vertices += vertices;
                    unique_indices += size_t(mesh.nindices);
                }
            }
        };
        if (shared_geometry) {
            const auto reference_start = payload_clock();
            for (const auto& part : shared_geometry->parts) {
                auto reference_phase = payload_clock();
                const auto& mesh_path = part.partition < 0 ? path :
                    subset_it->second.at(size_t(part.partition)).subset_path;
                const int material = part.partition < 0 ? mat_idx :
                    resolve_bound_material_index(mesh_path, color);
                payload_elapsed(reference_phase, reference_material_ms);
                if (part.mesh < 0) continue;
                reference_phase = payload_clock();
                const auto& owner = meshes.at(size_t(part.mesh));
                SceneMesh mesh = reference_mesh(owner, part.mesh, world16, mesh_path,
                    color, has_color, double_sided, front_face_cw);
                payload_elapsed(reference_phase, reference_record_ms);
                reference_phase = payload_clock();
                mesh.material_index = material;
                mesh.visible = beauty_visible ? 1 : 0;
                payload_elapsed(reference_phase, reference_policy_ms);
                reference_phase = payload_clock();
                avoided_vertices += size_t(mesh.nvertices);
                avoided_indices += size_t(mesh.nindices);
                append_mesh(mesh, part.partition);
                if (mesh_path != path) subset_transform_sources.emplace(mesh_path, path);
                payload_elapsed(reference_phase, reference_publish_ms);
                ++reference_parts;
            }
            ++shared_placements;
            split_emitted = true;
            payload_elapsed(reference_start, payload_reference_ms);
        } else if (subset_it != g_mesh_subsets.end() && !subset_it->second.empty() &&
            !split_face_counts.empty() && !P.empty()) {
            const auto partition_start = payload_clock();
            const size_t nfaces = split_face_counts.size();
            std::vector<int> tri_start(nfaces, -1);
            std::vector<int> tri_count(nfaces, 0);
            size_t triangles = 0;
            for (size_t f = 0; f < nfaces; ++f) {
                const int count = split_face_counts[f];
                if (count < 3) continue;
                tri_start[f] = (int)triangles;
                tri_count[f] = count - 2;
                triangles += (size_t)(count - 2);
            }
            if (triangles > 0 && triangles == P.size() / 9) {
                const bool has_uv = !UV.empty() && UV.size() == (P.size() / 3) * 2;
                std::vector<uint8_t> covered(nfaces, 0);
                std::vector<ovr::geometry::PartitionVertexRange> boundary_ranges;
                uint32_t partition_index = 0;
                for (const MeshSubsetPartition& partition : subset_it->second) {
                    for (int f : partition.faces) {
                        if (f < 0 || size_t(f) >= nfaces) continue;
                        covered[size_t(f)] = 1;
                        if (tri_count[size_t(f)] > 0)
                            boundary_ranges.push_back({uint32_t(tri_start[size_t(f)]) * 3u,
                                uint32_t(tri_count[size_t(f)]) * 3u, partition_index});
                    }
                    ++partition_index;
                }
                for (size_t f = 0; f < nfaces; ++f)
                    if (!covered[f] && tri_count[f] > 0)
                        boundary_ranges.push_back({uint32_t(tri_start[f]) * 3u,
                            uint32_t(tri_count[f]) * 3u, partition_index});
                // The helper is bounded. Unknown ownership preserves strict
                // simplification; it must never imply that all borders are free.
                payload_elapsed(partition_start, payload_partition_ms);
                const auto boundary_start = payload_clock();
                const auto boundary_locks = ovr::geometry::partitionBoundaryLocks(P, boundary_ranges);
                payload_elapsed(boundary_start, payload_boundary_ms);
                auto emit_partition = [&](const std::string& mesh_path,
                                          const std::vector<int>* faces, int material_index, int partition) {
                    const auto copy_start = payload_clock();
                    std::vector<float> sub_P, sub_N, sub_UV;
                    std::vector<uint8_t> sub_boundary_locks;
                    auto append_face = [&](size_t f) {
                        if (f >= nfaces || tri_count[f] <= 0 || tri_start[f] < 0) return;
                        const size_t first_vertex = (size_t)tri_start[f] * 3;
                        const size_t vertex_count = (size_t)tri_count[f] * 3;
                        sub_P.insert(sub_P.end(), P.begin() + first_vertex * 3,
                                     P.begin() + (first_vertex + vertex_count) * 3);
                        if (!N.empty())
                            sub_N.insert(sub_N.end(), N.begin() + first_vertex * 3,
                                         N.begin() + (first_vertex + vertex_count) * 3);
                        if (has_uv)
                            sub_UV.insert(sub_UV.end(), UV.begin() + first_vertex * 2,
                                          UV.begin() + (first_vertex + vertex_count) * 2);
                        if (boundary_locks)
                            sub_boundary_locks.insert(sub_boundary_locks.end(),
                                boundary_locks->begin() + first_vertex,
                                boundary_locks->begin() + first_vertex + vertex_count);
                    };
                    if (faces) {
                        for (int f : *faces)
                            if (f >= 0) append_face((size_t)f);
                    } else {
                        for (size_t f = 0; f < nfaces; ++f)
                            if (!covered[f]) append_face(f);
                    }
                    payload_elapsed(copy_start, payload_copy_ms);
                    if (sub_P.empty()) {
                        // Preserve material-slot order, even for empty or
                        // out-of-range subsets which emit no geometry.
                        if (geometry_key) prepared.parts.push_back({-1, partition});
                        return;
                    }
                    const auto make_start = payload_clock();
                    SceneMesh sm = make_mesh(sub_P, sub_N, sub_UV, validation_flags,
                                             color, has_color, world16, mesh_path,
                                             double_sided, front_face_cw, nullptr,
                                             boundary_locks ? &sub_boundary_locks : nullptr,
                                             boundary_locks.has_value(),
                                             profile_mesh_assembly ? &mesh_preparation_metrics : nullptr);
                    if (material_index == mat_idx && !material_resolved) attach_point_colors(sm);
                    payload_elapsed(make_start, payload_make_ms);
                    sm.material_index = material_index;
                    sm.prototype_idx = (int)meshes.size();
                    sm.visible = beauty_visible ? 1 : 0;
                    append_mesh(sm, partition);
                    if (mesh_path != path)
                        subset_transform_sources.emplace(mesh_path, path);
                    split_emitted = true;
                };
                int emitted_partition_index = 0;
                for (const MeshSubsetPartition& partition : subset_it->second) {
                    emit_partition(partition.subset_path, &partition.faces,
                                   resolve_bound_material_index(partition.subset_path, color), emitted_partition_index++);
                }
                /* Faces in no subset keep the mesh's own binding and path. */
                if (split_emitted) {
                    for (size_t f = 0; f < nfaces; ++f) {
                        if (!covered[f] && tri_count[f] > 0) {
                            emit_partition(path, nullptr, mat_idx, -1);
                            break;
                        }
                    }
                }
            }
        }
        if (!split_emitted) {
            const auto make_start = payload_clock();
            SceneMesh m = make_mesh(P, N, UV, validation_flags,
                                    color, has_color, world16, path,
                                    double_sided, front_face_cw, &point_indices, nullptr, true,
                                    profile_mesh_assembly ? &mesh_preparation_metrics : nullptr);
            if (!material_resolved) attach_point_colors(m);
            payload_elapsed(make_start, payload_make_ms);
            m.material_index = mat_idx;
            m.prototype_idx = (int)meshes.size();
            m.visible = beauty_visible ? 1 : 0;
            append_mesh(m, -1);
        }
        if (geometry_key && !shared_geometry) {
            const auto cache_start = payload_clock();
            prepared.diagnostics = source_diagnostics;
            prepared.uv_count = UV.size() / 2;
            prepared_geometry.insert(std::move(*geometry_key), std::move(prepared));
            payload_elapsed(cache_start, payload_cache_ms);
        }
        if (profile_mesh_assembly) {
            const auto mesh_done = MeshClock::now();
            mesh_geometry_ms += geometry_elapsed_ms;
            mesh_color_ms += mesh_ms(mesh_color_done - mesh_geometry_done);
            mesh_resolve_ms += mesh_ms(mesh_resolve_done - mesh_color_done);
            mesh_slot_ms += mesh_ms(mesh_slot_done - mesh_resolve_done);
            mesh_transform_ms += mesh_ms(mesh_transform_done - mesh_slot_done);
            mesh_payload_ms += mesh_ms(mesh_done - mesh_transform_done);
            ++profiled_meshes;
            if (profiled_meshes % 1000 == 0) report_mesh_progress();
        }
    };
    struct QueuedPlacement {
        ovr::source::SceneReadContext context;
        const std::string* path;
        std::string shader;
        CollectedMeshGeometry geometry;
        bool visible;
        double preparation_ms;
        size_t job;
    };
    constexpr size_t no_job = std::numeric_limits<size_t>::max();
    constexpr size_t conversion_budget = 64 * 1024 * 1024;
    const size_t conversion_workers = std::max(1u, std::min(4u, std::thread::hardware_concurrency()));
    std::vector<QueuedPlacement> queued;
    std::vector<ovr::provider::MeshConversionInput> jobs;
    // Pending jobs need only storage identity. The completed cache still
    // performs exact content deduplication before publication, including jobs
    // with equal bytes at different addresses. Avoid re-hashing every array
    // merely to manage this short queue.
    std::unordered_map<GeometryInputKey, size_t, GeometryInputHash> queued_keys;
    ovr::provider::MeshConversionBatch conversion_batch;
    size_t queued_bytes = 0;
    double flush_ms = 0, conversion_wall_ms = 0, inline_conversion_ms = 0;
    size_t conversion_jobs = 0, conversion_windows = 0, parallel_windows = 0,
           queued_placements = 0, peak_queued_bytes = 0, inline_conversions = 0,
           largest_inline_output = 0, inline_triangles = 0;
    const auto flush_conversions = [&] {
        if (queued.empty()) return;
        const auto start = payload_clock();
        ++conversion_windows;
        parallel_windows += jobs.size() > 1;
        peak_queued_bytes = std::max(peak_queued_bytes, queued_bytes);
        std::vector<ovr::provider::MeshConversionResult> results(jobs.size());
        conversion_batch.run(jobs, conversion_settings, conversion_workers, conversion_budget,
            [&](size_t index, auto result) { results[index] = std::move(result); });
        if (profile_mesh_assembly) {
            const double elapsed = mesh_ms(MeshClock::now() - start);
            mesh_geometry_ms += elapsed;
            mesh_triangulation_ms += elapsed;
            conversion_wall_ms += elapsed;
        }
        for (auto& placement : queued) {
            auto& geometry = placement.geometry;
            if (!geometry.shared && geometry.key)
                geometry.shared = prepared_geometry.find(*geometry.key);
            if (geometry.shared) geometry.converted.diagnostics = geometry.shared->diagnostics;
            else if (placement.job != no_job) geometry.converted = std::move(results.at(placement.job));
            publish_mesh(placement.context, *placement.path, placement.shader,
                         placement.visible, geometry, placement.preparation_ms);
        }
        queued.clear(); jobs.clear(); queued_bytes = 0;
        queued_keys.clear();
        if (profile_mesh_assembly) flush_ms += mesh_ms(MeshClock::now() - start);
    };
    for (auto& ps : prims) {
        if (jobs.size() >= conversion_workers || queued.size() >= 64) flush_conversions();
        const double prior_flush_ms = flush_ms;
        size_t conversion_job = no_job;
        bool owns_conversion_job = false;
        const auto mesh_started = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        /* Pipelined-upload drain point: materials (and with them the texture
         * registrations + decode jobs) resolve on FIRST encounter inside this
         * very loop, so each iteration is a chance to upload whatever the
         * decode pool finished while the previous prims were being extracted.
         * At the top of the body — the `continue`s below must not starve it.
         * No-op (one pointer test) when no pump is installed. */
        pump_texture_uploads();
        const auto mesh_pumped = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        if (profile_mesh_assembly) mesh_pump_ms += mesh_ms(mesh_pumped - mesh_started);
        const std::string& path = ps.first;
        const std::string& schema = ps.second;
        const bool beauty_visible = included(path);
        const auto mesh_policy_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
        if (profile_mesh_assembly) mesh_policy_ms += mesh_ms(mesh_policy_done - mesh_pumped);
        if (!beauty_visible) continue;
        auto mesh_context = read_context.hasSnapshot() ?
            read_context.bindInstancePath(path, g_native_instances.backing_path(path)) : read_context;
        std::string shader_key = shader_for_binding(path);
        CollectedMeshGeometry geometry;
        auto& P = geometry.converted.points;
        auto& N = geometry.converted.normals;
        auto& UV = geometry.converted.texcoords;
        auto& uv_source = geometry.uv_source;
        auto& point_indices = geometry.converted.indices;
        /* Kept past the read scope so a GeomSubset split can map authored face
         * ids onto the triangles build_mesh_soup emitted for them. Empty for the
         * synthesized primitives below, which carry no subsets. */
        auto& split_face_counts = geometry.face_counts;
        auto& source_diagnostics = geometry.converted.diagnostics;
        auto& geometry_key = geometry.key;
        auto& shared_geometry = geometry.shared;
        if (schema == "Cube") {
            synth_cube(0.5f * read_scalar(mesh_context, path, "size", 2.0f), P, N);
        } else if (schema == "Sphere") {
            synth_sphere(read_scalar(mesh_context, path, "radius", 1.0f), P, N);
        } else if (schema == "Plane") {
            synth_plane(read_scalar(mesh_context, path, "width", 2.0f),
                        read_scalar(mesh_context, path, "length", 2.0f),
                        axis_index(read_str_attr(mesh_context, path, "axis")), P, N);
        } else if (schema == "Cylinder" || schema == "Cone" || schema == "Capsule") {
            /* USD quadrics: radius + height, swept around `axis` (default Z). */
            const float radius = read_scalar(mesh_context, path, "radius", 1.0f);
            const float height = read_scalar(mesh_context, path, "height", 2.0f);
            const int ax = axis_index(read_str_attr(mesh_context, path, "axis"));
            if (schema == "Cylinder") {
                synth_cylinder(radius, height, ax, P, N);
            } else if (schema == "Cone") {
                synth_cone(radius, height, ax, P, N);
            } else {
                synth_capsule(radius, height, ax, P, N);
            }
        } else {
            const auto inputs_started = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
            MeshGeometryInputs geometry_inputs;
            if (!geometry_inputs.read(mesh_context, path)) continue;
            auto& pb = geometry_inputs.points;
            auto& cb = geometry_inputs.counts;
            auto& ib = geometry_inputs.indices;
            auto& nb_ = geometry_inputs.normals;
            AttributeValue ub;
            const auto inputs_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
            // Explicit graph requirements win over exporter spelling fallbacks.
            // Resolve each used shader once per build, never once per frame.
            std::string authored_uv = uv_for_shader(shader_key);
            if (const auto subsets = g_mesh_subsets.find(path); subsets != g_mesh_subsets.end())
                for (const auto& subset : subsets->second)
                    merge_uv_primvar(authored_uv, uv_for_shader(shader_for_binding(subset.subset_path)), path);
            AttributeValue uib;
            if (authored_uv.rfind(mdlUvSetPrefix, 0) == 0) {
                // MDL texture space N: primvars:stN or st_N when the mesh has
                // it, else the default set (the material still compiles).
                const auto set = authored_uv.substr(std::strlen(mdlUvSetPrefix));
                authored_uv.clear();
                for (const auto& name : {"primvars:st" + set, "primvars:st_" + set}) {
                    AttributeValue probe;
                    if (probe.read(mesh_context, path, name) && !probe.empty()) { authored_uv = name; break; }
                }
            }
            if (!authored_uv.empty()) {
                uv_source = authored_uv;
                DLDataType uv_type{};
                if (!ub.read(mesh_context, path, authored_uv, &uv_type) || ub.empty())
                    throw std::runtime_error("Missing material UV primvar: " + path + "." + authored_uv);
                if (uv_type.code != kDLFloat || uv_type.bits != 32 ||
                    (uv_type.lanes != 1 && uv_type.lanes != 2) || ub.size() % (2 * sizeof(float)))
                    throw std::runtime_error("Material UV primvar requires float2 storage: " + path + "." + authored_uv);
                DLDataType index_type{};
                uib.read(mesh_context, path, authored_uv + ":indices", &index_type);
                if (!uib.empty() && (index_type.code != kDLInt || index_type.bits != 32 ||
                                    index_type.lanes != 1 || uib.size() % sizeof(int32_t)))
                    throw std::runtime_error("Material UV indices require int32 storage: " + path + "." + authored_uv);
            } else {
                for (const char* name : defaultMeshUvNames) {
                    if (ub.read(mesh_context, path, name) && !ub.empty()) {
                        uv_source = name;
                        uib.read(mesh_context, path, uv_source + ":indices");
                        break;
                    }
                }
            }
            const auto coordinates_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
            std::vector<float> points, normals;
            const size_t point_floats = pb.size() / sizeof(float);
            const size_t normal_floats = nb_.size() / sizeof(float);
            const char* skin_setting = std::getenv("OVR_DEFER_SKIN_COPY");
            const bool defer_skin_copy = !skin_setting || std::strcmp(skin_setting, "0") != 0;
            if (!defer_skin_copy) {
                points.resize(point_floats);
                if (!points.empty())
                    std::memcpy(points.data(), pb.data(), points.size() * sizeof(float));
                normals.resize(normal_floats);
                if (!normals.empty())
                    std::memcpy(normals.data(), nb_.data(), normals.size() * sizeof(float));
            }
            const int* skin_indices = ib.empty() ? nullptr : reinterpret_cast<const int*>(ib.data());
            const bool deformed = may_have_skinning && (defer_skin_copy
                ? skel_deformer.deform_from_bytes(path, skin_indices, ib.size() / sizeof(int),
                                                 pb.view(), nb_.view(), points, normals)
                : skel_deformer.deform(path, skin_indices, ib.size() / sizeof(int), points, normals));
            // Scoped snapshot views or owned live-source bytes remain valid
            // through triangulation. Deformation alone needs mutable copies.
            const bool owned_skin = !defer_skin_copy || deformed;
            const float* mesh_points = owned_skin ? points.data() :
                (point_floats ? reinterpret_cast<const float*>(pb.data()) : nullptr);
            const float* mesh_normals = owned_skin ? (normals.empty() ? nullptr : normals.data()) :
                (normal_floats ? reinterpret_cast<const float*>(nb_.data()) : nullptr);

            const auto skinning_done = profile_mesh_assembly ? MeshClock::now() : MeshClock::time_point{};
            // Material subsets still partition the original expanded corner streams.
            const auto point_subset = g_mesh_subsets.find(path);
            const bool has_subsets = point_subset != g_mesh_subsets.end() && !point_subset->second.empty();
            // Unnormaled polygon meshes ("none") shade flat, as in RTX; only
            // subdivision surfaces get generated smooth normals.
            const bool flat_normals = !mesh_normals &&
                read_str_attr(mesh_context, path, "subdivisionScheme") == "none";
            if (mesh_context.hasSnapshot() && !deformed) {
                using Range = GeometryInputKey::Range;
                geometry_key.emplace();
                geometry_key->attributes = {Range::from(pb.view()), Range::from(cb.view()),
                    Range::from(ib.view()), Range::from(nb_.view()),
                    Range::from(ub.view()), Range::from(uib.view())};
                geometry_key->flat_normals = flat_normals;
                if (has_subsets) {
                    for (const auto& partition : point_subset->second) {
                        AttributeValue faces;
                        if (!faces.read(mesh_context, partition.subset_path, "indices")) {
                            geometry_key.reset();
                            break;
                        }
                        geometry_key->partitions.push_back(Range::from(faces.view()));
                    }
                }
                if (geometry_key) {
                    shared_geometry = prepared_geometry.find(*geometry_key);
                }
            }
            if (profile_mesh_assembly)
                mesh_sharing_lookup_ms += mesh_ms(MeshClock::now() - skinning_done);
            if (shared_geometry) source_diagnostics = shared_geometry->diagnostics;
            else {
                const ovr::provider::MeshConversionInput input{
                    {mesh_points, point_floats},
                    {mesh_normals, mesh_normals ? normal_floats : 0},
                    {reinterpret_cast<const float*>(ub.data()), ub.size() / sizeof(float)},
                    {reinterpret_cast<const int*>(cb.data()), cb.size() / sizeof(int)},
                    {reinterpret_cast<const int*>(ib.data()), ib.size() / sizeof(int)},
                    {reinterpret_cast<const int*>(uib.data()), uib.size() / sizeof(int)},
                    has_subsets, flat_normals};
                const auto size = ovr::provider::mesh_conversion_size(input);
                const bool can_queue = mesh_context.hasCompleteSnapshot() && geometry_key && !owned_skin &&
                                       size.maximum_output_bytes <= conversion_budget;
                if (can_queue) {
                    if (size.maximum_output_bytes > conversion_budget - queued_bytes) {
                        flush_conversions();
                        // Only a flush can change completed membership since
                        // the first lookup. A repeated miss hashes all inputs.
                        shared_geometry = prepared_geometry.find(*geometry_key);
                    }
                    const auto existing = queued_keys.find(*geometry_key);
                    if (shared_geometry) source_diagnostics = shared_geometry->diagnostics;
                    else if (existing != queued_keys.end()) conversion_job = existing->second;
                    else {
                        conversion_job = jobs.size();
                        owns_conversion_job = true;
                        queued_keys.emplace(*geometry_key, conversion_job);
                        jobs.push_back(input);
                        ++conversion_jobs;
                        queued_bytes += size.maximum_output_bytes;
                    }
                } else {
                    flush_conversions();
                    const auto inline_started = payload_clock();
                    geometry.converted = ovr::provider::convert_mesh(input, conversion_settings);
                    if (profile_mesh_assembly) {
                        const auto elapsed = mesh_ms(MeshClock::now() - inline_started);
                        inline_conversion_ms += elapsed;
                        if (size.maximum_output_bytes > conversion_budget) std::fprintf(stderr,
                            "OVR mesh-conversion-inline path=%s ms=%.3f points=%zu normals=%zu uvs=%zu faces=%zu corners=%zu uv-indices=%zu preserve-corners=%u output-vertices=%zu output-indices=%zu output-bound=%zu\n",
                            path.c_str(), elapsed, input.points.size()/3, input.normals.size()/3,
                            input.texcoords.size()/2, input.face_counts.size(), input.face_indices.size(),
                            input.texcoord_indices.size(), unsigned(input.preserve_corners),
                            geometry.converted.points.size()/3, geometry.converted.indices.size(),
                            size.maximum_output_bytes);
                    }
                    ++inline_conversions;
                    largest_inline_output = std::max(largest_inline_output, size.maximum_output_bytes);
                    inline_triangles += size.triangles;
                }
            }
            // Only the first pending owner needs face-count storage. Subsequent
            // placements resolve to its prepared partition after publication.
            if (!shared_geometry && has_subsets && !cb.empty() &&
                (conversion_job == no_job || owns_conversion_job)) {
                const int* counts = reinterpret_cast<const int*>(cb.data());
                split_face_counts.assign(counts, counts + cb.size() / sizeof(int));
            }
            if (profile_mesh_assembly) {
                mesh_inputs_ms += mesh_ms(inputs_done - inputs_started);
                mesh_coordinates_ms += mesh_ms(coordinates_done - inputs_done);
                mesh_skinning_ms += mesh_ms(skinning_done - coordinates_done);
                mesh_triangulation_ms += mesh_ms(MeshClock::now() - skinning_done) - (flush_ms - prior_flush_ms);
            }

        }
        const double geometry_elapsed_ms = profile_mesh_assembly
            ? mesh_ms(MeshClock::now() - mesh_policy_done) - (flush_ms - prior_flush_ms) : 0.0;
        // Most placements already reference prepared geometry. Preserve the
        // original immediate path when no older conversion blocks publication.
        if (queued.empty() && conversion_job == no_job)
            publish_mesh(mesh_context, path, shader_key, beauty_visible, geometry, geometry_elapsed_ms);
        else {
            queued.push_back({std::move(mesh_context), &path, std::move(shader_key), std::move(geometry),
                              beauty_visible, geometry_elapsed_ms, conversion_job});
            ++queued_placements;
        }
    }
    flush_conversions();
    if (profile_mesh_assembly)
        std::fprintf(stderr, "OVR mesh-conversion-queue jobs=%zu windows=%zu multi-job-windows=%zu placements=%zu peak-logical-output-bytes=%zu inline=%zu conversion-wall-ms=%.3f inline-wall-ms=%.3f inline-triangles=%zu largest-inline-output=%zu\n",
            conversion_jobs, conversion_windows, parallel_windows, queued_placements,
            peak_queued_bytes, inline_conversions, conversion_wall_ms, inline_conversion_ms,
            inline_triangles, largest_inline_output);
    if (profile_mesh_assembly) report_mesh_progress();
    if (profile_mesh_assembly)
        std::fprintf(stderr, "OVR material-resolution shader-reads=%zu shader-ms=%.3f opacity-reads=%zu opacity-ms=%.3f opacity-cached-ancestors=%zu\n",
            shader_evaluations, shader_evaluation_ms, fallback_opacity_reads, fallback_opacity_ms,
            display_opacity.cachedAncestors());
    if (profile_mesh_assembly)
        std::fprintf(stderr, "OVR material-slots published=%zu resolved-shaders=%zu reused=%zu literal=%zu literal-reused=%zu\n",
            g_materials.size(), resolved_material_slots.size(), reused_material_slots,
            literal_material_slots.size(), reused_literal_slots);
    if (profile_mesh_assembly)
        std::fprintf(stderr,
            "OVR mesh-assembly profiled=%zu candidates=%zu pump=%.3f inherited-policy=%.3f geometry=%.3f color=%.3f material-resolution=%.3f slot=%.3f transform=%.3f payload-and-subsets=%.3f ms\n",
            profiled_meshes, prims.size(), mesh_pump_ms, mesh_policy_ms, mesh_geometry_ms,
            mesh_color_ms, mesh_resolve_ms, mesh_slot_ms, mesh_transform_ms,
            mesh_payload_ms);

    if (profile_mesh_assembly)
        std::fprintf(stderr,
            "OVR mesh-preparation compaction=%.3f storage=%.3f bounds=%.3f ms\n",
            mesh_preparation_metrics.compaction_ms, mesh_preparation_metrics.storage_ms,
            mesh_preparation_metrics.bounds_ms);
    if (profile_mesh_assembly)
        std::fprintf(stderr,
            "OVR mesh-payload references=%.3f partition-layout=%.3f boundary-locks=%.3f partition-copy=%.3f make-mesh=%.3f cache-publish=%.3f other=%.3f ms\n",
            payload_reference_ms, payload_partition_ms, payload_boundary_ms,
            payload_copy_ms, payload_make_ms, payload_cache_ms,
            mesh_payload_ms - payload_reference_ms - payload_partition_ms - payload_boundary_ms -
                payload_copy_ms - payload_make_ms - payload_cache_ms);
    if (profile_mesh_assembly)
        std::fprintf(stderr,
            "OVR mesh-reference parts=%zu material=%.3f record-and-bounds=%.3f inherited-policy=%.3f publication=%.3f other=%.3f ms\n",
            reference_parts, reference_material_ms, reference_record_ms, reference_policy_ms,
            reference_publish_ms, payload_reference_ms - reference_material_ms -
                reference_record_ms - reference_policy_ms - reference_publish_ms);
    if (profile_mesh_assembly)
        std::fprintf(stderr,
            "OVR mesh-geometry inputs=%.3f coordinates=%.3f skinning=%.3f triangulation=%.3f ms\n",
            mesh_inputs_ms, mesh_coordinates_ms, mesh_skinning_ms, mesh_triangulation_ms);
    if (profile_mesh_assembly || std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr,
            "OVR mesh-sharing prepared=%zu reused-placements=%zu avoided-vertices=%zu avoided-indices=%zu\n",
            prepared_geometry.size(), shared_placements, avoided_vertices, avoided_indices);
    if (profile_mesh_assembly)
        std::fprintf(stderr,
            "OVR mesh-input-cache identities=%zu identity-hits=%zu content-hits=%zu content-misses=%zu key-and-lookup-ms=%.3f\n",
            prepared_geometry.identities(), prepared_geometry.identityHits,
            prepared_geometry.contentHits, prepared_geometry.contentMisses,
            mesh_sharing_lookup_ms);

    /* One line that turns "uploaded N materials, 0 textures" from a mystery
     * into a diagnosis: says whether the scene authored no textures at all, or
     * authored them and failed to resolve/load every one. Warn only when
     * something was actually authored and lost. */
    if (g_tex_unresolved > 0 || g_tex_failed > 0) {
        /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
        std::fprintf(stderr,
            "[ovgl] textures: %zu bound, %zu authored-but-unresolved, %zu failed-to-load\n",
            g_tex_bound, g_tex_unresolved, g_tex_failed);
        if (!g_tex_unresolved_example.empty())
            /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
            std::fprintf(stderr, "[ovgl]   first unresolved: %s\n", g_tex_unresolved_example.c_str());
        if (!g_tex_failed_example.empty())
            /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
            std::fprintf(stderr, "[ovgl]   first failed: %s\n", g_tex_failed_example.c_str());
    }

    for (const auto& ps : gaussian_prims) {
        SceneGaussianField field{};
        if (make_gaussian_field(read_context, ps.first, field))
            gaussian_fields.push_back(field);
        else if (!g_err.empty()) {
            return 0;
        }
    }

    batch_clear();
    std::memset(out, 0, sizeof(*out));
    out->up_axis = authored_up_axis;
    /* UsdLux defaults, overwritten by read_scene_dome below when the stage
     * actually has a DomeLight. has_dome (memset to 0) is what decides
     * whether they are consulted at all. */
    out->dome_intensity = 1.0f;
    out->dome_color[0] = out->dome_color[1] = out->dome_color[2] = 1.0f;
    out->_meshes_heap = 1;
    wall.mark("mesh-assembly");
    material_summary().print();
#ifdef OVR_BUILD_MDL
    if (std::getenv("OVR_PROFILE_LOAD")) {
        size_t unused_prepared = 0;
        for (const auto& [shader, program] : g_direct_mdl)
            unused_prepared += !g_mdl_shaders.count(shader);
        for (const auto& [shader, program] : g_direct_raster_mdl)
            unused_prepared += !g_mdl_shaders.count(shader);
        std::fprintf(stderr,
            "OVR MDL scene-use resolved=%zu used=%zu prewarmed=%zu unused-prewarmed=%zu\n",
            g_resolved_mdl.size(), g_mdl_shaders.size(),
            g_direct_mdl.size() + g_direct_raster_mdl.size(), unused_prepared);
    }
#endif
    out->nmeshes = (int)meshes.size();
    if (!meshes.empty()) {
        out->meshes = (SceneMesh*)std::malloc(meshes.size() * sizeof(SceneMesh));
        if (!out->meshes) throw std::bad_alloc();
        std::memcpy(out->meshes, meshes.data(), meshes.size() * sizeof(SceneMesh));
        meshes.clear(); // Scene now owns the copied payload pointers.
    }
    out->ngaussian_fields = static_cast<int>(gaussian_fields.size());
    if (!gaussian_fields.empty()) {
        out->gaussian_fields = static_cast<SceneGaussianField*>(
            std::malloc(gaussian_fields.size() * sizeof(SceneGaussianField)));
        if (!out->gaussian_fields) {
            ovgl_scene_free(out);
            g_err = "allocating Gaussian field table failed";
            return 0;
        }
        std::memcpy(out->gaussian_fields, gaussian_fields.data(),
                    gaussian_fields.size() * sizeof(SceneGaussianField));
        gaussian_fields.clear();
    }
    pending_geometry.transferred = true;
    /* Two more drain points bracketing the remaining CPU phases (instancer
     * expansion, bounds aggregation, light/dome discovery): late decodes —
     * textures first referenced near the end of the mesh loop — land here
     * instead of all falling to the serial batch upload after the build. */
    pump_texture_uploads();
    if (!ovr_expand_point_instancers(read_context, out, identities)) {
        g_err = ovgl_point_instancer_last_error();
        ovgl_scene_free(out);
        g_materials.clear();
        return 0;
    }
    if(!finalize_udim_textures(*out,usdz_archives)) {
        ovgl_scene_free(out); g_materials.clear(); return 0;
    }
    float lo[3] = { 1e30f,1e30f,1e30f }, hi[3] = { -1e30f,-1e30f,-1e30f };
    for (int i = 0; i < out->nmeshes; i++) {
        if (!out->meshes[i].visible || out->meshes[i].is_proto_only) continue;
        for (int c = 0; c < 3; c++) {
            if (out->meshes[i].bounds_min[c] < lo[c]) lo[c] = out->meshes[i].bounds_min[c];
            if (out->meshes[i].bounds_max[c] > hi[c]) hi[c] = out->meshes[i].bounds_max[c];
        }
    }
    if (out->npoint_instances) for (int c = 0; c < 3; ++c) {
        lo[c] = std::min(lo[c], out->point_bounds_min[c]);
        hi[c] = std::max(hi[c], out->point_bounds_max[c]);
    }
    for (int i = 0; i < out->ngaussian_fields; ++i) {
        const SceneGaussianField& field = out->gaussian_fields[i];
        if (!field.visible || field.count == 0) continue;
        for (int c = 0; c < 3; ++c) {
            lo[c] = std::min(lo[c], field.bounds_min[c]);
            hi[c] = std::max(hi[c], field.bounds_max[c]);
        }
    }
    std::memcpy(out->bounds_min, lo, sizeof(lo));
    std::memcpy(out->bounds_max, hi, sizeof(hi));
    out->bounds_dirty = 0;
    if (!read_scene_lights(read_context, viewport_context) || !read_scene_dome(read_context, out)) return 0;
    out->nlights_unsupported = 0; // Unsupported visible shapes fail discovery.
    /* Last drain before the build returns; anything still decoding after this
     * is joined by ovgl_scene_textures and uploaded by the batch call. */
    pump_texture_uploads();
    auto* mesh_sources=xform_path_list_for(out);
    mesh_sources->subset_transform_sources = std::move(subset_transform_sources);
    mesh_sources->bindMeshSources(*out);
#ifdef OVR_BUILD_MDL
    // File-only PNG snapshots started during MDL compilation may continue
    // through mesh assembly. Every image must be complete before the renderer
    // builds its material table or uploads texture bytes.
    if (g_mdl_system) {
        try { g_mdl_system->finishPendingImageCopies(); }
        catch (...) {
            ovgl_scene_free(out);
            g_materials.clear();
            throw;
        }
    }
    if(backgroundBake) {
        ovr::materials::BackgroundMaterialScene result;
        result.textureRetainedBudget=g_texture_scene_budget_bytes;
        result.sceneUnits=g_mdl_scene_units;
        default_material(&result.bakeDefaults);
        if(g_capture_mdl_sources)
            result.captured=capture_mdl_inputs(read_context,backgroundSlots);
        result.textures=std::move(g_deferred_material_textures);
        std::unordered_map<std::string,size_t> byShader;
        byShader.reserve(backgroundSlots.size());
        for(const auto& [shader,slot]:backgroundSlots) {
            const auto [entry,inserted]=byShader.try_emplace(shader,result.jobs.size());
            if(inserted) {
                if(result.captured)
                    result.jobs.push_back({shader,std::nullopt,{}});
                else {
                    auto source=g_resolved_mdl.find(shader);
                    if(source==g_resolved_mdl.end())
                        throw std::logic_error("Provisional MDL shader has no owned source");
                    result.jobs.push_back({shader,std::move(source->second),{}});
                }
                result.jobs.back().opacityThreshold=mdl_opacity_threshold(read_context,shader);
            }
            result.jobs[entry->second].materialSlots.push_back(slot);
        }
        *backgroundBake=std::move(result);
    }
    wall.mark("mdl-input-capture");
#endif
    return 1;
}

extern "C" int ovgl_scene_build(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* out) {
    const ovr::source::SceneReadContext read_context(stage, ordinal);
    return build_scene(read_context, out, nullptr);
}

int ovr_scene_build_selection(const ovr::source::SceneReadContext& read_context, Scene* out,
                             std::vector<ovr::scene::SelectionIdentity>& identities, bool minimalMaterials,
                             const ovr::source::SceneReadContext* viewport_context,
                             std::shared_ptr<ovr::materials::MaterialSystem>* materialSession,
                             std::vector<ovr::materials::MaterialSlot>* materialSlots
#ifdef OVR_BUILD_MDL
                             , ovr::materials::BackgroundMaterialScene* backgroundBake
                             , bool specializedMaterials
#endif
                             , SceneAssemblyPlan* prepared) {
    std::vector<ovr::scene::SelectionIdentity> next;
#ifdef OVR_BUILD_MDL
    std::vector<ovr::materials::MaterialSlot> nextSlots;
    auto* slotOutput=materialSlots ? &nextSlots : nullptr;
    ovr::materials::BackgroundMaterialScene nextBackground;
#else
    if (materialSlots) { g_err="MDL material programs are unavailable"; return 0; }
    auto* slotOutput=materialSlots;
#endif
    identities.clear();
    if (!build_scene(read_context, out, &next, minimalMaterials, viewport_context,
                     materialSession, slotOutput
#ifdef OVR_BUILD_MDL
                     , backgroundBake ? &nextBackground : nullptr, specializedMaterials
#endif
                     , prepared)) return 0;
    identities = std::move(next);
#ifdef OVR_BUILD_MDL
    if (materialSlots) *materialSlots=std::move(nextSlots);
    if (backgroundBake) *backgroundBake=std::move(nextBackground);
#endif
    return 1;
}

int ovr_scene_build_selection(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* out,
                             std::vector<ovr::scene::SelectionIdentity>& identities, bool minimalMaterials) {
    return ovr_scene_build_selection(ovr::source::SceneReadContext(stage, ordinal),
                                     out, identities, minimalMaterials);
}

/* Read worldMatrix for EVERY cached mesh in ONE query.
 *
 * The obvious loop — read_world_matrix() per mesh — builds and tears down a query handle and a
 * read iterator per prim: on Kitchen_set (1788 meshes) that is ~197ms, which alone makes an
 * interactive drag impossible even after the geometry rebuild is skipped. One batched read of
 * the same column costs a few ms. Matrices land in `out` indexed by mesh order; meshes ovstage
 * has no worldMatrix for keep whatever they had (identity from the build).
 *
 * `subset`, when non-null, restricts the query to `nsubset` mesh indices and
 * `out` is then indexed by SUBSET position instead of mesh order — the
 * partial-refresh path reads only the meshes the caller says moved. The
 * subset == nullptr behaviour is byte-identical to the pre-subset function. */
static bool read_world_matrices_batched(const ovr::source::SceneReadContext& read_context,
                                        Scene* s, std::vector<std::array<double, 16>>& out,
                                        const int* subset = nullptr, size_t nsubset = 0,
                                        SceneXformPathList* reuse = nullptr) {
    const size_t count = subset ? nsubset : (size_t)s->nmeshes;
    out.assign(count, std::array<double, 16>{ 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 });
    if (s->nmeshes <= 0 || count == 0) return true;
    /* The subset-transform-source map is populated once at scene build into
     * the Scene's own entry, so it must come from there and not from whichever
     * list is being reused for interning. Both existing callers already passed
     * that same object, so this changes no behaviour -- it only stops `reuse`
     * from having to double as the source map. */
    const auto* sources = xform_path_list_for(s);

    // Attached refresh already prepared authoritative worlds. Keep the same
    // staged output and publication order, but avoid serializing each matrix
    // through an owned SceneAttribute and a second byte-row allocation.
    const auto prepared_paths=sources->meshSources(*s);
    if (prepared_paths.size()==size_t(s->nmeshes)) {
        size_t copied=0;
        for (;copied<count;++copied) {
            const auto* world=read_context.resolvedWorld(prepared_paths[subset?size_t(subset[copied]):copied]);
            if (!world) break;
            out[copied]=*world;
        }
        if (copied==count) return true;
        // The old reader selects the legacy alias only if ALL canonical rows
        // are absent. Do not replace that rule with per-mesh fallback mixing.
        std::fill_n(out.begin(),copied,ovr::scene::identity());
    }

    std::vector<std::string> paths;
    paths.reserve(count);
    for (size_t i = 0; i < count; i++) {
        const SceneMesh& m = s->meshes[subset ? subset[i] : (int)i];
        const char* p = m.path ? m.path : "";
        const auto source = sources->subset_transform_sources.find(p);
        paths.emplace_back(source == sources->subset_transform_sources.end() ? p : source->second.c_str());
    }

    /* A read can split one query into sparse groups (for example one group per
     * storage bucket), each with its own exact prim-list. The old decoder used
     * group.offset as an index into the original mesh query; every sparse group
     * starts at zero, so the final identity row overwrote mesh 0 and all other
     * meshes stayed identity. Reuse the canonical batch decoder, which resolves
     * each group's prim-list and maps rows by path. */
    /* Both reads cover the same prim set, so they share one interned list; the
     * attr name only labels a creation failure. */
    std::vector<std::vector<uint8_t>> rows;
    if (!read_attr_batched(read_context, paths, "omni:fabric:worldMatrix", rows, nullptr, nullptr, reuse))
        return false;
    if (std::none_of(rows.begin(), rows.end(),
                     [](const std::vector<uint8_t>& row) { return !row.empty(); }) &&
        !read_attr_batched(read_context, paths, "worldMatrix", rows, nullptr, nullptr, reuse))
        return false;

    const size_t kMat = 16 * sizeof(double);
    for (size_t i = 0; i < rows.size() && i < out.size(); ++i)
        if (rows[i].size() >= kMat)
            std::memcpy(out[i].data(), rows[i].data(), kMat);
    return true;
}

/* World bounds must follow the transform.  ovgl_scene_build derives them from the
 * object-space bounds and the world matrix; a refresh that moved the prim but left
 * the old world AABB behind would leave every consumer of bounds reading the prim's
 * PREVIOUS location: the shadow-map fit, the framing bounds, and ovgl_pick (whose
 * broadphase rejects against exactly these boxes, so a moved prim would stop being
 * pickable where it is drawn).  Re-derive from the 8 object-space corners.
 * Shared by the full and partial transform refreshes so both derive
 * byte-identical boxes from the (already updated) world_xform. */
static void refresh_mesh_world_bounds(SceneMesh& m) {
    const float* olo = m.local_bounds_min;
    const float* ohi = m.local_bounds_max;
    float mlo[3] = { 1e30f, 1e30f, 1e30f };
    float mhi[3] = { -1e30f, -1e30f, -1e30f };
    for (int corner = 0; corner < 8; corner++) {
        const double p[3] = { (corner & 1) ? (double)ohi[0] : (double)olo[0],
                              (corner & 2) ? (double)ohi[1] : (double)olo[1],
                              (corner & 4) ? (double)ohi[2] : (double)olo[2] };
        /* USD row-vector convention: p_world = p_obj * W. */
        for (int c = 0; c < 3; c++) {
            const double w = p[0] * m.world_xform[c] + p[1] * m.world_xform[4 + c] +
                             p[2] * m.world_xform[8 + c] + m.world_xform[12 + c];
            if ((float)w < mlo[c]) mlo[c] = (float)w;
            if ((float)w > mhi[c]) mhi[c] = (float)w;
        }
    }
    std::memcpy(m.bounds_min, mlo, sizeof(mlo));
    std::memcpy(m.bounds_max, mhi, sizeof(mhi));
}

static void refresh_scene_world_bounds(Scene* scene) {
    float lo[3] = { 1e30f, 1e30f, 1e30f };
    float hi[3] = { -1e30f, -1e30f, -1e30f };
    for (int i = 0; i < scene->nmeshes; ++i) {
        const SceneMesh& mesh = scene->meshes[i];
        if (!mesh.visible || mesh.is_proto_only || mesh.nvertices <= 0) continue;
        for (int c = 0; c < 3; ++c) {
            lo[c] = std::min(lo[c], mesh.bounds_min[c]);
            hi[c] = std::max(hi[c], mesh.bounds_max[c]);
        }
    }
    if (scene->npoint_instances) for (int c = 0; c < 3; ++c) {
        lo[c] = std::min(lo[c], scene->point_bounds_min[c]);
        hi[c] = std::max(hi[c], scene->point_bounds_max[c]);
    }
    for (int i = 0; i < scene->ngaussian_fields; ++i) {
        const SceneGaussianField& field = scene->gaussian_fields[i];
        if (!field.visible || field.count == 0 || !field.splats) continue;
        for (int c = 0; c < 3; ++c) {
            lo[c] = std::min(lo[c], field.bounds_min[c]);
            hi[c] = std::max(hi[c], field.bounds_max[c]);
        }
    }
    std::memcpy(scene->bounds_min, lo, sizeof(lo));
    std::memcpy(scene->bounds_max, hi, sizeof(hi));
    scene->bounds_dirty = 0;
}

void ovr_scene_resolve_bounds(Scene* scene, ovr::source::PointInstanceTransforms* retained) {
    if (!scene || (!scene->point_bounds_dirty && !scene->bounds_dirty)) return;
    ovr::detail::WallProfile profile("scene-bounds-resolve", 0);
    if (scene->point_bounds_dirty) {
        if (retained) retained->resolveBounds(*scene);
        else ovr_refresh_point_instance_bounds(*scene);
    }
    profile.mark("point-bounds");
    if (scene->bounds_dirty) refresh_scene_world_bounds(scene);
    profile.mark("scene-bounds");
}

int ovr_scene_refresh_xforms(const ovr::source::SceneReadContext& read_context, Scene* s,
        const std::vector<ovr::scene::SelectionIdentity>* identities,
        ovr::source::PointInstanceTransforms* retained, bool* transformsChanged,
        ovr::scene::TransformChanges* changes, bool deferBounds, bool deferWorlds,
        bool preferPacked, bool rawPoseInputs,
        const char* const* boundedRoots, size_t boundedRootCount) {
    ovr::detail::WallProfile profile("scene-transform-refresh", read_context.readOrdinal());
    if (changes) changes->reset();
    auto* stage = read_context.sourceStage();
    if (!stage || !s) { g_err = "null arg"; return 0; }
    if (transformsChanged) *transformsChanged = false;
    // Certified subtree roots select meshes by their transform source path.
    std::vector<int> subset;
    const bool bounded = boundedRoots && [&] {
        auto* list = xform_path_list_for(s);
        const auto sources = list->meshSources(*s);
        const auto order = list->sourceOrder(*s);
        if (s->nmeshes <= 0 || sources.size() != size_t(s->nmeshes) || order.size() != sources.size())
            return false;
        const size_t bound = size_t(s->nmeshes) / 4;
        for (size_t r = 0; r < boundedRootCount; ++r) {
            const char* root = boundedRoots[r];
            if (!root || !root[0]) continue;
            if (root[0] == '/' && root[1] == '\0') return false;
            const std::string_view key(root);
            auto it = std::lower_bound(order.begin(), order.end(), key,
                [&](uint32_t row, std::string_view value) { return std::string_view(sources[row]) < value; });
            for (; it != order.end() && std::string_view(sources[*it]).substr(0, key.size()) == key; ++it)
                if (ovgl::detail::subtree_path_covers(root, sources[*it].c_str())) subset.push_back(int(*it));
            if (subset.size() > bound) return false;
        }
        std::sort(subset.begin(), subset.end());
        subset.erase(std::unique(subset.begin(), subset.end()), subset.end());
        return true;
    }();
    std::vector<std::array<double, 16>> world;
    if (bounded) {
        if (!subset.empty() && !read_world_matrices_batched(read_context, s, world, subset.data(),
                subset.size(), partial_xform_path_list_for(s))) return 0;
    } else if (!read_world_matrices_batched(read_context, s, world, nullptr, 0,
                                            xform_path_list_for(s))) return 0;
    if (changes) changes->meshes.reserve(world.size());
    profile.mark("mesh-worlds");
    std::vector<std::array<double, 16>> point_world;
    bool pointsChanged = false;
    if (retained && identities) {
        if (!retained->refresh(read_context, *s, *identities, pointsChanged, g_err,
                                changes && !deferWorlds ? &changes->points : nullptr,
                                deferBounds, deferWorlds, preferPacked, rawPoseInputs)) return 0;
        if (changes && deferWorlds) {
            changes->pointFactors = ovr::source::sharedPointInstanceFactors(*s);
            if (!changes->pointFactors || changes->pointFactors->size()!=s->npoint_instances) {
                changes->pointFactors.reset();
                g_err = "Point-instance factor coverage does not match the collected scene";
                return 0;
            }
            changes->pointFactorVersion = changes->pointFactors->version();
        }
    } else {
        if (identities && !ovr_point_instance_worlds(read_context, *s, *identities, point_world)) {
            g_err = ovgl_point_instancer_last_error();
            if (g_err.empty()) g_err = "Retained point-instance placement no longer matches the scene";
            return 0;
        }
        if (point_world.size() != s->npoint_instances) {
            g_err = "Point-instance transform refresh requires retained identities";
            return 0;
        }
        if (changes) changes->points.reserve(s->npoint_instances);
        // This complete snapshot has no retained factor provenance. Invalidate
        // only after all reads/allocations succeeded. Comparisons must use the
        // current committed worlds even if a prior GPU frame deferred doubles.
        ovr::source::resolvePointInstanceWorlds(*s);
        ovr::source::clearPointInstanceFactors(*s);
        for (uint32_t i = 0; i < s->npoint_instances; ++i) {
            const bool moved = std::memcmp(s->point_instances[i].world_xform,
                                           point_world[i].data(), sizeof(point_world[i])) != 0;
            pointsChanged |= moved;
            if (moved && changes) changes->points.push_back(i);
            std::copy_n(point_world[i].data(), 16, s->point_instances[i].world_xform);
        }
    }
    profile.mark("point-worlds");
    bool changed = pointsChanged;
    const size_t mesh_reads = bounded ? subset.size() : size_t(std::max(s->nmeshes, 0));
    for (size_t k = 0; k < mesh_reads; k++) {
        const int i = bounded ? subset[k] : int(k);
        SceneMesh& m = s->meshes[i];
        if (!m.path) continue;
        const bool moved = std::memcmp(m.world_xform, world[k].data(), sizeof(m.world_xform)) != 0;
        changed |= moved;
        if (moved && changes) changes->meshes.push_back(uint32_t(i));
        if (moved || !transformsChanged) {
            std::memcpy(m.world_xform, world[k].data(), sizeof(m.world_xform));
            refresh_mesh_world_bounds(m);
        }
    }
    if (bounded && profile.enabled())
        std::fprintf(stderr, "OVRMESHREFRESH ordinal=%llu roots=%zu meshes=%zu of=%d\n",
            static_cast<unsigned long long>(read_context.readOrdinal()), boundedRootCount,
            subset.size(), s->nmeshes);
    // Snapshot-only updates cannot retain dirty blocks, but can still defer
    // their full envelope until a CPU query actually needs it.
    if (s->npoint_instances && !(retained && identities) && (pointsChanged || !transformsChanged))
        s->point_bounds_dirty = s->bounds_dirty = 1;
    for (int i = 0; i < s->ngaussian_fields; ++i) {
        SceneGaussianField& field = s->gaussian_fields[i];
        if (!field.path) continue;
        read_inherited_world_matrix(read_context, field.path, field.world_xform);
        refresh_gaussian_world_bounds(field);
        changed = true;
    }
    if (changed || !transformsChanged) s->bounds_dirty = 1;
    // Eager callers also resolve obligations from earlier deferred updates.
    if (!deferBounds) ovr_scene_resolve_bounds(s, retained);
    profile.mark("bounds");
    if (transformsChanged) *transformsChanged = changed;
    if (changes) changes->complete = s->ngaussian_fields == 0;
    return 1;
}

extern "C" int ovgl_scene_refresh_xforms(ovstage_instance_t* stage,
                                         ovstage_ordinal_t ordinal, Scene* scene) {
    return ovr_scene_refresh_xforms(ovr::source::SceneReadContext(stage, ordinal), scene);
}

extern "C" int ovgl_scene_path_covers(const char* ancestor, const char* path) {
    return ovgl::detail::subtree_path_covers(ancestor, path);
}

bool ovgl_scene_expand_instance_paths(ovstage_instance_t* stage,
                                      const char* const* paths, size_t count,
                                      std::vector<std::string>& expanded) {
    expanded.clear();
    if (!stage || (!paths && count)) { g_err = "null arg"; return false; }
    if (!refresh_native_instances(stage)) return false;
    std::vector<std::string> input;
    for (size_t i = 0; i < count; ++i)
        if (paths[i]) input.emplace_back(paths[i]);
    expanded = g_native_instances.expand(input);
    return true;
}

// Existing opt-in: CPU wall timing only, with no GL synchronization.

// The caller has just refreshed the global census under the scene-build lock.
// It is reused only within this call, never across stages, frames or ordinals.
static int refresh_xforms_partial_with_current_instances(const ovr::source::SceneReadContext& read_context, Scene* s,
        const char* const* paths, size_t npaths) {
    ovr_scene_resolve_bounds(s);
    if (npaths == 0 || (s->nmeshes <= 0 && s->ngaussian_fields <= 0)) {

        return 1;
    }
    const ovgl::detail::SubtreePathSet roots(paths, npaths);
    auto selected = [&](const char* path) {
        if (roots.contains(path)) return true;

        const std::string backing = g_native_instances.backing_path(path);
        return roots.contains(backing.c_str());
    };

    /* Each listed path is a subtree root: a cached mesh at or under it moved
     * (a worldMatrix recompose propagates to every descendant). Meshes the
     * list does not cover keep their cached xform + bounds untouched -- that
     * is the entire saving over the full refresh. */
    std::vector<int> affected;
    for (int i = 0; i < s->nmeshes; i++) {
        const char* mesh_path = s->meshes[i].path;
        if (!mesh_path) continue;
        if (selected(mesh_path)) affected.push_back(i);
    }
    std::vector<int> affected_gaussians;
    for (int i = 0; i < s->ngaussian_fields; ++i) {
        const char* field_path = s->gaussian_fields[i].path;
        if (!field_path) continue;
        if (selected(field_path)) affected_gaussians.push_back(i);
    }
    if (affected.empty() && affected_gaussians.empty()) {

        return 1;
    }

    std::vector<std::array<double, 16>> world;
    const bool read_ok = affected.empty() ||
        read_world_matrices_batched(read_context, s, world,
                                    affected.data(), affected.size(),
                                    partial_xform_path_list_for(s));
    if (!read_ok) { return 0; }

    for (size_t k = 0; k < affected.size(); k++) {
        SceneMesh& m = s->meshes[(size_t)affected[k]];
        std::memcpy(m.world_xform, world[k].data(), sizeof(m.world_xform));
        refresh_mesh_world_bounds(m);
    }
    for (int index : affected_gaussians) {
        SceneGaussianField& field = s->gaussian_fields[index];
        read_inherited_world_matrix(read_context, field.path,
                                    field.world_xform);
        refresh_gaussian_world_bounds(field);
    }

    /* Scene-bounds fixup over the WHOLE cached mesh set: unaffected meshes
     * contribute their cached (still-valid) boxes, so the aggregate is what
     * the full refresh would have derived. Same accumulation rule and same
     * degenerate-empty guard as ovgl_scene_refresh_xforms. */
    refresh_scene_world_bounds(s);

    return 1;
}

extern "C" int ovgl_scene_refresh_xforms_partial(ovstage_instance_t* stage,
                                                 ovstage_ordinal_t ordinal, Scene* s,
                                                 const char* const* paths,
                                                 size_t npaths) {
    const ovr::source::SceneReadContext read_context(stage, ordinal);
    if (!stage || !s || (!paths && npaths > 0)) { g_err = "null arg"; return 0; }
    ovr_scene_resolve_bounds(s);
    if (npaths == 0 || (s->nmeshes <= 0 && s->ngaussian_fields <= 0)) {

        return 1;
    }
    const bool census_ok = refresh_native_instances(stage);
    if (!census_ok) { return 0; }
    return refresh_xforms_partial_with_current_instances(read_context, s, paths, npaths);
}

bool ovgl_scene_expand_and_refresh_xforms_partial(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* scene,
        const char* const* paths, size_t count,
        std::vector<std::string>& expanded) {
    const ovr::source::SceneReadContext read_context(stage, ordinal);
    expanded.clear();
    if (!stage || !scene || (!paths && count)) { g_err = "null arg"; return false; }
    // Expansion also serves the later light/gaussian gates, including scenes
    // with no meshes. Always obtain a fresh census, even at the same ordinal.
    if (!ovgl_scene_expand_instance_paths(stage, paths, count, expanded)) {

        return false;
    }
    std::vector<const char*> views;
    views.reserve(expanded.size());
    for (const auto& path : expanded) views.push_back(path.c_str());
    return refresh_xforms_partial_with_current_instances(read_context, scene, views.data(), views.size()) != 0;
}

int ovr_scene_refresh_lights(const ovr::source::SceneReadContext& read_context,
                             const ovr::source::SceneReadContext* viewport_context) {
    auto* stage = read_context.sourceStage();
    if (!stage) { g_err = "null arg"; return 0; }
    // Called only when a light or its ancestor changed; geometry-only native
    // transform windows retain the existing GPU light records.
    if (!read_scene_lights(read_context, viewport_context)) {
        if (g_err.empty()) g_err = "light discovery failed";
        return 0;
    }
    return 1;
}

int ovr_scene_refresh_dome(const ovr::source::SceneReadContext& read_context, Scene* scene) {
    auto* stage = read_context.sourceStage();
    if (!stage || !scene) { g_err = "null arg"; return 0; }
    scene->nlights_unsupported = 0;
    return read_scene_dome(read_context, scene) ? 1 : 0;
}

extern "C" int ovgl_scene_refresh_lights(ovstage_instance_t* stage, ovstage_ordinal_t ordinal) {
    return ovr_scene_refresh_lights(ovr::source::SceneReadContext(stage, ordinal), nullptr);
}
extern "C" int ovgl_scene_refresh_dome(ovstage_instance_t* stage,
                                       ovstage_ordinal_t ordinal, Scene* scene) {
    return ovr_scene_refresh_dome(ovr::source::SceneReadContext(stage, ordinal), scene);
}

size_t ovr_scene_release_geometry(Scene* scene) {
    size_t bytes = 0;
    if (!scene || !scene->meshes) return bytes;
    // Later references borrow earlier owners. Retire aliases before owners;
    // keep path, topology counts, material policy and bounds for live updates.
    for (int i = scene->nmeshes - 1; i >= 0; --i) {
        auto& mesh = scene->meshes[i];
        const auto* prototype = mesh.prototype_idx >= 0 && mesh.prototype_idx < i
            ? &scene->meshes[mesh.prototype_idx] : nullptr;
        bytes += release_scene_mesh_geometry(mesh, prototype);
    }
    return bytes;
}

extern "C" void ovgl_scene_free(Scene* s) {
    if (!s) return;
    ovr::source::clearPointInstanceFactors(*s);
    // Release the interned mesh-path list while the dictionary that owns it is
    // still live, and before the mesh paths it was built from are freed below.
    drop_xform_path_list(s);
    if (s->meshes) {
        for (int i = s->nmeshes - 1; i >= 0; --i) {
            SceneMesh& m = s->meshes[i];
            const SceneMesh* prototype = m.prototype_idx >= 0 && m.prototype_idx < i
                ? &s->meshes[m.prototype_idx] : nullptr;
            release_scene_mesh_payload(m, prototype);
        }
        std::free(s->meshes);
    }
    if (s->gaussian_fields) {
        for (int i = 0; i < s->ngaussian_fields; ++i) {
            release_gaussian_field(s->gaussian_fields[i]);
        }
        std::free(s->gaussian_fields);
    }
    std::free(s->point_instances);
    std::memset(s, 0, sizeof(*s));
}

extern "C" int ovgl_scene_textures(const GpuTextureData** out) {
    /* The one handoff to the GPU uploader: nothing may read pixel bytes until
     * every queued allocation and decode has completed. */
    join_texture_decodes();
    for (size_t index = 0; index < g_textures.size(); ++index) {
        const auto found = g_decode_done_by_buffer.find(g_texture_pixels[index].get());
        if (found != g_decode_done_by_buffer.end() &&
            found->second->load(std::memory_order_acquire) < 0)
            throw std::runtime_error("Texture allocation failed");
        publish_texture_storage(index);
    }
    if (out) *out = g_textures.data();
    return (int)g_textures.size();
}

bool ovgl_scene_texture_storage(size_t index, OvglTextureBytes& pixels,
                                OvglTextureBytes& mips) {
    if (index >= g_texture_pixels.size() || index >= g_texture_mips.size() ||
        !wait_texture_decode(index))
        return false;
    pixels=g_texture_pixels[index];
    mips=g_texture_mips[index];
    return true;
}

std::string ovgl_scene_texture_identity(size_t index) {
    return index < g_texture_reg.size() ? texture_decode_identity(g_texture_reg[index].content)
                                        : std::string();
}

void ovgl_scene_set_resident_textures(std::unordered_set<std::string> identities) {
    g_resident_texture_identities = std::move(identities);
}

void ovgl_scene_set_texture_decode_window(size_t bytes) { g_texture_decode_window = bytes; }

bool ovgl_scene_prefetch_texture(size_t index) {
    return index < g_texture_pixels.size() && prefetch_skipped_texture(index);
}

void ovgl_scene_release_texture_storage(size_t index) { release_texture_storage(index); }

void ovgl_scene_release_texture_scratch() noexcept {
    // The provider holds the collection lock through handoff and cleanup.
    // On failure, still join writers before dropping their registry entries.
    if (g_decodes_pending) {
        TextureDecodePool::instance().wait_all();
        g_decodes_pending = false;
    }
    g_textures.clear();
    g_texture_pixels.clear();
    g_texture_mips.clear();
    g_texture_index.clear();
    g_texture_content_index.clear();
    g_texture_reg.clear();
    g_texture_untaken.clear();
    g_decode_done_by_buffer.clear();
    g_pending_udim.clear();
    g_udim_atlas_layouts.clear();
    g_udim_index.clear();
    g_previous_texture_snapshot_owners.clear();
    g_previous_texture_snapshot_bytes = 0;
    g_skipped_texture_sources.clear();
    // Keep entries whose pixels the renderer released after uploading them: a later build skips
    // their decode.
    std::erase_if(g_texture_decode_memo, [](const auto &entry) {
        return (entry.second.pixels.expired() || entry.second.mips.expired()) &&
               !g_resident_texture_identities.contains(
                   texture_decode_identity(entry.second.content));
    });
    g_resident_texture_identities.clear();
    g_texture_decode_window = g_texture_decode_window_used = 0;
    std::lock_guard lock(g_decode_fail_mu);
    g_texture_allocation_error = {};
    g_decode_failures.clear();
}

extern "C" void ovgl_scene_set_upload_pump(ovgl_scene_upload_pump_fn fn,
                                           void* user) {
    /* Global build scratch: the caller installs/clears this inside the same
     * critical section that serializes ovgl_scene_build (ovgl.cpp's
     * g_scene_build_mutex), so no other build can observe it. */
    g_upload_pump = fn;
    g_upload_pump_user = user;
}

extern "C" int ovgl_scene_take_ready_textures(int* out_indices,
                                              GpuTextureData* out_textures,
                                              int max_count) {
    if (!out_indices || !out_textures || max_count <= 0) return 0;
    int n = 0;
    for (size_t k = 0; k < g_texture_untaken.size() && n < max_count;) {
        const int index = g_texture_untaken[k];
        /* Ready = the buffer's decode job signalled completion, or the pixels
         * were never queued this build (memo hit from a previous build — the
         * build-top join guarantees those — or an inline decode). Acquire
         * pairs with the worker's release: the pixel + mip bytes are visible
         * to this thread before the GL upload reads them. */
        const std::vector<uint8_t>* buffer = g_texture_pixels[(size_t)index].get();
        auto it = g_decode_done_by_buffer.find(buffer);
        if (it != g_decode_done_by_buffer.end()) {
            const int ready = it->second->load(std::memory_order_acquire);
            if (ready < 0) {
                join_texture_decodes();
                throw std::runtime_error("Texture allocation failed");
            }
            if (!ready) {
                ++k;
                continue;
            }
        }
        publish_texture_storage(size_t(index));
        out_indices[n] = index;
        /* By value: completed pixel/mip buffers never resize again, so the
         * published pointers stay valid for the caller's immediate upload. is_srgb is the value at
         * take time — a later demote of this entry is the batch uploader's
         * problem (it re-uploads on colour-space mismatch). */
        out_textures[n] = g_textures[(size_t)index];
        ++n;
        g_texture_untaken[k] = g_texture_untaken.back();
        g_texture_untaken.pop_back();
    }
    return n;
}

extern "C" int ovgl_scene_materials(const GpuMaterialParams** out) {
    if (out) *out = g_materials.data();
    return (int)g_materials.size();
}

extern "C" int ovgl_scene_lights(const GpuLight** out) {
    if (out) *out = g_lights.data();
    return (int)g_lights.size();
}

std::vector<std::string> ovgl_scene_light_prim_paths() {
    // Snapshot the reserved roots independently of shared scene-build scratch.
    std::vector<std::string> all;
    all.reserve(g_light_paths.size() + g_dome_paths.size());
    all.insert(all.end(), g_light_paths.begin(), g_light_paths.end());
    all.insert(all.end(), g_dome_paths.begin(), g_dome_paths.end());

    return all;
}

extern "C" const char* ovgl_scene_last_error(void) { return g_err.c_str(); }

extern "C" const char* ovr_scene_transform_source(const Scene* scene, const char* path) {
    const auto* sources = xform_path_list_for(scene);
    const auto source = sources->subset_transform_sources.find(path);
    return source == sources->subset_transform_sources.end() ? path : source->second.c_str();
}

namespace ovr::materials {
bool isMdlTexture(int index) { return g_mdl_textures.count(index) != 0; }
bool isMdlMaterial(int index) { return g_mdl_materials.count(index) != 0; }
}
