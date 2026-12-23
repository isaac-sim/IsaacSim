#include "context.h"
#include <array>
#include <optional>
#include "material_summary.h"
#include "mdl_presets.h"
#include "material_capture.h"
#include "material_binding_memo.h"

namespace ovr::provider::collection {

#ifdef OVR_BUILD_MDL
uint32_t initial_mdl_image_dimension(){
    return g_minimal_materials ? kFastDiffuseMdlImageDimension :
        kGeneralMdlImageDimension;
}
#endif

#ifdef OVR_BUILD_MDL
ovr::materials::MaterialSystem& mdl_system(){
    if (!g_mdl_session)
        throw std::logic_error("MDL material preparation has no scene owner");
    if (!*g_mdl_session) {
        ovr::detail::WallProfile wall("mdl-session", 0);
        *g_mdl_session = ovr::materials::acquireSharedMaterialSystem();
        wall.mark("acquire");
        (*g_mdl_session)->beginScene();
        wall.mark("begin-scene");
    }
    return **g_mdl_session;
}
#endif

void default_material(GpuMaterialParams* m){
    std::memset(m, 0, sizeof(*m));
    m->base_color[0]=m->base_color[1]=m->base_color[2]=0.62f; m->base_color[3]=1.0f;
    // Neutral mid-gray (0.62) matte-ish plastic for the unresolved-material fallback
    // (e.g. g1's MDL OmniPBR, which doesn't read as a UsdPreviewSurface). roughness 0.55:
    // raising it further pulls the IBL toward the cosine-averaged env *irradiance* (a very
    // saturated blue for the clear-sky table_mountain HDR), which turns floors/feet blue --
    // the real "blue flashes" fix is the IBL chroma clamp in the PBR shader, not roughness.
    m->metallic=0.0f; m->roughness=0.55f; m->opacity=1.0f; m->ior=1.5f; m->occlusion=1.0f;
    m->normal_scale=1.0f; m->udim_scale_u=1.0f; m->udim_scale_v=1.0f;
    for (int i = 0; i < 8; i++) m->tex_indices[i] = -1;
    m->opacity_texture_channel = 0;
    m->roughness_texture_channel = 1;
    m->metallic_texture_channel = 2;
    m->specular_color[0]=m->specular_color[1]=m->specular_color[2]=m->specular_color[3]=1.0f;
    m->roughness_tex_scale = 1.0f;
}

int texture_output_channel(const std::string& target, int fallback){
    const size_t dot = target.rfind('.');
    if (dot == std::string::npos) return fallback;
    const size_t colon = target.rfind(':');
    const size_t begin = colon != std::string::npos && colon > dot ? colon + 1 : dot + 1;
    const std::string output = target.substr(begin);
    // Match Storm's vector-to-scalar accessor: take the first component.
    // OpenUSD v26.08 hdSt/codeGen.cpp: _EmitScalarAccessor and
    // _GetFlatTypeSwizzleString. Explicit scalar outputs retain their channel.
    if (output == "r" || output == "rgb") return 0;
    if (output == "g") return 1;
    if (output == "b") return 2;
    if (output == "a") return 3;
    return fallback;
}

std::string connection_prim_path(std::string target){
    if (target.empty() || target[0] != '/') return "";
    const size_t dot = target.rfind('.');
    if (dot != std::string::npos) target.resize(dot);
    return target;
}

bool exact_texture_arithmetic_input(const ovr::source::SceneReadContext& read_context,
                                    const std::string& node, const char* expected_id,
                                    float expected_in2, std::string& input_node){
    input_node.clear();
    if (read_str_attr(read_context, node, "info:id") != expected_id) return false;
    if (!read_str_attr(read_context, node, "inputs:in2.connect").empty()) return false;
    const float in2 = read_scalar(read_context, node, "inputs:in2", std::numeric_limits<float>::quiet_NaN());
    if (!std::isfinite(in2) || std::fabs(in2 - expected_in2) > 1e-6f) return false;
    input_node = connection_prim_path(
        read_str_attr(read_context, node, "inputs:in1.connect"));
    return !input_node.empty();
}

std::string texture_image_source_path(const ovr::source::SceneReadContext& read_context,
                                      std::string target, int texture_slot){
    std::string node = connection_prim_path(std::move(target));
    if (node.empty()) return "";
    if (!read_asset_resolved(read_context, node, "inputs:file").empty()) return node;
    if (texture_slot != TEX_NORMAL) return "";

    std::string multiply;
    if (!exact_texture_arithmetic_input(read_context, node, "ND_subtract_vector3FA", 1.0f, multiply))
        return "";
    std::string image;
    if (!exact_texture_arithmetic_input(read_context, multiply, "ND_multiply_vector3FA", 2.0f, image))
        return "";
    if (read_str_attr(read_context, image, "info:id") != "ND_image_vector3") return "";
    return read_asset_resolved(read_context, image, "inputs:file").empty() ? "" : image;
}

std::string bound_material_path(const ovr::source::SceneReadContext& read_context,
                                const std::string& prim,
                                const std::unordered_map<std::string, std::string>& subset_fallback,
                                MaterialBindingMemo& memo){
    std::string mat = memo.resolve(prim, [&](const std::string& path) {
        return read_str_attr(read_context, path, "material:binding");
    });
    if (mat.empty() || mat[0] != '/') {
        auto sub = subset_fallback.find(prim);
        if (sub != subset_fallback.end()) mat = sub->second;
    }
    return (!mat.empty() && mat[0] == '/') ? mat : "";
}

std::vector<std::string> material_shader_candidates(const ovr::source::SceneReadContext& read_context,
                                                    const std::string& mat){
    std::vector<std::string> candidates;
    std::unordered_set<std::string> seen;
    for (const char* output : kMaterialOutputAttrs) {
        std::string target = read_str_attr(read_context, mat, output);
        if (target.empty() || target[0] != '/') continue;
        target = resolve_material_connection(read_context, target);
        /* The target is normally a property path (".../Shader.outputs:surface"). */
        const size_t dot = target.rfind('.');
        if (dot != std::string::npos) target.resize(dot);
        if (seen.insert(target).second) candidates.push_back(std::move(target));
    }
    return candidates;
}

std::string material_shader_path(const ovr::source::SceneReadContext& read_context,
                                 const std::string& mat,
                                 const std::unordered_map<std::string, std::string>& child_shaders){
    if (mat.empty() || mat[0] != '/') return "";
    // Resolve authored terminal connections before the structural child lookup.
    // A missing terminal is unresolved, never an invented child path.
    const std::vector<std::string> candidates = material_shader_candidates(read_context, mat);
    for (const std::string& candidate : candidates) {
        std::vector<uint8_t> prim_type;
        if (read_attr_host(read_context, candidate, "usd-prim-type", prim_type) &&
            !prim_type.empty()) {
            return candidate;
        }
    }
    // Preserve support for actual child Shader prims without a usable output.
    const auto child = child_shaders.find(mat);
    if (child != child_shaders.end()) return child->second;

    static std::atomic<int> logged_fallbacks{ 0 };
    if (logged_fallbacks.fetch_add(1, std::memory_order_relaxed) < 3) {
        /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
        std::fprintf(stderr,
            "[ovr] material %s: no populated surface terminal (%zu connection candidate(s)) "
            "and no child Shader prim; using display color/opacity fallback\n",
            mat.c_str(), candidates.size());
    }
    return {};
}

#ifdef OVR_BUILD_MDL
int register_mdl_texture(const ovr::materials::PreparedTexture& texture){
    auto found=g_texture_index.find(texture_binding_key(texture.key,false));
    if(found!=g_texture_index.end()) return found->second;
    const int index=register_texture(texture.key,false,texture.pixels,
        std::make_shared<std::vector<uint8_t>>(),texture.width,texture.height,{});
    g_mdl_textures.insert(index);
    return index;
}
#endif

#ifdef OVR_BUILD_MDL
ovr::mdl::MaterialSource resolve_mdl_material(
    const ovr::source::SceneReadContext& read_context,const std::string& shader){
    ovr::materials::StageMaterialAccess access;
    access.asset=[&](const std::string& path,const std::string& attr) { return read_asset_resolved(read_context,path,attr); };
    access.string=[&](const std::string& path,const std::string& attr) { return read_str_attr(read_context,path,attr); };
    access.connection=[&](const std::string& path,const std::string& attr) { return texture_input_connection(read_context,path,attr); };
    access.assetValue=[&](const std::string&,const std::string&,
                          const std::vector<uint8_t>& bytes,
                          ovstage_attribute_semantic_t semantic) {
        return decode_asset_resolved(read_context.sourceStage(),bytes,semantic);
    };
    access.stringValue=[&](const std::string& path,const std::string& attr,
                           const std::vector<uint8_t>& bytes,
                           ovstage_attribute_semantic_t semantic) {
        return native_instances_for(read_context).remap_target(path,
            decode_str_attr_unmapped(read_context.sourceStage(),path,attr,bytes,semantic));
    };
    access.raw=[&](const std::string& path,const std::string& attr,std::vector<uint8_t>& bytes,
                   ovstage_attribute_semantic_t& semantic,DLDataType& type) {
        return read_attr_host(read_context,path,attr,bytes,&semantic,&type);
    };
    return ovr::materials::readMaterialSource(*g_mdl_system,access,shader);
}
#endif

#ifdef OVR_BUILD_MDL
std::shared_ptr<const ovr::materials::CapturedMaterialStage>
capture_mdl_inputs(const ovr::source::SceneReadContext& read_context,
                   const std::vector<std::pair<std::string,uint32_t>>& slots){
    auto captured=std::make_shared<ovr::materials::CapturedMaterialStage>();
    std::vector<std::string> pending;
    std::unordered_set<std::string> seen;
    for(const auto& [shader,slot]:slots)
        if(seen.insert(shader).second) pending.push_back(shader);
    size_t inputBytes=0;
    for(size_t i=0;i<pending.size();++i) {
        const std::string path=pending[i];
        std::unordered_set<std::string> names;
        const auto addNames=[&](const std::string& sourcePath) {
            if (!read_context.hasCompletePrim(sourcePath))
                throw std::runtime_error("Background material capture requires complete input discovery: " + sourcePath);
            const auto addName = [&](const std::string& name) {
                if(name.rfind("inputs:",0)==0 ||
                   name=="info:mdl:sourceAsset" ||
                   name=="info:mdl:sourceAsset:subIdentifier")
                    names.insert(name);
            };
            if (const auto* columns = read_context.snapshotColumns(sourcePath)) {
                for (const auto& [name, column] : *columns) addName(name);
            } else if (read_context.numericSnapshot()) {
                for (const auto& name : read_context.snapshotAttributeNames(sourcePath)) addName(name);
            }
        };
        addNames(path);
        const std::string backing=native_instances_for(read_context).backing_path(path);
        if(backing!=path) addNames(backing);
        auto& attrs=captured->prims[path];
        attrs.reserve(names.size());
        for(const std::string& name:names) {
            ovr::materials::CapturedMaterialValue value;
            if(!read_attr_host(read_context,path,name,value.bytes,
                               &value.semantic,&value.type)) continue;
            inputBytes+=value.bytes.size();
            const bool textLike=value.semantic!=OVSTAGE_SEMANTIC_NONE ||
                (value.type.code==kDLUInt &&
                 (value.type.bits==8 || value.type.bits==64)) ||
                (value.type.code==kDLInt && value.type.bits==8);
            if(textLike) {
                if(value.semantic!=OVSTAGE_SEMANTIC_ASSET_PATH_ID)
                    value.stringValue=native_instances_for(read_context).remap_target(path,
                        decode_str_attr_unmapped(read_context.sourceStage(),path,
                                                 name,value.bytes,value.semantic));
                if(value.semantic!=OVSTAGE_SEMANTIC_CONNECTION_PATH_ID)
                    value.assetValue=decode_asset_resolved(
                        read_context.sourceStage(),value.bytes,value.semantic);
            }
            attrs.emplace(name,std::move(value));
        }
        std::unordered_set<std::string> inputNames;
        for(const auto& [name,value]:attrs) {
            if(name.rfind("inputs:",0)!=0) continue;
            if(name.size()>8 && name.ends_with(".connect"))
                inputNames.insert(name.substr(0,name.size()-8));
            else inputNames.insert(name);
        }
        const auto access=captured->access();
        for(const auto& input:inputNames) {
            const std::string target=access.connection(path,input);
            const std::string node=connection_prim_path(target);
            if(!node.empty() && seen.insert(node).second)
                pending.push_back(node);
        }
    }
    if(std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr,"OVR MDL captured-inputs paths=%zu columns=%zu bytes=%zu\n",
                     captured->prims.size(),
                     [&] {size_t total=0;for(const auto& [path,attrs]:captured->prims)
                           total+=attrs.size();return total;}(),inputBytes);
    return captured;
}
#endif

#ifdef OVR_BUILD_MDL
float mdl_opacity_threshold(const ovr::source::SceneReadContext& context,
                            const std::string& shader){
    const bool alpha=read_bool_attr(context,shader,"inputs:enable_alpha",
        read_bool_attr(context,shader,"inputs:enable_opacity",true));
    if(alpha && read_bool_attr(context,shader,"inputs:enable_alpha_cutout",
        read_bool_attr(context,shader,"inputs:enable_opacity_cutout",false)))
        return read_scalar(context,shader,"inputs:alpha_cutout_cutoff",1.f);
    return 0;
}
#endif

#ifdef OVR_BUILD_MDL
bool read_mdl_material(const ovr::source::SceneReadContext& read_context,
    const std::string& shader,GpuMaterialParams* out,float base[3]){
    using namespace ovr::mdl;
    auto source=read_asset_resolved(read_context,shader,"info:mdl:sourceAsset");
    if(source.empty()) return false;
    if(g_capture_mdl_sources) {
        g_mdl_shaders.insert(shader);
        return false;
    }
    if(!g_mdl_system) g_mdl_system=&mdl_system();
    g_mdl_system->setSceneUnits(g_mdl_scene_units);
    auto foundSource=g_resolved_mdl.find(shader);
    std::optional<MaterialSource> missingSource;
    if(foundSource==g_resolved_mdl.end()) {
        try {
            missingSource.emplace(resolve_mdl_material(read_context,shader));
        } catch(const std::bad_alloc&) {
            throw;
        } catch(const std::exception& error) {
            // An unresolvable source (a remote module URL without a local
            // copy, as in DSX's Omniverse content references) uses the same
            // MDL-family approximation as a failed preparation below.
            std::fprintf(stderr,"OVR MDL general approximation shader=%s reason=%s\n",
                shader.c_str(),error.what());
            material_summary().approximated(error.what());
            return false;
        }
    }
    const MaterialSource& resolved=foundSource==g_resolved_mdl.end()
        ? *missingSource : foundSource->second;
    if(g_background_bake_collection) {
        // Keep the established authored-family approximation while full MDL
        // prepares in the worker. That is also the stable fallback if the SDK
        // rejects a live-state expression (notably OmniPBR in Warehouse).
        if(foundSource==g_resolved_mdl.end())
            g_resolved_mdl.emplace(shader,std::move(*missingSource));
        g_mdl_shaders.insert(shader);
        return false;
    }
    if(g_program_collection) {
        const bool prepared=g_minimal_materials ? g_direct_mdl.count(shader) :
                                                   g_direct_raster_mdl.count(shader);
        if(!prepared) {
            std::string recipe;
            try { recipe=ovr::materials::MaterialSystem::key(resolved); }
            catch(const std::bad_alloc&) { throw; }
            catch(const std::exception&) { return false; }
            if(g_failed_direct_recipes.count(recipe)) {
                if(g_reported_direct_failures.insert(recipe).second)
                    std::fprintf(stderr,"OVR MDL direct fallback shader=%s reason=unsupported prewarmed recipe\n",
                        shader.c_str());
                if(g_minimal_materials) return false;
            } else {
                try {
                    if(g_minimal_materials)
                        g_direct_mdl.emplace(shader,g_mdl_system->prepareDiffusePrograms(
                            std::span<const MaterialSource>(&resolved,1),
                            initial_mdl_image_dimension()).front());
                    else
                        g_direct_raster_mdl.emplace(shader,g_mdl_system->prepareRasterPrograms(
                            std::span<const MaterialSource>(&resolved,1),
                            initial_mdl_image_dimension()).front());
                } catch(const std::exception& error) {
                    g_failed_direct_recipes.insert(recipe);
                    if(g_reported_direct_failures.insert(recipe).second)
                        std::fprintf(stderr,"OVR MDL direct fallback shader=%s reason=%s\n",
                            shader.c_str(),error.what());
                    if(g_minimal_materials) return false;
                }
            }
        }
        if(g_minimal_materials ? g_direct_mdl.count(shader) :
                               g_direct_raster_mdl.count(shader)) {
            default_material(out);
            // Geometry conversion already reverses V for legacy textures. Direct
            // MDL source images use authored coordinates, so cancel that reversal.
            out->v_flip=1;
            std::fill_n(out->base_color,3,1.f);
            std::fill_n(base,3,1.f);
            g_mdl_shaders.insert(shader);
            return true;
        }
        // The general raster profile preserves exceptional MDL materials with
        // the existing full preparation path below. The fast diffuse profile
        // keeps its explicit cheap approximation for unsupported expressions.
    }
    auto key=ovr::materials::MaterialSystem::key(resolved);
    auto prepared=g_prepared_mdl.find(key);
    if(prepared!=g_prepared_mdl.end()) {
        *out=prepared->second; std::copy_n(out->base_color,3,base);
        g_mdl_shaders.insert(shader); return true;
    }
    if(g_program_collection && !g_minimal_materials &&
       g_mdl_system->bakeKnownImpossible(key)) {
        // The same distilled expression failed the baker's unconditional
        // live-state audit during direct-program prewarming. Recompiling it
        // through the legacy baker cannot succeed; use the existing authored
        // MDL-family approximation without another SDK transaction.
        std::fprintf(stderr,
            "OVR MDL general approximation shader=%s reason=prewarmed UV bake live-state rejection\n",
            shader.c_str());
        material_summary().approximated("MDL expression requires live shading state outside the UV bake profile");
        return false;
    }
    g_mdl_system->setMinimalShading(g_minimal_materials);
    // OmniPBR applies texture_scale/texture_translate to UV set zero before
    // every texture lookup, and the UV bake samples the result over UV [0,1]:
    // a scale of 0.5 baked a quarter of the texture and repeated it (the
    // extended/materials/project_uvw checker lost its colour markers), a
    // scale of 8 squeezed 64 tiles into one 256-texel bake. Bake the texture
    // untransformed and apply the same affine map to the vertex UVs instead
    // (GpuMaterialParams::mdl_uv_transform, MaterialVertexInputs): MDL samples
    // at uv * s + t with v up; resident coordinates are (u, 1 - v), so the
    // resident map is scale (sx, sy) and offset (tx, 1 - sy - ty).
    // OVR_MDL_UV_TRANSFORM_BAKE=1 keeps the transform inside the bake.
    std::array<float,4> uvTransform{0,0,0,0};
    MaterialSource baked=resolved;
    // The mesh streams texture space N in set zero (material_coordinates):
    // bake the material on set zero.
    if(const auto space=baked.arguments.find("uv_space_index");
       space!=baked.arguments.end() && space->second.numbers.size()==1 && space->second.numbers[0]>0)
        space->second.numbers[0]=0;
    {
        static const bool keepInBake=[] {
            const char* value=std::getenv("OVR_MDL_UV_TRANSFORM_BAKE");
            return value && *value=='1';
        }();
        const auto number2=[&](const char* name,std::array<double,2> fallback) {
            const auto found=baked.arguments.find(name);
            if(found==baked.arguments.end()) return std::optional<std::array<double,2>>(fallback);
            if(found->second.numbers.size()!=2) return std::optional<std::array<double,2>>();
            return std::optional<std::array<double,2>>({found->second.numbers[0],found->second.numbers[1]});
        };
        const auto rotate=baked.arguments.find("texture_rotate");
        const bool rotated=rotate!=baked.arguments.end() &&
            (rotate->second.numbers.size()!=1 || rotate->second.numbers[0]!=0);
        const auto scale=number2("texture_scale",{1,1}), translate=number2("texture_translate",{0,0});
        // The detail layer has its own transform; move the map only when it
        // matches (or the detail transform is unauthored and unused).
        const auto detailScale=number2("detail_texture_scale",{1,1}),
                   detailTranslate=number2("detail_texture_translate",{0,0});
        // An authored empty asset (@@, as on the SimReady warehouse floors) samples nothing, so its detail
        // transform must not keep the material's own transform inside the bake.
        const auto detailTexture=[&](const char* name) {
            const auto found=baked.arguments.find(name);
            return found!=baked.arguments.end() && (!found->second.text.empty() || found->second.call);
        };
        const bool detailUsed=detailTexture("detail_normalmap_texture") || detailTexture("detail_texture");
        const bool family=baked.module.find("OmniPBR")!=std::string::npos;
        if(!keepInBake && family && !rotated && scale && translate && detailScale && detailTranslate &&
           (*scale!=std::array<double,2>{1,1} || *translate!=std::array<double,2>{0,0}) &&
           (*scale)[0]>0 && (*scale)[1]>0 &&
           (!detailUsed || (*detailScale==*scale && *detailTranslate==*translate))) {
            uvTransform={float((*scale)[0]),float((*scale)[1]),float((*translate)[0]),
                         float(1-(*scale)[1]-(*translate)[1])};
            for(const char* name:{"texture_scale","detail_texture_scale"})
                if(baked.arguments.count(name)) baked.arguments[name].numbers={1,1};
            for(const char* name:{"texture_translate","detail_texture_translate"})
                if(baked.arguments.count(name)) baked.arguments[name].numbers={0,0};
        }
    }
    std::shared_ptr<const ovr::materials::PreparedMaterial> material;
    float projection=0;
    try {
        material=g_mdl_system->prepare(baked,*out);
    } catch(const std::bad_alloc&) {
        throw;
    } catch(const std::exception& error) {
        // OmniPBR's project_uvw maps textures by a cubic projection of the
        // world or object position, which reads live state. Prepare the same
        // material on UV set zero and let vertex upload write box-projected
        // coordinates there (GpuMaterialParams::uv_projection,
        // MaterialVertexInputs). World space is approximated in object space.
        // OVR_MDL_PROJECT_UVW_FALLBACK=0 restores the general approximation.
        const auto projected=resolved.arguments.find("project_uvw");
        static const bool uvFallback=[] {
            const char* value=std::getenv("OVR_MDL_PROJECT_UVW_FALLBACK");
            return !(value && *value=='0');
        }();
        if(uvFallback && projected!=resolved.arguments.end() &&
           projected->second.numbers.size()==1 && projected->second.numbers[0]!=0) {
            MaterialSource flat=baked;
            flat.arguments["project_uvw"].numbers[0]=0;
            try {
                material=g_mdl_system->prepare(flat,*out);
                const auto world=resolved.arguments.find("world_or_object");
                projection=world!=resolved.arguments.end() && world->second.numbers.size()==1 &&
                    world->second.numbers[0]!=0 ? 2.f : 1.f;
                static std::atomic<size_t> reported{0};
                if(reported.fetch_add(1,std::memory_order_relaxed)<3)
                    std::fprintf(stderr,"OVR MDL project_uvw as cubic UV0 projection (%s space) shader=%s\n",
                        projection==2 ? "world approximated in object" : "object", shader.c_str());
            } catch(const std::bad_alloc&) {
                throw;
            } catch(const std::exception&) { material.reset(); }
        }
        if(!material) {
            // The ordinary material reader below has a documented MDL-family
            // approximation. An unsupported live expression must not abort the
            // entire Lit scene; leave the failure visible in the load log.
            std::fprintf(stderr,"OVR MDL general approximation shader=%s reason=%s\n",
                shader.c_str(),error.what());
            material_summary().approximated(error.what());
            return false;
        }
    }
    *out=material->params;
    out->uv_projection=projection;
    std::copy(uvTransform.begin(),uvTransform.end(),out->mdl_uv_transform);
    for(auto& textureIndex:out->tex_indices)
        if(textureIndex>=0)
            textureIndex=register_mdl_texture(*material->textures.at(size_t(textureIndex)));
    std::copy_n(out->base_color,3,base);
    g_prepared_mdl.emplace(std::move(key),*out);
    g_mdl_shaders.insert(shader);
    return true;
}
#endif

bool read_material(const ovr::source::SceneReadContext& read_context,
                   const std::string& shader, GpuMaterialParams* out, float base_out[3],
                   ovgl::detail::UsdzArchiveCache& archive_cache){
    default_material(out);
    if (shader.empty()) return false;
#ifdef OVR_BUILD_MDL
    if(read_mdl_material(read_context,shader,out,base_out)) {
        out->opacity_threshold=mdl_opacity_threshold(read_context,shader);
        return true;
    }
    const bool priorTextureCapture=g_deferred_texture_capture;
    g_deferred_texture_capture=g_background_bake_collection && g_minimal_materials &&
        g_mdl_shaders.count(shader);
    struct TextureCaptureGuard {
        bool prior;
        ~TextureCaptureGuard() {g_deferred_texture_capture=prior;}
    } textureCaptureGuard{priorTextureCapture};
#endif
    const uint64_t attr_hits_before = g_attr_read_hits;
    float c[3];
    if (read_color3(read_context, shader, "inputs:diffuseColor", c)) {
        out->base_color[0]=c[0]; out->base_color[1]=c[1]; out->base_color[2]=c[2];
        base_out[0]=c[0]; base_out[1]=c[1]; base_out[2]=c[2];
    }
    out->metallic  = read_scalar(read_context, shader, "inputs:metallic", 0.0f);
    out->roughness = read_scalar(read_context, shader, "inputs:roughness", 0.5f);
    out->occlusion = std::clamp(read_scalar(read_context, shader, "inputs:occlusion", 1.0f), 0.0f, 1.0f);
    out->ior       = read_scalar(read_context, shader, "inputs:ior", 1.5f);
    out->opacity = read_scalar(read_context, shader, "inputs:opacity", 1.0f);
    out->opacity_threshold = read_scalar(read_context, shader, "inputs:opacityThreshold", 0.0f);
    out->clearcoat = read_scalar(read_context, shader, "inputs:clearcoat", 0.0f);
    out->clearcoat_roughness = read_scalar(read_context, shader, "inputs:clearcoatRoughness", 0.01f);
    out->use_specular_workflow = read_bool_attr(read_context, shader, "inputs:useSpecularWorkflow", false) ? 1 : 0;
    if (read_color3(read_context, shader, "inputs:specularColor", c)) {
        out->specular_color[0] = c[0];
        out->specular_color[1] = c[1];
        out->specular_color[2] = c[2];
        out->specular_color[3] = 1.0f;
    }
    if (read_color3(read_context, shader, "inputs:emissiveColor", c)) {
        out->emissive_color[0]=c[0]; out->emissive_color[1]=c[1]; out->emissive_color[2]=c[2];
        /* UsdPreviewSurface's emissiveColor is already the emitted radiance colour; it has
         * no separate intensity input. The built-in shader stores an internal multiplier in
         * .a, so an authored constant must explicitly enable it. */
        out->emissive_color[3]=1.0f;
    }

    /* ── USD-embedded MaterialX terminal nodes ───────────────────────────────────────────
     * MaterialX authored into USD has a normal UsdShade material binding, but chooses the
     * terminal through outputs:mtlx:surface and names its PBR inputs differently from
     * UsdPreviewSurface.  Map the two ubiquitous terminal nodes to the renderer's built-in PBR
     * model.  This is intentionally a direct-constant subset: it does not pretend to evaluate
     * arbitrary MaterialX node graphs or raw .mtlx documents (which require MaterialX codegen). */
    const std::string shader_id = read_str_attr(read_context, shader, "info:id");
    const bool is_mtlx_terminal =
        shader_id == "ND_standard_surface_surfaceshader" ||
        shader_id == "ND_open_pbr_surface_surfaceshader";
    if (is_mtlx_terminal) {
        const bool is_standard_surface = shader_id == "ND_standard_surface_surfaceshader";
        /* Both nodedefs default their transmission tint and emission colour to white.  The
         * generic PBR defaults are black for those fields, so establish the MaterialX defaults
         * before applying any authored direct constants. */
        out->transmission_color[0] = 1.0f;
        out->transmission_color[1] = 1.0f;
        out->transmission_color[2] = 1.0f;
        out->emissive_color[0] = 1.0f;
        out->emissive_color[1] = 1.0f;
        out->emissive_color[2] = 1.0f;
        /* The MaterialX nodedefs for both supported direct terminals default to a neutral
         * .8 base colour.  Those defaults are not materialized as USD shader attributes. */
        out->base_color[0] = 0.8f;
        out->base_color[1] = 0.8f;
        out->base_color[2] = 0.8f;
        base_out[0] = 0.8f;
        base_out[1] = 0.8f;
        base_out[2] = 0.8f;
        out->emissive_color[3] = is_standard_surface
            ? read_scalar(read_context, shader, "inputs:emission", 0.0f)
            : read_scalar(read_context, shader, "inputs:emission_luminance", 0.0f);
        if (read_color3(read_context, shader, "inputs:base_color", c)) {
            out->base_color[0] = c[0]; out->base_color[1] = c[1]; out->base_color[2] = c[2];
            base_out[0] = c[0]; base_out[1] = c[1]; base_out[2] = c[2];
        }
        /* Standard Surface calls the diffuse lobe multiplier `base`; OpenPBR calls the
         * equivalent input `base_weight`.  Folding it into the renderer's base colour is the
         * direct-constant approximation of that lobe without MaterialX code generation. */
        const float base_weight = is_standard_surface
            ? read_scalar(read_context, shader, "inputs:base", 1.0f)
            : read_scalar(read_context, shader, "inputs:base_weight", 1.0f);
        out->base_color[0] *= base_weight;
        out->base_color[1] *= base_weight;
        out->base_color[2] *= base_weight;
        base_out[0] = out->base_color[0];
        base_out[1] = out->base_color[1];
        base_out[2] = out->base_color[2];
        out->metallic = read_scalar(read_context, shader, "inputs:metalness",
                        read_scalar(read_context, shader, "inputs:base_metalness", out->metallic));
        /* These direct terminals do not materialize nodedef defaults into the USD shader.
         * Preserve their authored MaterialX defaults instead of inheriting the generic
         * UsdPreviewSurface fallback (.5): Standard Surface=.2, OpenPBR=.3. */
        out->roughness = read_scalar(read_context, shader, "inputs:specular_roughness",
                                     is_standard_surface ? 0.2f : 0.3f);
        out->ior = read_scalar(read_context, shader, "inputs:specular_IOR",
                   read_scalar(read_context, shader, "inputs:specular_ior", out->ior));
        if (is_standard_surface && read_color3(read_context, shader, "inputs:opacity", c)) {
            /* Standard Surface opacity is color3 while the portable PBR shader has a scalar
             * alpha.  Use perceptual luminance as the stable scalar approximation. */
            out->opacity = 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2];
        } else {
            out->opacity = read_scalar(read_context, shader, "inputs:opacity",
                           read_scalar(read_context, shader, "inputs:geometry_opacity", out->opacity));
        }
        out->clearcoat = read_scalar(read_context, shader, "inputs:coat",
                         read_scalar(read_context, shader, "inputs:coat_weight", out->clearcoat));
        /* Standard Surface inherits coat_roughness=.1 from its nodedef; OpenPBR defaults to
         * zero. Direct USD terminals omit inherited values, so do not fall back to generic PBR. */
        out->clearcoat_roughness = read_scalar(read_context, shader, "inputs:coat_roughness",
                                   is_standard_surface ? 0.1f : 0.0f);
        if (read_color3(read_context, shader, "inputs:emission_color", c)) {
            out->emissive_color[0] = c[0];
            out->emissive_color[1] = c[1];
            out->emissive_color[2] = c[2];
        }
        if (read_color3(read_context, shader, "inputs:transmission_color", c)) {
            out->transmission_color[0] = c[0];
            out->transmission_color[1] = c[1];
            out->transmission_color[2] = c[2];
        }
        out->transmission_weight = read_scalar(read_context, shader, "inputs:transmission_weight",
                                   read_scalar(read_context, shader, "inputs:transmission",
                                   out->transmission_weight));
    }

    /* ── MDL materials (port of material.c's MDL paths) ───────────────────────────────────
     * NVIDIA's SimReady/Isaac assets author no UsdPreviewSurface at all: the Shader carries
     * info:mdl:sourceAsset (OmniPBR.mdl) and names its textures directly as asset-valued
     * inputs. Nothing below the UsdPreviewSurface branch would ever fire for them, so the whole
     * warehouse rendered as untextured grey. */
    const std::string mdl_source = read_asset_resolved(read_context, shader, "info:mdl:sourceAsset");
    const bool is_mdl = !mdl_source.empty();
    // A preset module (export material Name(*) = OmniPBR(...), mdl_presets.h) supplies the inputs
    // the shader leaves unauthored for the rest of this read.
    const MdlPreset *mdl_preset = nullptr;
    std::shared_ptr<const std::map<std::string, MdlPreset>> mdl_preset_module;
    if (is_mdl && mdl_source.size() > 4 &&
        mdl_source.compare(mdl_source.size() - 4, 4, ".mdl") == 0) {
        mdl_preset_module = mdl_presets(mdl_source);
        const std::string name =
            read_material_token(read_context, shader, "info:mdl:sourceAsset:subIdentifier");
        const auto found = !name.empty()                    ? mdl_preset_module->find(name)
                           : mdl_preset_module->size() == 1 ? mdl_preset_module->begin()
                                                            : mdl_preset_module->end();
        if (found != mdl_preset_module->end()) mdl_preset = &found->second;
    }
    MdlPresetScope mdl_preset_scope(shader, mdl_preset);
    const auto defer_texture = [&](int slot) {
        // Preserve opacity in the provisional frame. Color and other authored
        // maps remain metadata until the worker knows whether baking needs
        // fallback; successful bakes replace them without decoding/uploading
        // a second set of source textures for the temporary material.
        return g_background_bake_collection && is_mdl &&
               slot!=TEX_OPACITY;
    };
    if (is_mdl) {
        const size_t mdl_basename_offset = mdl_source.find_last_of("/\\");
        const std::string mdl_basename = mdl_source.substr(
            mdl_basename_offset == std::string::npos ? 0 : mdl_basename_offset + 1);
        /* Most supported MDL opacity maps use red. Main DrivesimPBR explicitly uses .w,
         * while DrivesimPBR_Opacity uses .x, so this must stay a source-specific flag. */
        out->opacity_texture_channel = mdl_basename == "DrivesimPBR.mdl" ? 3 : 0;

        /* V orientation. The GPU vertex pack already converts USD st for stb_image's
         * top-down rows, and that single conversion is what every shipping MDL family
         * needs: OmniPBR builds its UV from base::coordinate_source (an unflipped st)
         * and looks it up straight, while the Isaac/Unreal exports flip twice
         * (CustomizedUV0 = (u, 1-v), then a lookup at 1-y) and cancel back to the same
         * orientation. An extra shader flip here mirrors MDL textures against the
         * UsdPreviewSurface path -- including the distilled preview surfaces the
         * coordinator authors for these very materials -- so keep one convention. */
        out->v_flip = 0;

        /* Base colour: diffuse_color_constant, multiplied by diffuse_tint.
         *
         * The MDL default for the constant is NOT white. OmniPBR.mdl declares
         * `diffuse_color_constant = color(0.2)`, and this comment used to claim
         * white -- a 5x albedo error on every OmniPBR material that leaves the
         * constant unauthored. Measured three ways against official ovrtx 0.4
         * on the mirrored franka_factory, whose ground_plane binds OmniPBR and
         * authors only an unresolvable `inputs:diffuse_texture`:
         *   authored nothing                -> official ground plane px 146
         *   diffuse_color_constant = (0.2)  -> 146   (identical: it IS the default)
         *   diffuse_tint = (1,1,1) only     -> 146   (the default survives a tint)
         *   diffuse_tint = (0.5,0.5,0.5)    -> 106   (= 0.5x in linear: 0.144 vs 0.287)
         *   diffuse_color_constant = (1)    -> 227
         * ovgl rendered all of those at 209-227. Applying the real default takes
         * the whole-frame cross-stack MAE on that scene from 60.4 to 7.0
         * (px>32 97.4% -> 2.7%), against a documented previous best of 10.6.
         *
         * Scoped to the OmniPBR family, which is the one measured here and the
         * one the Isaac/SimReady content uses. Other families (AdvancedPBR,
         * DrivesimPBR, OmniSurface) keep the old white default until someone
         * measures them the same way -- guessing a shared default across MDL
         * families is exactly the error being fixed.
         *
         * The constant written here holds only while NO diffuse texture binds:
         * OmniPBR's texture REPLACES it rather than modulating it, which the
         * block after the MDL texture loop below applies (that ordering is why
         * it cannot be decided here -- the textures are not resolved yet). */
        const bool mdl_omnipbr_basename =
            mdl_basename.rfind("OmniPBR", 0) == 0 ||
            (mdl_preset && mdl_preset->callee.rfind("OmniPBR", 0) == 0);
        const bool mdl_advancedpbr = mdl_basename.rfind("AdvancedPBR", 0) == 0;
        /* The NVIDIA Base material library that SimReady/DigitalTwin props bind
         * (Materials/Base/Metals/Aluminium_Brushed_B.mdl, Plastics/Plastic_Gray_A.mdl,
         * Chrome_A.mdl, ...) are OmniPBR WRAPPERS published under their own
         * basenames, so the basename test above misses them and they kept the
         * white default -- the same 5x albedo error described above, which
         * renders a brushed-aluminium step ladder flat white (1.0 * 0.442 = 0.44
         * instead of 0.2 * 0.442 = 0.088).
         *
         * Identify the family by OmniPBR's own parameter vocabulary instead of
         * its filename: these inputs are declared by OmniPBR and its wrappers.
         * CAVEAT: this is inferred from the authored parameter set, NOT measured
         * against official ovrtx the way the 0.2 default itself was -- that
         * comparison needs an RTX present path this host does not have. */
        auto shader_declares = [&](const char* input) {
            std::vector<uint8_t> probe;
            return read_attr_host(read_context, shader, input, probe) && !probe.empty();
        };
        const bool mdl_omnipbr_wrapper =
            !mdl_omnipbr_basename && !mdl_advancedpbr &&
            (shader_declares("inputs:albedo_add") ||
             shader_declares("inputs:reflection_roughness_texture_influence") ||
             shader_declares("inputs:metallic_texture_influence"));
        const bool mdl_omnipbr = mdl_omnipbr_basename || mdl_omnipbr_wrapper;
        float base[3] = { 1.0f, 1.0f, 1.0f };
        if (mdl_omnipbr) base[0] = base[1] = base[2] = 0.2f;
        const bool base_set = read_color3(read_context, shader, "inputs:diffuseColor", base) ||
                              read_color3(read_context, shader, "inputs:diffuse_color_constant", base);
        float tint[3] = { 1.0f, 1.0f, 1.0f };
        const bool tint_set = read_color3(read_context, shader, "inputs:diffuse_tint", tint);
        /* AdvancedPBR gates diffuse_tint explicitly and defaults that gate to
         * false. OmniPBR has no such gate and always applies its tint. Missing
         * gates retain the historical enabled behavior for other MDL families. */
        const bool mdl_diffuse_tint_enabled = mdl_omnipbr || read_bool_attr(read_context, shader, "inputs:enable_diffuse_tint", !mdl_advancedpbr);
        if (base_set || (tint_set && mdl_diffuse_tint_enabled) || mdl_omnipbr) {
            const float tint_scale[3] = {
                mdl_diffuse_tint_enabled ? tint[0] : 1.0f,
                mdl_diffuse_tint_enabled ? tint[1] : 1.0f,
                mdl_diffuse_tint_enabled ? tint[2] : 1.0f,
            };
            out->base_color[0] = base[0] * tint_scale[0];
            out->base_color[1] = base[1] * tint_scale[1];
            out->base_color[2] = base[2] * tint_scale[2];
            base_out[0] = out->base_color[0];
            base_out[1] = out->base_color[1];
            base_out[2] = out->base_color[2];
        }
        out->metallic  = read_scalar(read_context, shader, "inputs:metallic_constant", out->metallic);
        out->roughness = read_scalar(read_context, shader, "inputs:reflection_roughness_constant",
                          read_scalar(read_context, shader, "inputs:roughness_constant", out->roughness));

        /* Isaac/Unreal MDL roughness REMAP (port of material.c:3312-3350,
         * mdl_apply_isaac_roughness_remap). Those exporters author no roughness
         * constant at all -- they author the two ENDS of a remap the MDL applies
         * to the sampled roughness channel, r' = min + sample * (max - min).
         * gl_core's fragment shader has consumed exactly that shape since
         * shaders_gles.h:716-717 (roughSample * roughness_tex_scale +
         * roughness_tex_bias), but NOTHING in this file ever wrote the two
         * fields, so default_material's 1.0 / 0.0 stood and every Isaac
         * roughness map ran through unremapped.
         *
         * One deliberate divergence from the fork: a degenerate min == max is
         * not written as scale = 0, because the shader reads scale == 0 as
         * "unset" and substitutes 1.0 -- which would turn a constant-roughness
         * remap into (sample + min). Collapse that case to the constant. */
        {
            static const char* const kRoughnessMin[] = {
                "inputs:RoughnessMin", "inputs:Roughness_Min",
                "inputs:roughnessMin", "inputs:roughness_min",
            };
            static const char* const kRoughnessMax[] = {
                "inputs:RoughnessMax", "inputs:Roughness_Max",
                "inputs:roughnessMax", "inputs:roughness_max",
            };
            float rmin = 0.0f, rmax = 0.0f;
            const bool has_min = read_scalar_any(read_context, shader, kRoughnessMin,
                sizeof(kRoughnessMin) / sizeof(kRoughnessMin[0]), &rmin);
            const bool has_max = read_scalar_any(read_context, shader, kRoughnessMax,
                sizeof(kRoughnessMax) / sizeof(kRoughnessMax[0]), &rmax);
            if (has_min && has_max && rmax != rmin) {
                out->roughness = 0.5f * (rmin + rmax);
                out->roughness_tex_bias = rmin;
                out->roughness_tex_scale = rmax - rmin;
            } else if (has_max) {
                out->roughness = rmax;
            } else if (has_min) {
                out->roughness = rmin;
            }
            /* The family's own scalar spelling wins over the remap midpoint. */
            out->roughness = read_scalar(read_context, shader, "inputs:Roughness",
                                         out->roughness);
        }
        if (mdl_omnipbr) {
            /* OmniPBR blends its roughness map with the constant, roughness = lerp(constant, map,
             * reflection_roughness_texture_influence): an authored influence becomes the map's
             * scale and bias (a zero scale reads as unset, so a zero influence keeps a vanishing
             * one). */
            static const char *const kInfluence[] = {
                "inputs:reflection_roughness_texture_influence"};
            float influence = 1.0f;
            if (read_scalar_any(read_context, shader, kInfluence, 1, &influence) &&
                influence < 1.0f) {
                influence = std::clamp(influence, 0.0f, 1.0f);
                out->roughness_tex_scale = std::max(influence, 1e-6f);
                out->roughness_tex_bias = out->roughness * (1.0f - influence);
            }
            /* Likewise metallic = lerp(metallic_constant, map, metallic_texture_influence). The
             * SimReady floor's 0.7 gives metallic 0.10 where its map alone gives 0.04, 6% less
             * diffuse. */
            static const char *const kMetallicInfluence[] = {"inputs:metallic_texture_influence"};
            float metallicInfluence = 1.0f;
            if (read_scalar_any(read_context, shader, kMetallicInfluence, 1, &metallicInfluence) &&
                metallicInfluence < 1.0f) {
                metallicInfluence = std::clamp(metallicInfluence, 0.0f, 1.0f);
                out->metallic_tex_scale = std::max(metallicInfluence, 1e-3f);
                out->metallic_tex_bias = out->metallic * (1.0f - metallicInfluence);
            }
            /* OmniPBR samples its textures at uv * texture_scale + texture_translate. The SimReady
             * warehouse floor's 0.4 makes a concrete slab 2.5 UV units wide; ignored, the slabs were
             * 2.5 times too small. Move the map onto the vertex UVs as the MDL bake does
             * (read_mdl_material, mdl_uv_transform), so a later background bake keeps the uploaded
             * geometry. A rotation or cubic projection keeps the untransformed UVs. */
            float scale[2] = {1.0f, 1.0f}, translate[2] = {0.0f, 0.0f};
            read_float2(read_context, shader, "inputs:texture_scale", scale);
            read_float2(read_context, shader, "inputs:texture_translate", translate);
            if ((scale[0] != 1.0f || scale[1] != 1.0f || translate[0] != 0.0f || translate[1] != 0.0f) &&
                scale[0] > 0.0f && scale[1] > 0.0f &&
                read_scalar(read_context, shader, "inputs:texture_rotate", 0.0f) == 0.0f &&
                !read_bool_attr(read_context, shader, "inputs:project_uvw", false)) {
                out->mdl_uv_transform[0] = scale[0];
                out->mdl_uv_transform[1] = scale[1];
                out->mdl_uv_transform[2] = translate[0];
                out->mdl_uv_transform[3] = 1.0f - scale[1] - translate[1];
            }
        }

        /* MDL bump / normal-map strength (port of material.c:3231-3250's
         * normal_keys = {normal_scale, bump_factor, bump_scale}). normal_scale
         * is in the UBO and the shader multiplies the decoded tangent-space
         * mapN.xy by it (shaders_gles.h:676); the MDL branch never wrote it, so
         * an authored bump_factor was silently pinned at default_material's 1.0.
         * Kept to the fork's three names exactly -- a wider alias list would be
         * invention, and a false positive here rewrites shading. */
        {
            static const char* const kNormalScale[] = {
                "inputs:normal_scale", "inputs:bump_factor", "inputs:bump_scale",
            };
            float normal_scale = 1.0f;
            if (read_scalar_any(read_context, shader, kNormalScale,
                                sizeof(kNormalScale) / sizeof(kNormalScale[0]),
                                &normal_scale))
                out->normal_scale = normal_scale;
        }

        /* AdvancedPBR/OmniPBR gate emission with enable_emission and use direct scalar
         * colour/intensity inputs in addition to their optional mask texture.  The shipped
         * MDL families spell those scalar inputs both emissive_* and emission_*.  Reset an
         * explicitly-disabled lobe so a generic PreviewSurface field cannot leak through. */
        if (!read_bool_attr(read_context, shader, "inputs:enable_emission", true)) {
            out->emissive_color[0] = 0.0f;
            out->emissive_color[1] = 0.0f;
            out->emissive_color[2] = 0.0f;
            out->emissive_color[3] = 0.0f;
        } else {
            if (read_color3(read_context, shader, "inputs:emissive_color", c) ||
                read_color3(read_context, shader, "inputs:emission_color", c)) {
                out->emissive_color[0] = c[0];
                out->emissive_color[1] = c[1];
                out->emissive_color[2] = c[2];
            }
            out->emissive_color[3] = read_scalar(read_context, shader, "inputs:emissive_intensity",
                                     read_scalar(read_context, shader, "inputs:emission_intensity", 1.0f));
        }

        /* DrivesimPBR and OmniUe4Base use the alpha/opacity aliases below rather than
         * UsdPreviewSurface's inputs:opacity.  Their optional cutout mode is binary, so feed
         * its cutoff into the same depth-writing alpha-cutout path used by Preview Surface.
         * DrivesimPBR_Opacity calls the switch enable_alpha; the other shipped family calls
         * it enable_opacity. */
        const bool mdl_opacity_enabled = read_bool_attr(read_context, shader, "inputs:enable_alpha",
            read_bool_attr(read_context, shader, "inputs:enable_opacity", true));
        if (!mdl_opacity_enabled) {
            out->opacity = 1.0f;
            out->opacity_threshold = 0.0f;
        } else {
            out->opacity = read_scalar(read_context, shader, "inputs:alpha",
                           read_scalar(read_context, shader, "inputs:alpha_constant",
                           read_scalar(read_context, shader, "inputs:opacity_constant", out->opacity)));
            const bool mdl_alpha_cutout = read_bool_attr(read_context, shader, "inputs:enable_alpha_cutout",
                read_bool_attr(read_context, shader, "inputs:enable_opacity_cutout", false));
            out->opacity_threshold = mdl_alpha_cutout
                ? read_scalar(read_context, shader, "inputs:alpha_cutout_cutoff", 1.0f)
                : 0.0f;
        }

        /* Texture inputs authored straight on the Shader. Two naming families coexist, exactly
         * as in material.c: OmniPBR (diffuse_texture, normalmap_texture, ORM_texture ...) and
         * Isaac/Unreal (AlbedoTexture, MainNormalInput, MergeMapInput ...). */
        static const struct {
            const char* input;
            int slot;
            bool srgb;
            const char* enable_input;  /* empty = active whenever an asset is authored */
            bool packed_orm = false;
        } kMdlInputs[] = {
            /* OmniPBR */
            { "inputs:diffuse_texture",             TEX_DIFFUSE_COLOR,  true,  "inputs:enable_diffuse_texture" },
            { "inputs:normalmap_texture",           TEX_NORMAL,         false, "inputs:enable_normalmap_texture" },
            { "inputs:reflectionroughness_texture", TEX_ROUGHNESS,      false, "" },
            { "inputs:metallic_texture",            TEX_METALLIC,       false, "" },
            { "inputs:ORM_texture",                 TEX_ROUGHNESS,      false, "inputs:enable_ORM_texture", true },
            { "inputs:orm_texture",                 TEX_ROUGHNESS,      false, "inputs:enable_orm_texture", true },
            { "inputs:emissive_color_texture",      TEX_EMISSIVE_COLOR, true,  "inputs:enable_emission" },
            { "inputs:emissive_mask_texture",       TEX_EMISSIVE_COLOR, true,  "inputs:enable_emission" },
            { "inputs:ao_texture",                  TEX_OCCLUSION,      false, "" },
            { "inputs:opacity_texture",             TEX_OPACITY,        false, "inputs:enable_opacity_texture" },
            /* Isaac / Unreal MDL */
            { "inputs:AlbedoTexture",               TEX_DIFFUSE_COLOR,  true,  "" },
            { "inputs:BaseColor_Texture",           TEX_DIFFUSE_COLOR,  true,  "" },
            { "inputs:TextureSelection",            TEX_DIFFUSE_COLOR,  true,  "" },
            { "inputs:MainNormalInput",             TEX_NORMAL,         false, "" },
            { "inputs:MergeMapInput",               TEX_ROUGHNESS,      false, "", true },
        };
        ovgl::detail::AssetReadBatch asset_reads;
        struct PreparedMdlInput { bool enabled = false; std::string file, error; };
        // Only these three inputs are unconditional, distinct-slot attempts.
        // In particular, the existing normalmap ORM-name match can fill the
        // later metallic slot; do not speculate across that dependency.
        PreparedMdlInput prepared[3];
        const bool lookahead = ovgl::detail::AssetReadBatch::configured_width() > 1
#ifdef OVR_BUILD_MDL
            && !g_deferred_texture_capture
#endif
            ;
        auto prepare_input = [&](size_t i) {
            PreparedMdlInput p;
            const auto& mi = kMdlInputs[i];
            // The explicit MDL-family approximation is also the fallback for
            // an unsupported diffuse program. Match the ordinary texture-node
            // path: Fast Diffuse needs only base color and opacity, including
            // during speculative lookahead.
            if (g_minimal_materials && !minimal_texture_slot(mi.slot)) return p;
            const std::string prior_error = std::move(g_err);
            g_err.clear();
            p.enabled = mi.enable_input[0] == '\0' ||
                read_bool_attr(read_context, shader, mi.enable_input, true);
            if (p.enabled) p.file = read_asset_resolved(read_context, shader, mi.input);
            p.error = std::move(g_err); g_err = prior_error;
            return p;
        };
        if (lookahead) {
            for (size_t i = 0; i < 3; ++i) {
                prepared[i] = prepare_input(i);
                if (prepared[i].enabled && !defer_texture(kMdlInputs[i].slot) &&
                    !g_texture_index.count(texture_binding_key(prepared[i].file,kMdlInputs[i].srgb)))
                    asset_reads.request(prepared[i].file);
            }
        }
        for (size_t input_index = 0; input_index < std::size(kMdlInputs); ++input_index) {
            const auto& mi = kMdlInputs[input_index];
            if (g_minimal_materials && !minimal_texture_slot(mi.slot)) continue;
            if (out->tex_indices[mi.slot] >= 0) continue;
            /* Drivesim retains opacity texture paths even while alpha is disabled.  Its MDL
             * contract says that state is fully opaque, so never bind the map in that mode. */
            if (mi.slot == TEX_OPACITY && !mdl_opacity_enabled) continue;
            /* OmniPBR-family MDLs retain texture asset paths while an explicit feature switch
             * disables that lobe.  A missing switch belongs to another MDL family, so retain
             * the direct-texture behavior; an authored false switch must win. */
            PreparedMdlInput p = lookahead && input_index < 3
                ? std::move(prepared[input_index]) : prepare_input(input_index);
            // Replay Stage errors at the original semantic position. Worker
            // acquisition errors only become visible when its slot consumes.
            if (!p.error.empty()) g_err = std::move(p.error);
            if (!p.enabled) continue;
            const std::string& file = p.file;
            /* An authored texture input that resolves to nothing is the single
             * most expensive silent failure in this loop: the material renders
             * untextured and nothing says why. Count it, and keep the first
             * example, so a scene that uploads "0 textures" can be diagnosed
             * without a debugger. Reported once per build by the caller. */
            if (file.empty()) {
                std::vector<uint8_t> authored;
                if (read_attr_host(read_context, shader, mi.input, authored) && !authored.empty()) {
                    if (g_tex_unresolved_example.empty()) {
                        g_tex_unresolved_example = shader + " " + mi.input + " -> <unresolved> raw='" +
                            std::string(reinterpret_cast<const char*>(authored.data()),
                                        std::min<size_t>(authored.size(), 160)) + "'";
                    }
                    ++g_tex_unresolved;
                }
                continue;
            }
            const int index = find_or_add_texture(file, mi.srgb, archive_cache, mi.slot==TEX_NORMAL,
                                                  &asset_reads,defer_texture(mi.slot));
            if (index < 0) {
                /* Resolved to a path but the image never registered: missing
                 * file, unreadable, or an unsupported codec. Distinct from the
                 * unresolved case above and worth telling apart. */
                if (g_tex_failed_example.empty())
                    g_tex_failed_example = mi.input + std::string(" -> ") + file;
                ++g_tex_failed;
                continue;
            }
            ++g_tex_bound;
            out->tex_indices[mi.slot] = index;

            /* An ORM map packs occlusion/roughness/metallic into r/g/b -- which is exactly the
             * channels gl_core's shader reads from tex_occlusion.r / tex_roughness.g /
             * tex_metallic.b. Point all three slots at it so the packed map drives all three,
             * instead of only roughness with metallic left on its constant. */
            if (mi.packed_orm) {
                if (out->tex_indices[TEX_METALLIC] < 0)  out->tex_indices[TEX_METALLIC] = index;
                if (out->tex_indices[TEX_OCCLUSION] < 0) out->tex_indices[TEX_OCCLUSION] = index;
            }
        }

        /* ── OmniPBR: a bound diffuse texture REPLACES diffuse_color_constant ──
         * OmniPBR.mdl:342 forwards every diffuse input straight to
         * OmniPBR_ClearCoat.mdl, whose :630-631 is literally
         *     color diffuse = tex::texture_isvalid(diffuse_texture)
         *                       ? desaturated_base : diffuse_color_constant;
         *     color tinted_diffuse = multiply_colors(diffuse, diffuse_tint, 1.0).tint;
         * -- the constant is dropped on the floor whenever the texture is valid,
         * and only diffuse_tint survives. ovgl's shader computes texel *
         * base_color, so any constant left in base_color scales the whole albedo:
         * the 0.2 default alone is a 5x darkening of every textured OmniPBR
         * surface, which is precisely the SimReady content the default was added
         * for.
         *
         * The UsdPreviewSurface loop further down already neutralises base_color
         * for a diffuse texture, and it CANNOT reach this case: its first
         * statement requires an authored "inputs:diffuseColor.connect", while an
         * MDL shader authors inputs:diffuse_texture as a plain asset value with no
         * connection anywhere -- so it `continue`s on the first line and never
         * looks at the slot. That is why the fix has to live here.
         *
         * Measured 640x640 on a 1000-nit-dome plate bound to OmniPBR.mdl with the
         * mirrored T_CubeBox_A01_Tile_Albedo, whole-frame cross-stack MAE / px>32
         * against official ovrtx 0.4:
         *   diffuse_color_constant   official mean       before        after
         *   unauthored (=0.2)        192.1,162.3,116.5   91.746/100%   2.960/0.00%
         *   (1,1,1)                  192.2,162.3,116.0    2.788/0.00%  2.788/0.00%
         *   (0.2,0.2,0.2) authored   192.3,162.3,116.1   91.655/100%   2.771/0.00%
         *   (0.5,0.5,0.5) authored   192.3,162.3,116.0   45.191/100%   2.807/0.00%
         * Official's mean is the SAME in all four rows -- direct evidence that it
         * ignores the constant once the texture is valid. So "skip only the 0.2
         * default" is not enough: it would have left the two authored rows at 91.7
         * and 45.2. After the fix ovgl's own mean is 188.7,159.6,117.1 in all four,
         * bit-identical; the residual ~2.8 is official varying run to run (its four
         * means spread 0.2) plus the 2048 texture cap, and it is the same number the
         * constant-forced-to-white control already scored before the change.
         * The untextured controls on the same plate are BYTE-identical before and
         * after (MAE 1.780 unauthored, 2.001 with the constant at white), which is
         * the 0.2 default this block deliberately leaves alone.
         *
         * Keyed on the texture actually BINDING, not on the attribute being
         * authored, because tex::texture_isvalid is false for a texture that
         * failed to load: franka_factory's ground_plane authors an UNRESOLVABLE
         * inputs:diffuse_texture and official renders it at the constant (px 146).
         * read_asset_resolved / find_or_add_texture failing leaves the slot at -1,
         * which is exactly that predicate, so the block never fires there: that
         * scene still measures 7.038 and 7.013 MAE / 2.68% px>32 over two official
         * runs (its post-port number is 7.007, and official's own run-to-run MAE on
         * it is 0.232 -- the ovgl side is byte-identical run to run).
         *
         * OmniPBR remains the only family whose authored constant is discarded
         * here. Other MDL families retain their authored base behavior. */
        const bool mdl_diffuse_texture_bound =
            out->tex_indices[TEX_DIFFUSE_COLOR] >= 0;
        if (mdl_omnipbr && mdl_diffuse_texture_bound) {
            out->base_color[0] = tint[0];
            out->base_color[1] = tint[1];
            out->base_color[2] = tint[2];
            base_out[0] = tint[0];
            base_out[1] = tint[1];
            base_out[2] = tint[2];
        } else if (mdl_diffuse_texture_bound && !mdl_diffuse_tint_enabled) {
            /* AdvancedPBR's disabled tint must leave a resolved texture
             * unmodulated. Preserve an independently-authored base color, but
             * never inherit default_material's unresolved-material grey. */
            const float neutral_base[3] = {
                base_set ? base[0] : 1.0f,
                base_set ? base[1] : 1.0f,
                base_set ? base[2] : 1.0f,
            };
            out->base_color[0] = neutral_base[0];
            out->base_color[1] = neutral_base[1];
            out->base_color[2] = neutral_base[2];
            base_out[0] = neutral_base[0];
            base_out[1] = neutral_base[1];
            base_out[2] = neutral_base[2];
        }

        /* ── OmniGlass, NVIDIA's MDL dielectric (port of material.c:4189-4212) ──
         * Everything above reads diffuse/metallic/roughness and knows nothing
         * about glass, so an OmniGlass shader left transmission_weight at 0 and
         * came out as the opaque grey default -- while ovgl's refraction +
         * transmission block (shaders_gles.h:912-935) sits fully implemented and
         * fed by the MaterialX branch alone. Map the OmniGlass inputs onto the
         * transmission params so that already-paid-for path activates.
         *
         * Applied LAST rather than as the fork's early `return`: the fork bails
         * out of a void function, whereas this one still has the UsdPreviewSurface
         * texture loop below to run. Ordering it last gives the same precedence.
         *
         * NOT ported, deliberately: the fork also sets p->solid_glass (and its
         * glass_class classifier consumes thin_walled). Those are fork-only
         * MaterialParams fields. ovgl's GpuMaterialParams has its metallic map
         * scale/bias (once _pad_d/_pad_e) in exactly those bytes and its three channel ints occupy
         * the fork's _pad_a/_pad_b/_pad_c -- the two structs LOOK interchangeable and are not.
         * ovgl's shader gates on transmission_weight > 0 alone, so nothing else is needed. */
        const std::string mdl_sub = read_str_attr(read_context, shader, "info:mdl:sourceAsset:subIdentifier");
        if (mdl_basename.rfind("OmniGlass", 0) == 0 ||
            mdl_sub.find("OmniGlass") != std::string::npos ||
            (mdl_preset && mdl_preset->callee.rfind("OmniGlass", 0) == 0)) {
            if (read_color3(read_context, shader, "inputs:glass_color", c)) {
                out->transmission_color[0] = c[0];
                out->transmission_color[1] = c[1];
                out->transmission_color[2] = c[2];
            } else {
                /* OmniGlass defaults glass_color to white. The generic PBR
                 * default for the tint is BLACK, which would render the
                 * transmitted lobe as total absorption. */
                out->transmission_color[0] = 1.0f;
                out->transmission_color[1] = 1.0f;
                out->transmission_color[2] = 1.0f;
            }
            const float glass_ior = read_scalar(read_context, shader, "inputs:glass_ior",
                std::numeric_limits<float>::quiet_NaN());
            if (std::isfinite(glass_ior) && glass_ior > 0.0f) {
                out->ior = glass_ior;
                out->transmission_ior = glass_ior;
            } else {
                /* transmission_ior == 0 makes the shader fall back to mat.ior;
                 * set it explicitly so the two can never disagree. */
                out->transmission_ior = out->ior;
            }
            static const char* const kFrosting[] = { "inputs:frosting_roughness" };
            // OmniGlass.mdl's frosting_roughness defaults to 0: an unauthored pane is smooth, not
            // the generic 0.5.
            float frosting = 0.0f;
            read_scalar_any(read_context, shader, kFrosting, 1, &frosting);
            out->roughness = frosting;
            out->transmission_weight = 1.0f;   /* OmniGlass is transmissive */
        }
    }

    /* Textures. A UsdPreviewSurface input is EITHER an authored value (read above) or a
     * connection to a UsdUVTexture, which is how every real asset ships its material: the
     * Apple samples connect diffuseColor/normal/roughness/metallic/occlusion and author no
     * constants at all, which is exactly why they came up untextured. Follow the connection
     * to the texture prim and pull its `inputs:file`.
     *
     * Official population uses the unsuffixed input name and a typed connection pair;
     * legacy producers use a separate "<name>.connect" column. Both resolve to a PROPERTY
     * path (".../BaseColor.outputs:rgb"), so trim at the dot to get the prim. */
    struct PreparedTextureInput {
        std::string target, file, error;
        int selected_channel = -1;
        bool srgb = false;
    };
    auto prepare_texture = [&](const TextureSlotDesc& desc) {
        PreparedTextureInput p;
        // Minimal viewport shaders consume base color and opacity only. Do not
        // resolve, read, decode or upload unused maps, including during lookahead.
        // The adapter rebuilds full materials before the first Lit submission.
        if (g_minimal_materials && !minimal_texture_slot(desc.slot))
            return p;
        p.srgb = desc.srgb;
        p.target = texture_input_connection(read_context, shader, desc.input);
        if (p.target.empty() || p.target[0] != '/') return p;
        p.target = resolve_material_connection(read_context, p.target);
        p.selected_channel = texture_output_channel(p.target, -1);
        p.target = texture_image_source_path(read_context, std::move(p.target), desc.slot);
        if (p.target.empty()) return p;
        p.file = read_asset_resolved(read_context, p.target, "inputs:file");
        if (p.file.empty()) return p;
        if (p.selected_channel < 0 &&
            read_str_attr(read_context, p.target, "info:id") == "ND_image_float")
            p.selected_channel = 0;
        const std::string cs = read_str_attr(read_context, p.target, "inputs:sourceColorSpace");
        if (cs == "raw") p.srgb = false;
        else if (cs == "sRGB") p.srgb = true;
        return p;
    };
    ovgl::detail::AssetReadBatch asset_reads;
    PreparedTextureInput prepared[std::size(kTextureSlots)];
    const bool lookahead = ovgl::detail::AssetReadBatch::configured_width() > 1
#ifdef OVR_BUILD_MDL
        && !g_deferred_texture_capture
#endif
        ;
    if (lookahead) {
        const std::string prior_error = std::move(g_err);
        for (size_t i = 0; i < std::size(kTextureSlots); ++i) {
            g_err.clear();
            prepared[i] = prepare_texture(kTextureSlots[i]);
            prepared[i].error = std::move(g_err);
            if (!defer_texture(kTextureSlots[i].slot) &&
                !g_texture_index.count(texture_binding_key(prepared[i].file,prepared[i].srgb)))
                asset_reads.request(prepared[i].file);
        }
        g_err = prior_error;
    }
    std::string wrap_source; // The UsdUVTexture whose wrap modes the material's textures follow.
    for (size_t i = 0; i < std::size(kTextureSlots); ++i) {
        const TextureSlotDesc& desc = kTextureSlots[i];
        PreparedTextureInput p = lookahead ? std::move(prepared[i]) : prepare_texture(desc);
        if (!p.error.empty()) g_err = std::move(p.error);
        if (p.file.empty()) continue;
        const std::string& target = p.target;
        const int selected_channel = p.selected_channel;
        const int index = find_or_add_texture(p.file, p.srgb, archive_cache, desc.slot==TEX_NORMAL,
                                              &asset_reads,defer_texture(desc.slot));
        if (index >= 0) {
            out->tex_indices[desc.slot] = index;
            if (wrap_source.empty() || desc.slot == TEX_DIFFUSE_COLOR) wrap_source = target;
            if (selected_channel >= 0) {
                if (desc.slot == TEX_OPACITY)
                    out->opacity_texture_channel = selected_channel;
                else if (desc.slot == TEX_ROUGHNESS)
                    out->roughness_texture_channel = selected_channel;
                else if (desc.slot == TEX_METALLIC)
                    out->metallic_texture_channel = selected_channel;
            }
            if (desc.slot == TEX_EMISSIVE_COLOR) {
                /* A connected PreviewSurface emissiveColor has no authored constant for the
                 * scalar read above. Enable the shader's internal multiplier so its texture
                 * contributes instead of being multiplied by the zero-initialized default. */
                out->emissive_color[3] = 1.0f;
            }

            /* The shader TINTS the sampled texel: baseColor = texture(tex_diffuse, tc) *
             * base_color. base_color still holds the fallback grey here, because a connected
             * input authors no value for read_color3 to find -- so a fully textured asset came
             * out uniformly grey-tinted. The tint is the UsdUVTexture's inputs:scale (white
             * when unauthored), exactly as the nanousd loader does it. */
            if (desc.slot == TEX_DIFFUSE_COLOR) {
                float scale[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
                if (!read_color4(read_context, target, "inputs:scale", scale)) {
                    scale[0] = scale[1] = scale[2] = 1.0f;
                }
                out->base_color[0] = scale[0];
                out->base_color[1] = scale[1];
                out->base_color[2] = scale[2];
                base_out[0] = scale[0]; base_out[1] = scale[1]; base_out[2] = scale[2];
            }
        }
    }

    /* kit-ovlibs divergence (shading round 1): a material with an opacity
     * TEXTURE but constant opacity ~1 and no authored threshold used to be
     * routed to the no-depth-write blended pass (is_transparent, ovgl.cpp),
     * where whole architecture meshes self-blend under the bbox-only sort —
     * see-through walls/roofs. Treat that shape as alpha CUTOUT instead: an
     * effective opacityThreshold of 0.5 keeps it in the depth-writing opaque
     * pass and rides the fragment shader's existing threshold discard (which
     * runs identically in every pass). Authored constant opacity < 0.999 or
     * an authored threshold keep their existing behavior. */
    // Wrap modes, as the Vulkan backend's direct UsdPreviewSurface records apply them
    // (direct_material.cpp), for backends that sample through instances: USD makes an unauthored
    // wrap black outside [0,1], as RTX renders it (extended/materials/wrap_modes).
    // OVR_UNAUTHORED_WRAP=repeat keeps such textures repeating.
    if (!wrap_source.empty() &&
        read_str_attr(read_context, shader, "info:id") == "UsdPreviewSurface" &&
        !out->use_specular_workflow) {
        static const bool unauthoredBlack = [] {
            const char *value = std::getenv("OVR_UNAUTHORED_WRAP");
            return !(value && std::string(value) == "repeat");
        }();
        const auto mode = [&](const char *input) {
            const auto value = read_material_token(read_context, wrap_source, input);
            if (value == "clamp") return 1;
            if (value == "mirror") return 2;
            if (value == "black" || (unauthoredBlack && (value.empty() || value == "useMetadata")))
                return 3;
            return 0;
        };
        out->uv_wrap = mode("inputs:wrapS") | mode("inputs:wrapT") << 2;
    }
    if (out->tex_indices[TEX_OPACITY] >= 0 && out->opacity >= 0.999f &&
        out->opacity_threshold == 0.0f) {
        std::vector<uint8_t> threshold_bytes;
        if (!read_attr_host(read_context, shader, "inputs:opacityThreshold", threshold_bytes) ||
            threshold_bytes.empty())
            out->opacity_threshold = 0.5f;
    }

    return g_attr_read_hits != attr_hits_before;
}

} // namespace ovr::provider::collection
