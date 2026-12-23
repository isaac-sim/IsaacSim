#include "context.h"
#include <cstdlib>
#include <cstring>

namespace ovr::provider::collection {
thread_local std::string g_err;

std::vector<ovr::lighting::Dome> g_domes;

std::unordered_set<int> g_mdl_textures, g_mdl_materials;

std::unordered_set<std::string> g_mdl_shaders;

bool g_minimal_materials=false;
bool minimal_texture_slot(int slot){
    // Fast Diffuse shades with base color, opacity and the normal map
    // (OVR_DIFFUSE_NORMAL_MAPS=0 drops the map and its upload).
    static const bool normals=[]{const char* v=std::getenv("OVR_DIFFUSE_NORMAL_MAPS");return !v || std::strcmp(v,"0")!=0;}();
    return slot==TEX_DIFFUSE_COLOR || slot==TEX_OPACITY || (normals && slot==TEX_NORMAL);
}

bool g_background_bake_collection=false;

#ifdef OVR_BUILD_MDL
bool g_capture_mdl_sources=false;
#endif

#ifdef OVR_BUILD_MDL
bool g_deferred_texture_capture=false;
#endif

#ifdef OVR_BUILD_MDL
std::vector<ovr::materials::BackgroundMaterialTexture> g_deferred_material_textures;
#endif

#ifdef OVR_BUILD_MDL
float g_mdl_scene_units=.01f;
#endif

#ifdef OVR_BUILD_MDL
ovr::materials::MaterialSystem* g_mdl_system=nullptr;
#endif

#ifdef OVR_BUILD_MDL
std::shared_ptr<ovr::materials::MaterialSystem>* g_mdl_session=nullptr;
#endif

#ifdef OVR_BUILD_MDL
std::unordered_map<std::string,GpuMaterialParams> g_prepared_mdl;
#endif

#ifdef OVR_BUILD_MDL
std::unordered_map<std::string,ovr::mdl::MaterialSource> g_resolved_mdl;
#endif

#ifdef OVR_BUILD_MDL
std::unordered_map<std::string,std::shared_ptr<const ovr::mdl::DiffuseProgram>> g_direct_mdl;
#endif

#ifdef OVR_BUILD_MDL
std::unordered_map<std::string,std::shared_ptr<const ovr::mdl::RasterProgram>> g_direct_raster_mdl;
#endif

#ifdef OVR_BUILD_MDL
std::unordered_set<std::string> g_failed_direct_recipes, g_reported_direct_failures;
#endif

#ifdef OVR_BUILD_MDL
bool g_program_collection=false;
#endif

std::unordered_map<std::string, BatchColumn> g_batch;

std::unordered_map<std::string, size_t> g_prim_index;

ovr::source::NativeInstances g_native_instances;

std::vector<GpuMaterialParams> g_materials;

std::vector<ovr::Light> g_direct_lights;

std::vector<ovr::lighting::LightDefinition> g_light_definitions;

std::vector<GpuLight>          g_lights;

std::vector<std::string> g_light_paths;

std::vector<std::string> g_dome_paths;

std::vector<GpuTextureData>          g_textures;

std::vector<OvglTextureBytes> g_texture_pixels;

std::vector<OvglTextureBytes> g_texture_mips;

std::unordered_map<std::string, int> g_texture_index;

std::map<int, PendingUdim> g_pending_udim;

std::unordered_map<std::string, int> g_udim_index;

std::string g_udim_error;

ovgl::detail::UdimClock::time_point g_udim_deadline;

size_t g_previous_texture_snapshot_bytes=0;

size_t g_texture_scene_budget_bytes=ovgl::detail::kDefaultTextureSceneBytes;

size_t g_udim_set_budget_bytes=ovgl::detail::kDefaultUdimSetBytes;

std::vector<OvglTextureBytes> g_previous_texture_snapshot_owners;

std::unordered_map<std::string, TextureDecodeMemoEntry> g_texture_decode_memo;

size_t g_texture_decodes = 0;

std::vector<TextureRegistration>     g_texture_reg;

std::unordered_set<std::string> g_resident_texture_identities;

std::unordered_map<int, std::string> g_skipped_texture_sources;

size_t g_texture_decode_window = 0, g_texture_decode_window_used = 0;

std::unordered_map<std::string, int> g_texture_content_index;

std::unordered_map<std::string, std::string> g_subset_binding;

std::unordered_map<std::string, std::vector<MeshSubsetPartition>> g_mesh_subsets;

std::unordered_map<std::string, std::string> g_material_child_shader;

size_t      g_tex_bound = 0;

size_t      g_tex_unresolved = 0;

size_t      g_tex_failed = 0;

std::string g_tex_unresolved_example;

std::string g_tex_failed_example;

uint64_t g_attr_read_hits = 0;

std::mutex g_xform_path_cache_mutex;

std::map<const Scene*, std::unique_ptr<SceneXformPathList>>* g_xform_path_cache =
    new std::map<const Scene*, std::unique_ptr<SceneXformPathList>>();

std::map<const Scene*, std::unique_ptr<SceneXformPathList>>* g_partial_xform_path_cache =
    new std::map<const Scene*, std::unique_ptr<SceneXformPathList>>();

std::mutex g_decode_fail_mu;

std::vector<std::string> g_decode_failures;

bool g_decodes_pending = false;

std::exception_ptr g_texture_allocation_error;

std::unordered_map<const std::vector<uint8_t>*, std::shared_ptr<std::atomic<int>>>
    g_decode_done_by_buffer;

std::vector<int> g_texture_untaken;

ovgl_scene_upload_pump_fn g_upload_pump = nullptr;

void* g_upload_pump_user = nullptr;
} // namespace ovr::provider::collection
