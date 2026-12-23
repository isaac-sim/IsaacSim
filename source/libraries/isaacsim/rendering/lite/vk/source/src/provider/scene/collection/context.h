#pragma once
#include "schema_census.h"
#include "scene_structure.h"
// Private serialized scene collection scratch, types and helper declarations.
// SPDX-License-Identifier: Apache-2.0
// Meshes, materials, lights, instancing and skinning from public OVStage data.
// Derived from Kit ovrtx-gl at 9109cccafe9db6962996da361f0fde8709ca59ac.
// Scene structures are shared with its asset helpers; rendering is independent.
#include "ovgl_scene.h"
#include "scene/selection_identity.h"
#include "source/scene_read_context.h"
#include "material_properties.h"
#include "attribute_batch.h"
#include "material_record.h"
#include "material_terminals.h"
#include "source/point_instancer_context.h"
#include "source/scene_reader_context.h"
#include "materials/texture_format.h"
#include "lighting/environment.h"
#include "lighting/direct_lights.h"
#include "lighting/light_transform.h"
#include "lighting/blackbody.h"
#ifdef OVR_BUILD_MDL
#include "materials/material_system.h"
#include "materials/material_scene.h"
#include "materials/stage_material_reader.h"
#include "materials/material_upload.h"
#endif
#include "ovgl_viewport_lights.h"
#include "ovgl_batch_paths.h"
#include "provider/source/native_instances.h"
#include "core/wall_profile.h"
#include "ovgl_subtree_path_set.h"
#include "ovgl_mesh_soup.h"
#include "ovgl_point_instancer.h"
#include "usd_skinning.h"
#include "ovgl_usdz.h"
#include "ovgl_asset_io.h"
#include "ovgl_asset_read_batch.h"
#include "ovgl_udim.h"
#include "gl_core/stb_image.h"   /* implementation lives in gl_core/stb_impl.c */
#include "gl_core/image_layout.h"
#include "images/rgba8.h"

#include <ovstage/ovstage.h>
#include <ovstage/ovstage_instancing.h>
#include <ovstage/ovstage_population.h>  /* USD population entry points and descriptors */
#include "public_stage_paths.h"
#include <ovx/types.h>
#include <ovx/path_dictionary/path_dictionary.h>

#ifdef OVGL_HAS_CUDA
#include <cuda_runtime.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <functional>
#include "provider/path_row_lookup.h"
#include <future>
#include <exception>
#include <stdexcept>
#include <utility>
#include "provider/mesh_bounds.h"
#include "scene/transform_state.h"
#include "provider/texture_cache.h"
#include "provider/point_mesh.h"
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <map>
#include <utility>
#include <vector>

#if defined(__linux__)
#include <sys/syscall.h>
#include <unistd.h>
#endif


namespace ovr::provider::collection {
enum : uint32_t {
    kHasAuthoredNormals = 1u << 0,
    kHasAuthoredTexcoords = 1u << 1,
    kInvalidNormals = 1u << 2,
    kNonUnitNormals = 1u << 3,
    kInvalidTexcoords = 1u << 4,
};

extern thread_local std::string g_err;
extern std::vector<ovr::lighting::Dome> g_domes;
extern std::unordered_set<int> g_mdl_textures, g_mdl_materials;
extern std::unordered_set<std::string> g_mdl_shaders;
extern bool g_minimal_materials;
// Texture slots the minimal (Fast Diffuse) material path reads (state.cpp).
bool minimal_texture_slot(int slot);
extern bool g_background_bake_collection;
#ifdef OVR_BUILD_MDL
extern bool g_capture_mdl_sources;
extern bool g_deferred_texture_capture;
extern std::vector<ovr::materials::BackgroundMaterialTexture> g_deferred_material_textures;
constexpr uint32_t kFastDiffuseMdlImageDimension=512;
constexpr uint32_t kGeneralMdlImageDimension=1024;
uint32_t initial_mdl_image_dimension();
extern float g_mdl_scene_units;
extern ovr::materials::MaterialSystem* g_mdl_system;
// Scene preparation and renderer destruction hold sceneMutex. Only renderers
// retain the SDK; the registry must not keep it alive after the last user exits.
extern std::shared_ptr<ovr::materials::MaterialSystem>* g_mdl_session;
ovr::materials::MaterialSystem& mdl_system();
extern std::unordered_map<std::string,GpuMaterialParams> g_prepared_mdl;
extern std::unordered_map<std::string,ovr::mdl::MaterialSource> g_resolved_mdl;
extern std::unordered_map<std::string,std::shared_ptr<const ovr::mdl::DiffuseProgram>> g_direct_mdl;
extern std::unordered_map<std::string,std::shared_ptr<const ovr::mdl::RasterProgram>> g_direct_raster_mdl;
extern std::unordered_set<std::string> g_failed_direct_recipes, g_reported_direct_failures;
extern bool g_program_collection;
#endif

struct ScopedPathListReference {
    path_dictionary_instance_t* dict = nullptr;
    ovx_primpath_list_t handle = OVX_INVALID_PRIMPATH_LIST;
    ~ScopedPathListReference() {
        if (dict && handle != OVX_INVALID_PRIMPATH_LIST)
            path_dictionary_release_path_list_reference(dict, handle);
    }
};

struct ScopedQueryHandle {
    ovstage_instance_t* stage = nullptr;
    ovstage_query_handle_t handle = OVSTAGE_INVALID_QUERY_HANDLE;
    ~ScopedQueryHandle() {
        if (stage && handle != OVSTAGE_INVALID_QUERY_HANDLE)
            ovr::source::release_query(stage, handle);
    }
};

// Completes an enqueued operation on scope exit. Declared after the handles it
// uses, it completes before they are released.
struct ScopedOperation {
    ovstage_instance_t* stage = nullptr;
    ovstage_enqueue_result_t operation{};
    ~ScopedOperation() {
        if (stage) ovr::source::complete_operation(stage, operation);
    }
};

struct ScopedReadHandle {
    ovstage_instance_t* stage = nullptr;
    ovstage_read_handle_t handle = OVSTAGE_INVALID_READ_HANDLE;
    ~ScopedReadHandle() {
        if (stage && handle != OVSTAGE_INVALID_READ_HANDLE)
            ovr::source::release_read(stage, handle);
    }
};

/* Per-attribute prefetch cache for the scene build: attr -> column (bytes per prim), keyed by
 * g_prim_index. read_attr_host builds and tears down a query per single prim, ~27x per mesh;
 * ovstage is columnar, so the build prefetches each column once with one batched read and
 * serves the loop from here. Row presence is separate from byte length. Build-scoped;
 * cleared at the end so refresh_xforms/pick read the live store. Correctness relies on
 * the ovstage multi-prim read returning owned bytes per row (fixed 2026-07: it aliased a reused
 * ragged scratch buffer, clobbering multi-chunk values). */
struct BatchColumn {
    std::vector<std::vector<uint8_t>> rows;
    /* A later material-discovery phase can append paths after geometry columns were read.
     * An uncovered slot must fall back to a live point read. Covered slots distinguish
     * absent values from authored empty arrays through present[slot]. */
    std::vector<uint8_t> covered;
    std::vector<uint8_t> present;
    /* Per-row column semantic (ovstage_attribute_semantic_t), captured from the
     * batched read groups so cached rows carry the same decode-space signal as
     * live point reads: read_str_attr picks token-id vs path-id resolution by
     * it (token and path ids are overlapping small counters — see the
     * ID-semantic decode block below). NONE when the producer left the column
     * untagged. */
    std::vector<uint8_t> semantics;
    std::vector<DLDataType> types;
};
extern std::unordered_map<std::string, BatchColumn> g_batch;
extern std::unordered_map<std::string, size_t> g_prim_index;
extern ovr::source::NativeInstances g_native_instances;
const ovr::source::NativeInstances& native_instances_for(const ovr::source::SceneReadContext&);
bool refresh_native_instances(ovstage_instance_t* stage);

extern std::vector<GpuMaterialParams> g_materials;  /* per-mesh PBR materials from the last build */
extern std::vector<ovr::Light> g_direct_lights;
extern std::vector<ovr::lighting::LightDefinition> g_light_definitions;
extern std::vector<GpuLight>          g_lights;     /* native viewport lights from the last build */

/* Candidate UsdLux prim paths from the last discovery pass -- one vector per
 * collector, each cleared and refilled by its own reader, so repeated
 * refreshes replace rather than accumulate. Recorded pre-visibility-filter on
 * purpose: an edit window can flip exactly the visibility that filtered a
 * light out, and the consumer (the partial transform refresh's
 * is-a-light-affected test, ovgl_scene_light_prim_paths) wants "could this
 * path be a light", not "was it a lit one". Same shared-scratch discipline as
 * g_lights: serialize with ovgl_scene_build / the refresh entry points. */
extern std::vector<std::string> g_light_paths;        /* reserved native Key/Fill roots */
extern std::vector<std::string> g_dome_paths;         /* DomeLight (read_scene_dome) */

/* Texture set for the last build. gl_core wants (pixels, w, h, is_srgb) and indexes them from
 * GpuMaterialParams::tex_indices; we own the pixel storage so it outlives the upload. */
extern std::vector<GpuTextureData>          g_textures;
extern std::vector<OvglTextureBytes> g_texture_pixels;
/* Parallel to g_texture_pixels: the pre-generated mip chain (levels 1..N-1,
 * packed, floor-halved) each entry's GpuTextureData points at. Shared between
 * entries exactly as the level-0 pixels are. */
extern std::vector<OvglTextureBytes> g_texture_mips;
extern std::unordered_map<std::string, int> g_texture_index; // Path + color space -> image view.
std::string texture_binding_key(std::string_view path, bool srgb);
struct PendingUdim {
    std::string pattern;
    ovgl::detail::UdimRole role;
    bool srgb;
    ovgl::detail::UdimCoverage coverage;
};
extern std::map<int, PendingUdim> g_pending_udim;
extern std::unordered_map<std::string, int> g_udim_index;
extern std::string g_udim_error;
extern ovgl::detail::UdimClock::time_point g_udim_deadline;
extern size_t g_previous_texture_snapshot_bytes;
extern size_t g_texture_scene_budget_bytes;
extern size_t g_udim_set_budget_bytes;
extern std::vector<OvglTextureBytes> g_previous_texture_snapshot_owners;

/* Cross-rebuild texture DECODE memo. Timeline playback re-samples time-varying
 * attributes into the store every tick, which makes the renderer take the
 * full-rebuild correctness baseline on every animation frame; without this
 * memo each of those rebuilds re-decoded every PNG/JPEG in the scene from
 * scratch (measured on Apple's toy_drummer.usdz: ~443 ms of a ~470 ms frame
 * — skeletal animation "played" at ~2 FPS). Decoded RGBA8 pixels are content-
 * addressed by resolved path + underlying file identity (size + mtime), so an
 * unchanged texture is reused while a scene owns it, while an edited or
 * replaced file misses and re-decodes.
 *
 * Retention belongs to scene snapshots and build scratch, not this index.
 * Weak entries reuse immutable pixels while any consumer still owns them;
 * a closed scene cannot leave hundreds of MiB pinned by the memo. Provider
 * rebuilds retain their previous texture owners through the replacement
 * handoff. Expired entries are swept at build boundaries. Serialize with
 * ovgl_scene_build, like every other collection store here. */
struct TextureDecodeMemoEntry {
    std::weak_ptr<const std::vector<unsigned char>> pixels; /* POST-cap RGBA8 */
    std::weak_ptr<const std::vector<unsigned char>> mips;   /* levels 1..N-1 */
    int width = 0;
    int height = 0;
    /* Digest of the SOURCE bytes this was decoded from, carried so a memo hit
     * can still join the content dedup below without re-reading and re-hashing
     * the file. Empty only for entries whose bytes were never hashed. */
    std::string content;
};
extern std::unordered_map<std::string, TextureDecodeMemoEntry> g_texture_decode_memo;

/* How many image decodes this build actually paid for. Distinct from the number
 * of texture paths it resolved (the memo and the content dedup below both hand
 * back pixels without decoding) and from g_textures.size() (two colour spaces
 * over one image are two GPU textures off ONE decode). Reset per build; only
 * read by the OVGL_PROFILE_LOAD line, as is the digesting time beside it -- the
 * price content dedup charges up front for the decodes it then skips. */
extern size_t g_texture_decodes;

/* Content identity is computed from encoded bytes before decoding. It avoids
 * repeated PNG inflation as well as duplicate uploads. Row streaming reduces
 * pixel storage for capped PNGs but still inflates their complete byte stream.
 *
 * A GPU view is keyed by (content, is_srgb). Color and linear data bindings can
 * share decoded bytes, but must retain different GPU interpretations. The cap
 * runs before registration and is process-static, so matching encoded bytes
 * take the same cap decision within this build.
 *
 * The key combines MurmurHash3 x64_128 and encoded byte count. It does not keep
 * source buffers or perform a second byte comparison on content matches. */
struct TextureRegistration {
    std::string content;   /* source digest; empty when the bytes were not hashed */
    int         paths = 0; /* distinct resolved paths registered onto this entry */
};
extern std::vector<TextureRegistration>     g_texture_reg;   /* parallel to g_textures */
/* Decoded images the renderer already holds on the GPU, by texture_decode_identity. A build
 * registers such an image without decoding it: its slot has no pixels until
 * ovgl_scene_texture_storage asks for them. The provider sets this before its build; releasing the
 * build's scratch clears it. */
extern std::unordered_set<std::string> g_resident_texture_identities;
/* Resolved source path of each slot registered without its pixels, for a later decode. */
extern std::unordered_map<int, std::string> g_skipped_texture_sources;
/* Equal identities decode to equal pixels: the source digest with the process's decode settings.
 * Empty for an unhashed source. */
std::string texture_decode_identity(const std::string &content);
bool cpu_texture_mips();
/* Queue the decode of a slot registered without its pixels, shared with every such slot of the same
 * content. */
bool prefetch_skipped_texture(size_t index);
/* Wait for a slot's pixels, queueing their decode first if the build skipped it, and publish them.
 */
bool wait_texture_decode(size_t index);
/* Drop the registry's references to a slot's pixels, and those of every slot sharing them. */
void release_texture_storage(size_t index);
/* Decoded bytes a build may hold before it registers further images without decoding them (0: no
 * limit). */
extern size_t g_texture_decode_window, g_texture_decode_window_used;
/* (content digest, is_srgb) -> texture index, for THIS build only. Cross-build
 * reuse stays the path-keyed decode memo above, which is exact. */
extern std::unordered_map<std::string, int> g_texture_content_index;

/* Color-space interpretation remains part of a GPU view's identity even when
 * its decoded image storage is shared with another view. */
std::string content_slot_key(const std::string& content, bool srgb);

/* Index of an existing entry for `content`: the one whose colour space matches
 * `srgb`, or -- when `exact` is false -- the other colour space's entry, whose
 * DECODED PIXELS are what the caller is really after. -1 when neither exists. */
int find_content_entry(const std::string& content, bool srgb, bool exact);

/* MurmurHash3 x64_128 (Austin Appleby, public domain), the block loads done
 * through memcpy so unaligned source buffers are defined behavior. The digest
 * is little-endian-dependent and process-local -- nothing persists it, so that
 * costs nothing here. */
uint64_t mm_rotl64(uint64_t x, int r);
uint64_t mm_fmix64(uint64_t k);
void murmur3_x64_128(const uint8_t* data, size_t len, uint64_t out[2]);

/* OVGL_TEXTURE_DEDUP=0 turns content dedup off: an empty digest disables every
 * merge, so registration falls back to path-keyed entries and the renderer takes
 * exactly the pre-dedup path (one entry per path, in-place sRGB demotion, one
 * decode each). It exists as the A/B lever this change was measured with and as
 * the field escape hatch if a digest ever merges something it should not. Read
 * once into a function-local static, like OVGL_PROFILE_LOAD (:112),
 * OVGL_MAX_TEX_SIZE (:787) and OVGL_GRID_OVERLAY / OVGL_SS (ovgl.cpp), so it
 * cannot change mid-process and split one build between deduped and non-deduped
 * textures. */
bool texture_dedup_enabled();

std::string content_digest(const std::vector<uint8_t>& bytes);

/* Identity of the bytes behind a resolved texture path: size + mtime of the
 * plain file, or of the .usdz archive for a packaged "/pkg.usdz[inner]" path.
 * Empty when the file cannot be stat'ed — the caller then skips the memo and
 * decodes fresh (fail-open to today's behavior). */
std::string texture_file_identity(const std::string& resolved);

/* mesh path -> material path, for meshes whose binding lives on a child GeomSubset. USD lets a
 * mesh carry no binding of its own and bind per-face through GeomSubset children; Apple's
 * biplane binds its whole body, wings and wheels that way (one subset covering every face), so
 * without this they resolve to no material and render as flat grey displayColor. The nanousd
 * renderer has no GeomSubset support at all, so there is nothing to port -- this is the minimal
 * correct reading. A mesh split across SEVERAL subsets with DIFFERENT materials is handled by
 * g_mesh_subsets below; this map remains the single-material answer for callers that only ask
 * "what material does this mesh use", and for the degenerate one-subset case. */
extern std::unordered_map<std::string, std::string> g_subset_binding;

/* Per-subset face partition, mesh path -> one entry per face-elementType GeomSubset child.
 *
 * USD GeomSubset is a material partition over a Mesh's faces, and OpenGL binds one material
 * per draw, so a mesh bound this way must become one draw per subset. Every NVIDIA DigitalTwin
 * / warehouse asset binds this way (the AlumStepDouble ladder is one mesh with six subsets:
 * aluminium, chrome, two plastics, steel, tarp), and taking only the first subset's material
 * painted the whole prop in one colour -- the "all white" report.
 *
 * Ported from nanousd-labs/nanousd-opengl-renderer/src/scene.c
 * (split_mesh_by_geom_subsets), which solves the same problem for the same reason. That
 * renderer keeps a shared index buffer and therefore needs face->index ranges; ovgl builds a
 * flat triangle soup for meshes with subsets (three vertices per triangle),
 * so the split here is a straight partition of the soup by triangle. */
extern std::unordered_map<std::string, std::vector<MeshSubsetPartition>> g_mesh_subsets;

/* Texture-binding accounting for ONE scene build. "uploaded N materials, 0
 * textures" is the symptom operators actually see (grey/untextured props); on
 * its own it cannot distinguish "the asset authors no textures" from "it
 * authors thousands and every one of them failed to resolve". These separate
 * the three outcomes and are summarised once per build. */
/* Material prim path -> its child Shader prim, discovered by SCHEMA rather than
 * by name. The surface terminal is authored as a connection
 * (outputs:mdl:surface -> <shader>.outputs:out), but that connection column
 * does not reach the renderer through the population, so terminal selection
 * fell through to a "<Material>/Shader" naming guess. Kit-authored materials
 * happen to name the prim "Shader" and worked; SimReady/DigitalTwin content
 * names it after the material (MI_BarelPlasticA_02/MI_CratePlasticE_01), so the
 * guess pointed at a prim that does not exist, every input read missed, and
 * 6944 warehouse materials rendered as the flat 0.7 displayColor default --
 * the "grey boxes". */
extern std::unordered_map<std::string, std::string> g_material_child_shader;

extern size_t      g_tex_bound;        /* authored, resolved, registered */
extern size_t      g_tex_unresolved;   /* authored but resolved to an empty path */
extern size_t      g_tex_failed;       /* resolved to a path that would not load */
extern std::string g_tex_unresolved_example;
extern std::string g_tex_failed_example;

/* UsdPreviewSurface input -> gl_core texture slot. Mirrors the nanousd renderer's
 * material.c TEX_* enum, which is the layout gl_core's PBR fragment shader samples. */
enum {
    TEX_DIFFUSE_COLOR  = 0,
    TEX_NORMAL         = 1,
    TEX_ROUGHNESS      = 2,
    TEX_METALLIC       = 3,
    TEX_EMISSIVE_COLOR = 4,
    TEX_OCCLUSION      = 5,
    TEX_OPACITY        = 6,
};

struct TextureSlotDesc {
    const char* input;   /* UsdPreviewSurface input name */
    int         slot;    /* gl_core texture slot */
    bool        srgb;    /* color data (sRGB-encoded) vs data (linear) */
};

/* Colour slots are sRGB-encoded; normals/roughness/metallic/AO are linear DATA. Sampling data
 * as sRGB corrupts normals and PBR; sampling colour as linear renders it too dark. */
constexpr TextureSlotDesc kTextureSlots[] = {
    { "inputs:diffuseColor",  TEX_DIFFUSE_COLOR,  true  },
    { "inputs:normal",        TEX_NORMAL,         false },
    { "inputs:roughness",     TEX_ROUGHNESS,      false },
    { "inputs:metallic",      TEX_METALLIC,       false },
    { "inputs:emissiveColor", TEX_EMISSIVE_COLOR, true  },
    { "inputs:occlusion",     TEX_OCCLUSION,      false },
    { "inputs:opacity",       TEX_OPACITY,        false },
};

ovx_string_t to_ovx(const std::string& s);

ovx_token_t intern_attr(ovstage_instance_t* stage, const std::string& name);

/* kit-ovlibs divergence (shading round 1): monotone count of SUCCESSFUL host
 * attribute reads. read_material() brackets its body with it to learn whether
 * ANY shader input/texture/terminal was actually served — a bound-but-
 * unreadable shader graph must not count as "resolved", or it silently
 * swallows the mesh's authored displayColor fallback (flat 0.62 grey). */
extern uint64_t g_attr_read_hits;

/* POINT read of one attribute on one prim -> host bytes (cudaMemcpy if device-resident).
 * `semantic_out` (optional) receives the column's authored semantic from the read group
 * (OVSTAGE_SEMANTIC_NONE when untagged/unavailable) so string readers can pick the id
 * decode space deterministically instead of guessing. */
bool read_attr_host_direct(const ovr::source::SceneReadContext& read_context,
                    const std::string& prim_path, const std::string& attr_name,
                    std::vector<uint8_t>& out,
                    ovstage_attribute_semantic_t* semantic_out,
                    bool& hard_error, bool* cached_resolution = nullptr, DLDataType* type_out=nullptr);

bool read_attr_host(const ovr::source::SceneReadContext& read_context,
                    const std::string& prim_path, const std::string& attr_name,
                    std::vector<uint8_t>& out,
                    ovstage_attribute_semantic_t* semantic_out = nullptr, DLDataType* type_out=nullptr);

/* Batched reads accept groups from either ovstage backend, so treat tensor metadata as
 * untrusted.  The bridge copies rows on the CPU and can only consume contiguous,
 * host-addressable tensors whose byte extent can be computed without overflow. */
bool batch_tensor_extent(const DLTensor& tensor, size_t& element_count,
                         size_t& element_bytes, size_t& total_bytes);

bool batch_tensor_host_accessible(const DLTensor& tensor);


bool batch_mask_test(ovstage_mask_t mask, uint32_t index);

/* Read ONE attribute for MANY prims in ONE query. Rows land in `out` indexed to match
 * `paths`; a prim with no value gets an empty entry. Positions come from the read group's
 * prim.index_map (query positions into prims.list). The logical prim row is mapped separately
 * through data.index_map/mask before reading its tensor slot; conflating those two maps breaks
 * reordered, deduplicated, or masked data returned by another ovstage producer.
 * `semantics_out` (optional, sized/indexed like `out`) receives each assigned row's column
 * semantic (ovstage_attribute_semantic_t; NONE for unassigned rows) for the batch cache.
 * `present_out` distinguishes an assigned empty row from an absent value. */
/* One path-list owner for repeated attribute reads over the same prim set.
 * Queries/read handles still belong to each read. Reusing dictionary interning
 * changes neither per-attribute results nor query membership; no list crosses a
 * stage, order, or path-set change.
 *
 * The list is deliberately NOT keyed on the ordinal. A path list is pure string
 * interning: `path_dictionary_create_path_list_from_strings` takes no ordinal,
 * and the dictionary it interns into belongs to the stage
 * (`ovstage_get_path_dictionary`), not to any sealed revision. The ordinal is
 * passed separately to each read, which is what actually selects the revision.
 * Keying on it only forced a full re-intern on every frame -- every physics step
 * mints a new ordinal -- which is the dominant per-frame cost of the transform
 * refresh on a large scene. */
struct BatchPathList {
    path_dictionary_instance_t* dict = nullptr;
    ovstage_instance_t* stage = nullptr;
    ovx_primpath_list_t handle = OVX_INVALID_PRIMPATH_LIST;
    std::vector<std::string> paths;
    ovr::PathRowLookup path_rows;
    BatchPathList() = default;
    BatchPathList(const BatchPathList&) = delete;
    BatchPathList& operator=(const BatchPathList&) = delete;
    ~BatchPathList() { clear(); }
    void clear() {
        path_rows.clear();
        if (dict && handle != OVX_INVALID_PRIMPATH_LIST)
            path_dictionary_release_path_list_reference(dict, handle);
        handle = OVX_INVALID_PRIMPATH_LIST;
        dict = nullptr;
        stage = nullptr;
        paths.clear();
    }
    bool prepare(ovstage_instance_t* requested_stage,
                 path_dictionary_instance_t* requested_dict,
                 const std::vector<std::string>& requested_paths, const std::string& attr) {
        if (handle != OVX_INVALID_PRIMPATH_LIST && stage == requested_stage &&
            dict == requested_dict && paths == requested_paths)
            return true;
        clear();
        // Own copied strings before publishing a native handle; unwinding always
        // releases even a provider's non-invalid output on a failed creation.
        paths = requested_paths;
        std::vector<ovx_string_t> strings;
        strings.reserve(paths.size());
        for (const auto& path : paths)
            strings.push_back(ovx_string_t{path.c_str(), path.size()});
        dict = requested_dict;
        stage = requested_stage;
        const auto result = path_dictionary_create_path_list_from_strings(
            dict, strings.data(), strings.size(), &handle);
        if (result.status != OVX_API_SUCCESS || handle == OVX_INVALID_PRIMPATH_LIST) {
            clear();
            g_err = "create_path_list(" + attr + ")";
            return false;
        }
        return true;
    }
};

/* Interned mesh-path list for the per-frame full transform refresh, one per
 * resident Scene. The refresh re-reads the same worldMatrix column over the same
 * prim set every frame, so interning that set once per topology build instead of
 * once per frame removes the refresh's dominant cost.
 *
 * Keyed by Scene* because ovgl_scene_refresh_xforms, unlike the partial entry,
 * does NOT hold g_scene_build_mutex -- renderers refresh concurrently. A Scene
 * belongs to exactly one renderer and is refreshed from that renderer's thread,
 * so only the table lookup needs to be guarded, never the entry itself.
 *
 * Intentionally leaked: releasing a path-list reference at static-destruction
 * time would run after the path dictionary that owns it is gone. Entries are
 * released explicitly while the dictionary is still live, on scene build and
 * free -- see drop_xform_path_list. */
// Draw identity stays the GeomSubset path for material/picking. Only actual
// emitted subset partitions retain a distinct parent Mesh transform source.
// This uses the existing Scene-owned cache lifetime, with no public layout change.
struct SceneXformPathList : BatchPathList {
    std::map<std::string, std::string, std::less<>> subset_transform_sources;
    // Bound only after collection finalizes emitted partitions. The cache is
    // destroyed before Scene meshes are freed; manually assembled scenes keep
    // the ordinary path. Store source paths, never IDs from a particular graph.
    void bindMeshSources(const Scene& scene) {
        std::vector<std::string> next;
        next.reserve(scene.nmeshes);
        for (int i=0;i<scene.nmeshes;++i) {
            const char* path=scene.meshes[i].path?scene.meshes[i].path:"";
            const auto found=subset_transform_sources.find(path);
            next.emplace_back(found==subset_transform_sources.end()?path:found->second);
        }
        mesh_sources_=std::move(next);
        source_order_.clear();
        meshes_=scene.meshes;
    }
    std::span<const std::string> meshSources(const Scene& scene) const {
        return meshes_==scene.meshes && mesh_sources_.size()==size_t(scene.nmeshes)
            ?std::span<const std::string>(mesh_sources_):std::span<const std::string>{};
    }
    // Mesh indices ordered by source path, for subtree lookups. Built on first
    // use under the caller's scene lock; empty when sources are not bound.
    std::span<const uint32_t> sourceOrder(const Scene& scene) {
        if (meshSources(scene).empty()) return {};
        if (source_order_.size()!=mesh_sources_.size()) {
            source_order_.resize(mesh_sources_.size());
            for (uint32_t i=0;i<source_order_.size();++i) source_order_[i]=i;
            std::sort(source_order_.begin(),source_order_.end(),
                [&](uint32_t a,uint32_t b){return mesh_sources_[a]<mesh_sources_[b];});
        }
        return source_order_;
    }
private:
    const SceneMesh* meshes_{};
    std::vector<std::string> mesh_sources_;
    std::vector<uint32_t> source_order_;
};
extern std::mutex g_xform_path_cache_mutex;
extern std::map<const Scene*, std::unique_ptr<SceneXformPathList>>* g_xform_path_cache;

SceneXformPathList* xform_path_list_for(const Scene* scene);

/* The same interning, for the PARTIAL refresh's changed-prim subset.
 *
 * The full refresh has had an interned list since the comment above was
 * written; the partial entry passed reuse=nullptr and so re-created its
 * path list every frame. That is the dominant cost of the fast lane it was
 * supposed to make cheap: MEASURED 9.65 ms of an 11.19 ms partial refresh on
 * the 1,000-crate scene, interning 3,000 paths per frame to read them back.
 *
 * A separate entry rather than sharing the full one: the two cover different
 * prim sets (all meshes vs the changed subset), so one slot would re-intern on
 * every alternation. BatchPathList::prepare already re-interns when the
 * requested paths differ, so a changing subset stays correct -- it just stops
 * paying when, as under steady physics, the subset repeats. */
extern std::map<const Scene*, std::unique_ptr<SceneXformPathList>>* g_partial_xform_path_cache;

SceneXformPathList* partial_xform_path_list_for(const Scene* scene);

void drop_xform_path_list(const Scene* scene);

bool read_attr_batched(const ovr::source::SceneReadContext& read_context,
                       const std::vector<std::string>& paths, const std::string& attr,
                       std::vector<std::vector<uint8_t>>& out,
                       std::vector<uint8_t>* semantics_out = nullptr,
                       std::vector<uint8_t>* present_out = nullptr,
                       BatchPathList* reusable_paths = nullptr, std::vector<DLDataType>* types_out=nullptr,
                       const std::vector<const ovr::source::SceneReadContext::SnapshotColumns*>*
                           prepared_snapshot_columns = nullptr);

std::string resolve_token_id(ovstage_instance_t* stage, uint64_t v);

/* First AUTHORED scalar among a list of spelling aliases; false (leaving *out
 * untouched) when none is authored.
 *
 * The MDL families spell one input several ways -- RoughnessMin /
 * Roughness_Min / roughnessMin / roughness_min are the same MDL parameter under
 * four exporters. material.c could afford to enumerate every attribute on the
 * shader prim and substring-match a lowercased copy (mdl_apply_float_param,
 * :3200-3253) because nanousd exposes nattribs/attribname; the ovstage bridge
 * reads BY NAME off an ordinal, so that sweep has to become an explicit alias
 * list. read_scalar has no authored/unauthored signal, hence the NaN sentinel:
 * every authored float is finite, so a finite read is an authored read. */
bool read_scalar_any(const ovr::source::SceneReadContext& read_context,
                     const std::string& prim, const char* const* names, size_t count,
                     float* out);

/* Official omni:fabric:worldMatrix (row-major double[16]) -> out16; retain a
 * legacy fallback while old source fixtures are migrated. */
void read_world_matrix(const ovr::source::SceneReadContext& read_context,
                       const std::string& path, double out16[16]);

/* A codeless typed prim can be transformable in USD without ovpopulation
 * authoring an identity local/worldMatrix column for it.  In that case its
 * effective world transform is the closest transform-bearing ancestor's
 * matrix.  Mesh adapters normally have their own derived worldMatrix; the
 * Gaussian schema needs this fallback because fields commonly sit directly
 * below an Xform and author no local xform ops of their own. */
void read_inherited_world_matrix(const ovr::source::SceneReadContext& read_context,
                                 const std::string& path,
                                 double out16[16]);

/* ── Texture loading (port of nanousd-opengl-renderer/src/material.c) ─────────────────────
 *
 * That renderer resolved texture paths against a scene directory and stbi_load()'d them, and
 * explicitly gave up on packages ("USDZ package contents are not exposed by the nanousd C
 * API"). Two things change here:
 *
 *  - the path comes from ovstage, not a resolver walk. ovpopulation mirrors an asset attribute
 *    as NUL-separated <authored>\0<resolved>, and USD has already done the resolution, so
 *    there is no scene_dir to guess against and no recursive file-index fallback to maintain.
 *  - USDZ IS supported, because that resolved path is USD's packaged form,
 *    "/abs/thing.usdz[0/tex.png]". A usdz is a zip whose entries are STORED (never deflated)
 *    and 64-byte aligned precisely so readers can mmap/point at them, so pulling the bytes out
 *    is a local-header walk and a memcpy — which is what makes the Apple sample assets, whose
 *    textures ALL live inside the package, actually show their materials.
 */

/* ── Decoded-texture size cap (port of material.c's
 * materials_set_max_tex_size, :773-869) ───────────────────────────────────────
 *
 * The fork hard-capped EVERY texture at 512 px for its low-VRAM GLES target.
 * ovgl caps at kDefaultMaxTexSize and exposes the knob OVGL_MAX_TEX_SIZE=<px>;
 * an explicit 0 disables the cap entirely, and a negative or non-numeric value
 * falls back to the default rather than silently uncapping (an unparseable knob
 * must not be the one that puts 1.3 GB back on the GPU). Knob shape follows
 * OVGL_GRID_OVERLAY / OVGL_SS (ovgl.cpp:931-940) and OVGL_PROFILE_LOAD (:112) --
 * read once into a function-local static, so it cannot change mid-process and
 * split the decode memo between capped and uncapped pixels for the same key.
 *
 * WHY 2048 IS THE DEFAULT. Measured over the mirrored franka corpus (23 PNGs,
 * 328.3 Mpx, IHDR-read): nineteen 4096x4096 maps are 1275.1 MB of the 1313.1 MB
 * total, i.e. 97%, and the whole rest of the corpus is 38 MB. One halving of
 * those nineteen takes the set to 356.8 MB -- a 3.7x cut for a single mip step
 * off the source. The remaining steps are worth far less (2048->1024 saves
 * another 264 MB, 1024->512 only 69 MB) while the fidelity cost grows: 512
 * measures max 5/255 on 1.53% of pixels, 1024 max 2/255. A cap of 4096 is a
 * no-op on this corpus -- nothing exceeds it -- so 2048 is the first setting
 * that does anything at all, and it does most of the available work.
 *
 * THIS IS NOT FREE, AND IT IS NOT BYTE-IDENTICAL TO AN UNCAPPED BUILD. Any
 * frame using a >2048 texture changes. That is a deliberate trade, not an
 * oversight; set OVGL_MAX_TEX_SIZE=0 to render at authored resolution.
 *
 * BE CLEAR ABOUT WHAT THIS DOES NOT BUY. The cap runs AFTER stbi_load, because
 * a PNG has no partial-resolution decode: the full-size image must be
 * inflated + unfiltered before anything can be thrown away. It saves upload
 * bandwidth and VRAM. It does NOT save the cold-start PNG decode, which is
 * where franka_factory's ~9 s first step actually goes -- the first halving
 * still reads every source texel, so it costs a little decode-side time.
 *
 * THE BIGGER LEVER IS NOT THIS, AND IT IS NOW IN. 18 of those 19 textures are
 * six SimReady CubeBox maps stored three times over (cubebox_a02/a03/a04),
 * byte-identical by md5 -- pure duplication that a PATH key cannot see, so three
 * paths meant three decodes and three uploads. The content-hash dedup above
 * collapses them with zero fidelity loss and cuts the decode time this cap
 * cannot: at this 2048 default, 19 -> 7 textures, 19 -> 7 decodes, 389.3 -> 133.3
 * MB of mip chains and step 0 from 7.05 s to 3.07 s.
 *
 * ORDERING CONTRACT WITH THAT DEDUP. The cap must run after the decode and
 * before the memo/content-cache inserts, which is exactly where the call below
 * sits. It stays out of the dedup key because it is a pure function of the
 * decoded dimensions and a process-static cap, so identical source bytes always
 * take the identical cap decision -- two copies of one image cannot end up one
 * capped and one not. Content hits return before the decode and so adopt the
 * already-capped pixels of the entry they join. */
constexpr int kDefaultMaxTexSize = 2048;

int max_texture_size();

/* Halving BOX downsample of an RGBA8 image until both dimensions are <= cap.
 * Returns false (leaving the caller's pixels alone) when nothing to do.
 *
 * The fork's version (material.c:833-866) is labelled "Simple box downsample"
 * but actually POINT-samples the source at the reduced grid -- `memcpy(resized +
 * ..., pixels + (oy * *w + ox) * 4, 4)` with ox/oy the truncated scaled index.
 * On a 4096 -> 512 reduction that keeps 1 texel in 64 and aliases hard on
 * exactly the normal/ORM detail maps this corpus ships. Averaging the 2x2 block
 * per halving step is the same single linear pass over each level, produces the
 * identical output dimensions (the fork's nw = (nw + 1) / 2 sequence), and is
 * what the comment already claimed. */
bool box_downsample_rgba8(std::vector<uint8_t>& pixels, int& w, int& h, int cap);

/* ── Parallel texture decode ─────────────────────────────────────────────────
 * PNG decode dominated large-scene load: 854 textures / 568 MB of source bytes
 * decoded one at a time put 6+ of full_warehouse.usd's 8.4 s inside stbi while
 * nine cores idled. Decode is the ONLY part that parallelizes safely — dedup is
 * keyed on the SOURCE-BYTE digest (computed before any decode) and registration
 * order is what the srgb-demote/split semantics above are written against — so
 * find_or_add_texture still runs serially and registers in call order, but on a
 * true miss it now:
 *   1. parses just the header (stbi_info_from_memory) for dimensions,
 *   2. computes the capped dimensions with the same halving math
 *      box_downsample_rgba8 uses (capped_dims below — keep them in lockstep),
 *   3. registers stable shared vector objects plus dimensions,
 *   4. queues allocation+decode+downsample+copy on the bounded worker pool.
 *      Pixel pointers publish only after the completion signal or join.
 * join_texture_decodes() barriers before anything reads pixels: at the top of
 * ovgl_scene_build (a rebuild clears texture state while old jobs may still be
 * writing) and in ovgl_scene_textures (the one handoff to the GPU uploader).
 * A body that fails after a good header fills white and warns at the join —
 * the pre-parallel behaviour (whole texture rejected) is unreachable once the
 * slot is registered, and a white texel is a visible-but-harmless signal.
 * OVGL_DECODE_THREADS pins the pool (1 = decode inline, the old serial path). */


void capped_dims(int* w, int* h, int cap);

/* Mip-chain geometry. GL's own level sizing is floor halving (max(1, d>>1)) —
 * NOT box_downsample's (d+1)/2 ceil — and glTexImage2D rejects a level whose
 * dimensions disagree, so the chain builder below must use exactly this. */
int mip_level_count(int w, int h);

size_t mip_chain_bytes(int w, int h);

/* Fill `out` (mip_chain_bytes(w,h) bytes) with packed levels 1..N-1 by
 * successive 2x2 box averaging of the previous level; odd source dimensions
 * clamp the second sample row/column (same edge policy as box_downsample). */
void build_mip_chain(const uint8_t* level0, int w, int h, uint8_t* out);
/* Register linear float RGBA pixels (e.g. an EXR the 8-bit decoder cannot
 * read) as a raw RGBA8 texture with a mip chain, clamped to [0,1]. Keyed by
 * `key`; returns the existing index for a repeated key. */
int register_linear_texture(const std::string& key, const std::vector<float>& rgba, int w, int h);

int decode_pool_threads();

/* Worker-side failures, drained at the join (g_err is not thread-safe). */
extern std::mutex g_decode_fail_mu;
extern std::vector<std::string> g_decode_failures;

/* Leaky on purpose: workers block on the cv for the process lifetime, and a
 * static destructor tearing the pool down while one holds the mutex is the
 * classic exit crash. The process reaps the threads. */
class TextureDecodePool {
public:
    static TextureDecodePool& instance() {
        static TextureDecodePool* p = new TextureDecodePool();
        return *p;
    }

    /* A job holds its encoded source (sourceBytes) until it finishes. Collection reads files much
     * faster than the pool decodes them, so it waits while unfinished jobs hold more than
     * kQueuedSourceBytes: Moore Lane's textures are 2.2 GB of encoded files, which would otherwise
     * all be in memory at once. */
    static constexpr size_t kQueuedSourceBytes = 256u * 1024u * 1024u;

    void submit(std::function<void()> job, size_t sourceBytes = 0) {
        {
            std::unique_lock<std::mutex> lk(mu_);
            ensure_workers_locked();
            done_cv_.wait(lk, [&] {
                return !queued_bytes_ || queued_bytes_ + sourceBytes <= kQueuedSourceBytes;
            });
            queued_bytes_ += sourceBytes;
            q_.push_back([job = std::move(job), sourceBytes, this]() mutable {
                struct Release {
                    TextureDecodePool *pool;
                    size_t bytes;
                    ~Release() {
                        {
                            std::lock_guard<std::mutex> lk(pool->mu_);
                            pool->queued_bytes_ -= bytes;
                        }
                        pool->done_cv_.notify_all();
                    }
                } release{this, sourceBytes};
                auto run = std::move(job);
                run();
            });
            ++unfinished_;
        }
        cv_.notify_one();
    }

    void wait_all() {
        std::unique_lock<std::mutex> lk(mu_);
        done_cv_.wait(lk, [this] { return unfinished_ == 0; });
    }

private:
    void ensure_workers_locked() {
        if (!threads_.empty()) return;
        const int n = decode_pool_threads();
        for (int i = 0; i < n; ++i)
            threads_.emplace_back([this] { worker(); });
    }

    void worker() {
        for (;;) {
            std::function<void()> job;
            {
                std::unique_lock<std::mutex> lk(mu_);
                cv_.wait(lk, [this] { return !q_.empty(); });
                job = std::move(q_.front());
                q_.pop_front();
            }
            // A job reports its own failures; one that still throws must not end the process.
            try {
                job();
            } catch (...) {
                std::lock_guard<std::mutex> lk(g_decode_fail_mu);
                g_decode_failures.push_back("texture decode job");
            }
            // wait_all also promises that completed jobs no longer retain
            // their captured image buffers, including on failed builds.
            job = {};
            {
                std::lock_guard<std::mutex> lk(mu_);
                if (--unfinished_ == 0) done_cv_.notify_all();
            }
        }
    }

    std::mutex mu_;
    std::condition_variable cv_, done_cv_;
    std::deque<std::function<void()>> q_;
    size_t unfinished_ = 0, queued_bytes_ = 0;
    std::vector<std::thread> threads_;
};
extern bool g_decodes_pending;
extern std::exception_ptr g_texture_allocation_error; // protected by g_decode_fail_mu

/* ── Pipelined per-texture completion (see ovgl_scene.h upload-pump API) ─────
 * The join above stays the correctness barrier for anything that reads the
 * whole set; this is the finer-grained signal that lets the build thread
 * upload INDIVIDUAL textures early. One atomic per queued decode job, keyed
 * by the stable vector object it fills — every registration that adopts
 * those pixels (content-exact hit, other-colour-space sibling, sRGB split)
 * shares the buffer pointer and therefore the same flag. Entries whose
 * buffer is absent from the map were decoded by a PREVIOUS build (memo hits:
 * the join at the top of ovgl_scene_build guarantees those are complete) or
 * inline (decode_pool_threads() <= 1), i.e. ready immediately. The map is
 * written only on the build thread; workers touch only the atomic (release
 * store after decode_job returns, acquire load in the taker), which is what
 * makes the early pixel read safe without weakening the join. */
extern std::unordered_map<const std::vector<uint8_t>*, std::shared_ptr<std::atomic<int>>>
    g_decode_done_by_buffer;
/* Registry indices not yet handed to the pump, so a drain point scans only
 * the outstanding few instead of the whole registry each time. Swap-removed
 * as entries are handed out; order is irrelevant (GL texture ids are per-slot,
 * not sequential). */
extern std::vector<int> g_texture_untaken;
extern ovgl_scene_upload_pump_fn g_upload_pump;
extern void* g_upload_pump_user;

/* Drain point: give the renderer's pump (if any) a chance to upload every
 * texture whose decode has finished. Called on the build thread only — the
 * thread whose GL context is current per the adopted-context contract. */
void pump_texture_uploads();

void join_texture_decodes();

// The build thread calls this only after the decode join or an acquire of the
// per-buffer completion flag. Workers never touch the descriptor registry.
void publish_texture_storage(size_t index);

/* ── On-disk decoded-texture cache ───────────────────────────────────────────
 * PNG decode is the irreducible cost of a COLD load (stbi must inflate the
 * full-resolution source before the cap), but across runs it is pure rework:
 * the capped RGBA level 0 + mip chain are a deterministic function of
 * (source bytes, cap). Cache exactly that, keyed by the content digest the
 * dedup already computes + the cap, so a warm load's texture pipeline is
 * parallel file reads instead of inflate+filter. ~4/3 of the decoded level-0
 * bytes per unique texture on disk (the warehouse: ~1.6 GB for a 5.5s->sub-s
 * texture phase). OVGL_TEX_CACHE=0 disables; OVGL_TEX_CACHE=<dir> relocates
 * (default ~/.cache/ovgl-texcache, HOME-less processes disable). Files are
 * written tmp+rename so a torn writer can never publish a partial entry, and
 * every read validates magic/version/dims against the header-derived
 * expectation — a mismatch falls back to a fresh decode that overwrites. */
using TexCacheHeader = ovr::TextureCacheHeader;

const std::string& texture_cache_dir();

std::string texture_cache_path(const std::string& content, int cap);

bool read_texture_cache(const std::string& path, int w, int h,
                        std::vector<uint8_t>& level0, std::vector<uint8_t>& mips);

void write_texture_cache(const std::string& path, int w, int h,
                         const std::vector<uint8_t>& level0,
                         const std::vector<uint8_t>& mips);

/* The queued half of a decode: bytes -> RGBA8 -> cap -> the sized buffer.
 * Allocation is complete before entry; publication waits for job completion. */
void decode_job(std::vector<uint8_t> bytes, std::shared_ptr<std::vector<uint8_t>> out,
                std::shared_ptr<std::vector<uint8_t>> mips,
                int capped_w, int capped_h, std::string resolved,
                std::string cache_path = std::string());

 // namespace

/* Point `resolved` at a GPU texture for these decoded pixels, reusing an entry
 * when one already carries the same (content, colour space) and appending one
 * that SHARES the pixel buffer when it does not. `content` empty disables
 * content dedup for this registration (unhashable bytes, or OVGL_TEXTURE_DEDUP=0)
 * and leaves the entry addressable by path alone, i.e. exactly the pre-dedup
 * behaviour.
 *
 * `pixels` and `content` are taken BY VALUE on purpose: every caller but one
 * hands over an element of g_texture_pixels / g_texture_reg, and this function
 * push_back()s onto both -- so a by-reference parameter would dangle the moment
 * either vector reallocated, mid-function.
 *
 * The pixels handed in are always POST-cap: the only site that decodes calls
 * box_downsample_rgba8 before it gets here, and every other site passes pixels
 * that already came through that one. */
int register_texture(const std::string& resolved, bool srgb,
                     OvglTextureBytes pixels,
                     OvglTextureBytes mips,
                     int w, int h, std::string content);

/* Decode an image to RGBA8 and register it, returning its texture index (dedup'd by path,
 * then by source-byte content). Handles both a plain file and a "package[inner]" packaged
 * path. -1 on failure. */
int find_or_add_texture(const std::string& resolved, bool srgb,
                        ovgl::detail::UsdzArchiveCache& archive_cache, bool normal_map=false,
                        ovgl::detail::AssetReadBatch* asset_reads=nullptr,
                        [[maybe_unused]] bool defer=false);

std::string resolve_token_id(ovstage_instance_t* stage, uint64_t v);

/* Read an asset-valued attribute. OVStage 0.2 stores the authored and resolved
 * asset paths as a scalar uint64x2 pair of token-dictionary ids. Prefer the
 * resolved path (USD already did the work, including packaged paths), then the
 * authored path. Retain the byte-string fallback for untagged attributes
 * authored through the legacy OVGL seam. */
std::string decode_asset_resolved(ovstage_instance_t* stage,
                                  const std::vector<uint8_t>& b,
                                  ovstage_attribute_semantic_t semantic);

/* ── Official ID-semantic decode (P1.3) ────────────────────────────────────
 * TOKEN_ID / RELATIONSHIP_PATH_ID / CONNECTION_PATH_ID columns now carry
 * pre-interned u64 ids; NONE-tagged columns from the ovrtx backend still carry
 * raw UTF-8. read_attr_host/read_attr_batched surface the column's SEMANTIC
 * tag from the read group (ovpopulation writes it at serialize time), and
 * read_str_attr picks the decode space by that tag: TOKEN_ID rows resolve
 * token-ONLY, RELATIONSHIP/CONNECTION rows resolve path-first.
 *
 * For untagged (NONE) columns the decode stays dictionary-led: dictionary ids
 * are small sequential counters — resolving succeeds only for a live handle —
 * while any >= 1-char UTF-8 string read as a little-endian u64 is
 * astronomically larger than any live id, so a successful resolution
 * discriminates IDS from RAW UTF-8 (no corruption possible there).
 *
 * CAUTION: that discriminator does NOT extend to token id vs path id. Token
 * ids and path ids are independent small counters in overlapping numeric
 * ranges, so a token id nearly always also resolves as some unrelated path
 * (and vice versa). The COLUMN SEMANTIC — or, for untagged columns, the
 * attribute's known value kind — must choose the space: token-valued columns
 * (SEMANTIC_TOKEN_ID: purpose, visibility, axis, orientation, joints, ...) go
 * through resolve_token_id(); only relationship/connection targets may use
 * the path-first resolve_u64_id(). Violations decode a token id into some
 * unrelated prim path SILENTLY: see the skel deformer reader below (collapsed
 * joint hierarchies) and test_axis_orientation_token_decode.py (quadric
 * `axis` fell back to Z, `orientation` comparisons went false). */
std::string resolve_token_id(ovstage_instance_t* stage, uint64_t v);

std::string resolve_u64_id(ovstage_instance_t* stage, uint64_t v,
                                  uint64_t tok_pair);

/* If `b` is an id row (8- or 16-byte stride u64s that resolve through the
 * dictionary), return the FIRST element's string; else empty. */
std::string try_decode_id_row(ovstage_instance_t* stage,
                                     const std::vector<uint8_t>& b);

/* Read a token/path-valued attribute as a string (material:binding target,
 * outputs:surface connection, quadric axis, mesh orientation). Official ID
 * columns carry u64 ids (resolved through the dictionary); NONE-tagged
 * backend columns carry UTF-8. */
std::string decode_str_attr_unmapped(ovstage_instance_t* stage,
                                     const std::string& prim, const std::string& attr,
                                     const std::vector<uint8_t>& b,
                                     ovstage_attribute_semantic_t semantic);

std::string read_str_attr_unmapped(const ovr::source::SceneReadContext& read_context,
                          const std::string& prim, const std::string& attr);

std::string read_str_attr(const ovr::source::SceneReadContext& read_context,
                          const std::string& prim, const std::string& attr);

bool included_purpose(const ovr::source::SceneReadContext& read_context,
                      const std::string& prim);

bool included_visibility(const ovr::source::SceneReadContext& read_context,
                         const std::string& prim);

/* Return the selected scalar output from a UsdUVTexture connection target such as
 * "/Looks/Roughness.outputs:r". Unknown/custom output names retain the caller's
 * material-family default (e.g. G/B for a packed ORM map). */
int texture_output_channel(const std::string& target, int fallback);

std::string connection_prim_path(std::string target);

/* Validate one exact, single-source MaterialX arithmetic node. This is deliberately not a
 * general graph evaluator: following a multiply/subtract without its second operand would
 * silently change authored materials. Apple's active normal graph is specifically
 * subtract(in2=1) <- multiply(in2=2) <- image, which is equivalent to the built-in GLSL
 * normal decode (2 * texel - 1). Connected or different operands fail closed. */
bool exact_texture_arithmetic_input(const ovr::source::SceneReadContext& read_context,
                                    const std::string& node, const char* expected_id,
                                    float expected_in2, std::string& input_node);

std::string texture_image_source_path(const ovr::source::SceneReadContext& read_context,
                                      std::string target, int texture_slot);

/* Resolve the inherited Material path separately from its terminal. Scene-build discovery first
 * batches material:binding over meshes and all ancestors, then batches output targets over the
 * distinct returned materials. Keeping these steps separate avoids one point query per graph
 * edge while preserving the exact same binding and fallback rules. */

static const char* kMaterialOutputAttrs[] = {
#ifdef OVR_BUILD_MDL
    "outputs:mdl:surface.connect", "outputs:mdl:surface",
    "outputs:surface.connect", "outputs:surface", "outputs:mtlx:surface.connect", "outputs:mtlx:surface",
#else
    "outputs:surface.connect", "outputs:mdl:surface.connect", "outputs:mtlx:surface.connect",
    "outputs:surface", "outputs:mdl:surface", "outputs:mtlx:surface",
#endif
};

/* Return surface targets in renderer-context priority order. A material can retain a connection
 * to an inactive shader while publishing an active terminal for another context (Apple's USDZ
 * assets do exactly this). Population intentionally excludes the inactive prim itself, but the
 * connection authored on the active Material remains visible, so terminal selection must later
 * verify that the target prim is present in the populated scene. */
/* Official rendering population stores a connection under its USD attribute
 * name as CONNECTION_PATH_ID (path id, attribute token). Only that semantic
 * may turn an unsuffixed value into a graph edge: numeric colors and scalars
 * share these names. Retain the separate .connect column for legacy producers. */
std::string texture_input_connection(const ovr::source::SceneReadContext& read_context,
                                     const std::string& shader, const std::string& input);

#ifdef OVR_BUILD_MDL

int register_mdl_texture(const ovr::materials::PreparedTexture& texture);

ovr::mdl::MaterialSource resolve_mdl_material(
    const ovr::source::SceneReadContext& read_context,const std::string& shader);

float mdl_opacity_threshold(const ovr::source::SceneReadContext& context,
                            const std::string& shader);

bool read_mdl_material(const ovr::source::SceneReadContext& read_context,
    const std::string& shader,GpuMaterialParams* out,float base[3]);
#endif

/* Append a triangle's 3 positions to P and 3 normals to N (parallel soups).
 * push_flat: the face normal (crisp box/mesh edges). push_smooth: per-vertex
 * normalize(pos) for a centred sphere (round shading). */
void face_normal(const float a[3], const float b[3], const float c[3], float o[3]);
void push_flat(std::vector<float>& P, std::vector<float>& N,
                      const float a[3], const float b[3], const float c[3]);
void push_smooth(std::vector<float>& P, std::vector<float>& N,
                        const float a[3], const float b[3], const float c[3]);

void synth_cube(float h, std::vector<float>& P, std::vector<float>& N);

/* Recursively subdivide a sphere triangle `depth` levels, projecting midpoints onto
 * the radius-r sphere; push_smooth emits normalize(pos) normals (round shading). */
void sphere_subdiv(std::vector<float>& P, std::vector<float>& N,
                   const float a[3], const float b[3], const float c[3],
                   float radius, int depth);

void synth_sphere(float radius, std::vector<float>& P, std::vector<float>& N);

/* USD's quadric gprims (Cylinder/Cone/Capsule) carry an `axis` token: the local axis the
 * shape is swept around. Map it to the component index the synth builders extrude along. */
int axis_index(const std::string& axis);

/* Place (radial_u, radial_v, along_axis) into world component order for `ax`. */
void axial(int ax, float u, float v, float along, float o[3]);

constexpr int kQuadricSegments = 32;

/* Cylinder: side wall + two caps, swept around `axis`. Smooth-ish shading comes for free
 * from push_flat's per-triangle normals, which is what Cube already uses. */
void synth_cylinder(float radius, float height, int ax,
                    std::vector<float>& P, std::vector<float>& N);

/* Cone: side wall to the apex + base cap. */
void synth_cone(float radius, float height, int ax,
                std::vector<float>& P, std::vector<float>& N);

/* Capsule: a cylinder of `height` with a hemisphere of `radius` on each end (USD's
 * definition: height is the CYLINDER length, the caps add radius beyond it). */
void synth_capsule(float radius, float height, int ax,
                   std::vector<float>& P, std::vector<float>& N);

/* Plane: a flat width x length quad whose NORMAL is `axis` (so the quad spans the other two
 * components). Unlike the quadrics, UsdGeomPlane pins WHICH spanned component each dimension
 * covers (schema docs + pxr's registered ComputeExtent plugin, the ground truth here):
 *   axis=Z: width -> X, length -> Y
 *   axis=X: width -> Z, length -> Y
 *   axis=Y: width -> X, length -> Z
 * i.e. width spans X unless X is the normal (then Z), length spans Y unless Y is the normal
 * (then Z). The quadrics' cyclic `axial` order transposed width/length for the non-Z axes.
 * Emit one winding only. The old duplicate reverse winding was exactly
 * coplanar, so normal/front-face AOVs exposed tile-shaped depth fighting on
 * large ground planes such as G1's 200 m collider. OVGL already draws both
 * sides by default; the opt-in culling path correctly follows `doubleSided`. */
void synth_plane(float width, float length, int ax,
                 std::vector<float>& P, std::vector<float>& N);

/* Turn vertex attributes and optional indices into a heap-owned SceneMesh. */
struct MeshPreparationMetrics {
    double compaction_ms{}, storage_ms{}, bounds_ms{};
};
SceneMesh make_mesh(const std::vector<float>& P, const std::vector<float>& Nrm,
                    const std::vector<float>& UV,
                    uint32_t validation_flags,
                    const float color[3], int has_color,
                    const double world16[16], const std::string& path,
                    int double_sided, int front_face_cw,
                    const std::vector<uint32_t>* source_indices = nullptr,
                    const std::vector<uint8_t>* boundary_locks = nullptr,
                    bool boundary_ownership_known = true,
                    MeshPreparationMetrics* metrics = nullptr);

size_t release_scene_mesh_geometry(SceneMesh& mesh, const SceneMesh* prototype = nullptr);
void release_scene_mesh_payload(SceneMesh& mesh, const SceneMesh* prototype = nullptr);

// Share immutable geometry while giving the placement its own path and pose.
// The caller owns the original mesh until every later reference is retired.
SceneMesh reference_mesh(const SceneMesh& prototype, int prototype_index,
                         const double world16[16], const std::string& path,
                         const float color[3], int has_color,
                         int double_sided, int front_face_cw);

void release_gaussian_field(SceneGaussianField& field);

float gaussian_half_to_float(uint16_t half);

bool read_gaussian_array(const ovr::source::SceneReadContext& read_context,
                         const std::string& path, const char* float_name,
                         const char* half_name, std::vector<uint8_t>& bytes,
                         bool& is_half);

float gaussian_component(const std::vector<uint8_t>& bytes, bool is_half,
                         size_t component);

void refresh_gaussian_world_bounds(SceneGaussianField& field);

bool make_gaussian_field(const ovr::source::SceneReadContext& read_context,
                         const std::string& path, SceneGaussianField& field);


bool read_scene_dome(const ovr::source::SceneReadContext& read_context, Scene* out);

bool read_authored_lights(const ovr::source::SceneReadContext& read_context);

bool read_scene_lights(const ovr::source::SceneReadContext& read_context,
                       const ovr::source::SceneReadContext* viewport_context = nullptr);

 // namespace


} // namespace ovr::provider::collection
