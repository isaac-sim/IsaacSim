// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
// Private scene synchronization: typed I/O, transform authority, census and mirror validation.
#include "context.h"
#include "provider/source/token_or_string.h"
#include "complete_snapshot_diff.h"
#include <optional>

namespace ovr::source { class SnapshotRecordColumns; }

extern "C++" {
namespace ovr::provider::stage {

bool complete_enqueue(be_ctx* be, ovstage_enqueue_result_t enqueue,
                      const std::string& operation, bool* out_completed = nullptr);

// Retry only a synchronously rejected, scalar, semantic-free one-byte boolean
// write using the alternate public DLPack code. Population and a public client
// can describe the same logical boolean as kDLBool or kDLUInt; OVStage keeps a
// column's first concrete type and correctly refuses an implicit type change.
// The values are required to be canonical 0/1 bytes, so this is a lossless
// adaptation to the destination's established public type, not a general cast.
bool complete_bool8_reconciling_write(
        be_ctx* be, ovstage_query_handle_t query,
        ovr::source::TokenOrString attribute, ovstage_ordinal_t ordinal,
        const ovstage_write_data_t& write, const std::string& operation,
        const uint8_t* binary_values, size_t binary_value_count);

bool ensure_viewport_lights(be_ctx* be, ovstage_ordinal_t ordinal);

// Seal an ordinal (advance the global write floor + drain the enqueue).
// The reset deletion transaction deliberately seals empty, then recreates the
// owned pair at its next write ordinal. Every normal consumer uses this hook.
bool seal_ordinal(be_ctx* be, ovstage_ordinal_t ordinal, bool* out_sealed = nullptr,
                  bool include_viewport_lights = true);

// Write raw bytes to (path, attr) at ordinal. `ragged` => one variable-length
// row per prim (2-D [1,nbytes]); otherwise a flat fixed buffer (1-D [nbytes]).
bool write_bytes(be_ctx* be, ovstage_ordinal_t ord, const std::string& path,
                 const std::string& attr, const void* data, size_t nbytes,
                 bool ragged, ovstage_attribute_semantic_t sem,
                 bool whole_tokens = false);

// POINT read of one attribute on one prim -> host bytes. Mirrors
// ovgl_scene.cpp::read_attr_host (CPU-only; the backend authors CPU tensors).
// When out_dtype/out_is_array are non-null they receive the stored column's
// DLPack dtype and ragged flag (finding 44's store-typed no-hint reads).
bool read_attr_host(be_ctx* be, ovstage_ordinal_t ordinal,
                    const std::string& prim_path, const std::string& attr_name,
                    std::vector<uint8_t>& out,
                    DLDataType* out_dtype = nullptr, bool* out_is_array = nullptr,
                    ovstage_attribute_semantic_t* out_semantic = nullptr);

/* ═══════════════════════════════════════════════════════════════════════════
 * Attach-lane helpers (ovrtx 0.4).
 *
 * Everything touching the EXTERNAL instance goes through the official public
 * vtable (the `ovstage_*` static-inline wrappers dispatch
 * instance->vtable->slot) and the path-dictionary vtable — never through
 * engine internals. The mirror (be->stage) is this backend's own instance and
 * uses the same public surface.
 * ═══════════════════════════════════════════════════════════════════════════ */

// Wait for + release an enqueued op on an arbitrary instance (external or
// mirror). Returns false (with g_be_err set) on any failure.
// The GL backend deliberately selects OVStage's CPU hierarchy model. It is
// available in GPU-less processes and keeps transform derivation owned by the
// same official OVStage provider that population, OVPhysX, and OVRTX share.
bool compute_hierarchy(be_ctx* be, ovstage_ordinal_t input_ordinal,
                       ovstage_ordinal_t output_ordinal,
                       const std::string& operation);

// Token -> string through a dictionary's vtable (dict-owned storage; copied).
// Native hierarchy owns virtual instance worlds, including composed ancestor
// changes absent from ordinary attribute deltas. Read only current world
// columns, then fold only proxy worlds. Retain the complete read for other
// consumers within this same sealed step; never reuse it across ordinals.
// Never copy prototype/local matrices over this public world authority.
// With transform_roots from transform_change_roots(), a window that cannot move
// any prototype or placement namespace reads nothing and leaves latest_worlds
// empty: hierarchy-derived proxy worlds are then unchanged by construction.
bool supplement_native_proxy_worlds(ovstage_instance_t* stage,
        ovstage_ordinal_t ordinal, const ovr::source::NativeInstances& instances,
        PulledScene* delta, std::optional<PulledScene>& latest_worlds,
        const std::vector<std::string>* transform_roots = nullptr,
        be_ctx* proxy_cache = nullptr);

// Prims whose transform state changed in one complete ordinary value window.
// Derived worlds can change only at or below these prims, so world refreshes
// may read just those subtrees. Returns nullopt when the window cannot be
// bounded that way: deletions, structure/reset columns, pseudo-root edits, or
// more than `limit` roots.
std::optional<std::vector<std::string>> transform_change_roots(
        const PulledScene& delta, size_t limit = 256);

// Columns the attached mirror treats as pure transform state. The mirror
// never copies these verbatim: localMatrix/omni:xform and worldMatrix feed the
// official hierarchy's local/world authority rule, while raw xformOp:* stay
// flattened. A committed change window containing only
// these columns cannot alter topology, materials, products, or prim
// existence — but it CAN move prims whose pose matters beyond their own
// vertices: cameras (re-derived per step from the merged view) and LIGHTS,
// whose composed world pose ovgl bakes into GpuLight at scene-build time.
// The kXformOnly path therefore refreshes light state alongside the mesh
// worldMatrix refresh (ovgl_refresh_transforms -> ovgl_scene_refresh_lights;
// 2026-07-19 fast-path adversary F1). Deleted columns never classify here:
// any tombstone in the window forces kFull.
// omni:fabric:{local,world}Matrix are the Kit/Fabric spellings of the same two
// columns. ovrtx_write_attribute rejects them on the OFFICIAL write path
// (deprecated; omni:xform is the sanctioned input), but a client that writes
// its own attached ovstage directly — Kit-ported samples do, and ovphysx's
// OvstageSource reads them as a transform source (OvstageSource.h:45) —
// deposits them in the change window all the same. Treating them as anything
// but transforms costs a full scene rebuild per frame AND drops the pose.
bool is_transform_column(const std::string& attr);

bool path_is_ancestor_or_self(const std::string& ancestor,
                              const std::string& path);

/* A transform-only window needs the expensive light refresh only when one of
 * its changed prims is a light or an ancestor of a supported light. The
 * retained pull already contains the authoritative type rows, so this check
 * is independent of renderer-internal caches and fails conservatively. */
bool transform_window_affects_lights(
    const ovr::source::SceneReadContext& source,
    path_dictionary_instance_t* dictionary,
    const std::map<std::string, std::vector<std::string>>& changes);
/* ── W3: refresh only what the window says moved ──────────────────────────
 *
 * Both fast lanes below already hold `delta` — the exact set of prims with
 * committed transform columns in this window — and both then called
 * ovgl_refresh_transforms, which re-reads EVERY cached mesh's worldMatrix and
 * re-derives EVERY 8-corner world AABB regardless. On a camera-only frame over
 * the 3,471-mesh warehouse that is one prim's worth of real change paid for at
 * full-stage cost, and it was the single biggest term left in the frame.
 *
 * ovgl_refresh_transforms_partial (src/ovgl/ovgl.cpp) takes that list, treats
 * each entry as a subtree ROOT (a worldMatrix recompose propagates to every
 * descendant, which is exactly what official hierarchy computation did at
 * o+1), and refreshes only the covered meshes plus the scene-bounds fixup. It
 * composes retained point-instance placements from current pose arrays as well
 * as ordinary mesh worlds. Any failure returns BEFORE last_ordinal is published
 * so the next render falls back to the
 * full-rebuild baseline. Its light/dome rescan fires whenever a listed path is
 * ancestor-or-equal of an authored light prim, which is what keeps the
 * 2026-07-19 F1 moved-DistantLight case re-lighting.
 *
 * Declared here rather than in renderer_interface.h on purpose: that header
 * mirrors the vibertx C ABI, and this is a repo extension. See its definition
 * for the contract.
 *
 * OVGL_PARTIAL_REFRESH=0 restores the unconditional full refresh (house style:
 * default is the fast path, the slow path stays measurable in one binary). */
extern "C" ovgl_result_t ovgl_refresh_transforms_partial(
    ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal,
    const char* const* paths, size_t npaths);
/* Same lights rule, but the caller certifies that mesh worlds changed only at
 * or below `paths`, so only those meshes are re-read (zero paths: none).
 * OVR_BOUNDED_MESH_REFRESH=0 restores the complete mesh refresh. */
extern "C" ovgl_result_t ovgl_refresh_transforms_bounded(
    ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal,
    const char* const* paths, size_t npaths);

bool partial_refresh_enabled();

/* The cheap-path publish, restricted to `delta`. Failure is non-fatal in both
 * callers — render_frame rebuilds from the sealed snapshot whenever the ordinal
 * it consumes was not published by a successful refresh. */
// `bounded`: the caller certifies every world change is at or below a delta
// key (see ovgl_refresh_transforms_bounded).
void refresh_transforms_for_delta(ovgl_renderer_t* renderer,
                                  ovstage_ordinal_t render_ordinal,
                                  const PulledScene& delta, bool bounded = false);

/* The same restriction for the kDelta lane. That lane classifies its window into
 * a column map rather than a PulledScene, and it gates its ordinal publication
 * on the refresh status, so this returns the status instead of discarding it.
 *
 * Before this, kDelta was the one refreshable lane that still re-read EVERY
 * cached mesh's worldMatrix and re-derived EVERY world AABB, even though it had
 * already computed the exact changed-prim set one block above. Lights stay
 * correct without the unconditional full re-read because
 * ovgl_refresh_transforms_partial rescans lights precisely when a listed path is
 * ancestor-or-equal of an authored light prim, and every changed prim -- a moved
 * light included -- is a key of `changes`. */
int refresh_transforms_for_changed_paths(
        ovgl_renderer_t* renderer, ovstage_ordinal_t render_ordinal,
        const std::map<std::string, std::vector<std::string>>& changes,
        bool bounded = false);

// Local side of the transform-authority rule shared by all mirror passes. The
// latest local spelling wins; pick_newer_world_authority separately chooses a
// strictly newer direct world value for official hierarchy to back-solve.
// Ties break toward the LAST spelling listed, so the order is
// population-derived, then deprecated-Fabric, then the official attach-era
// live-edit column: a client that writes both omni:xform and the Fabric
// name at one ordinal keeps exactly the pre-Fabric behaviour.
/* A read-only union of `changes` over `before`, for the transform-authority
 * columns only.
 *
 * transform_authority_changed used to materialize exactly this as a
 * std::map, which deep-copies every PulledColumn it takes -- including the
 * 128-byte matrix in its `bytes` vector -- once per changed prim, then frees
 * the lot. MEASURED 8.57 us per prim, 8.57 ms of a 51 ms frame on the
 * 1,000-crate scene: all malloc traffic to answer lookups of at most five
 * fixed names, none of which the pickers ever iterate.
 *
 * Restricting to authority columns is what the old filter did and is
 * unobservable here, because every name the pickers ask for IS an authority
 * column. */
class AuthorityView {
public:
    AuthorityView(const PulledColumns& before,
                  const PulledColumns& changes)
        : before_(&before), changes_(&changes) {}
    explicit AuthorityView(const PulledColumns& only)
        : before_(&only), changes_(nullptr) {}
    const PulledColumn* find(const char* name) const {
        if (changes_) {
            const auto overlay = changes_->find(name);
            if (overlay != changes_->end()) return &overlay->second;
        }
        const auto base = before_->find(name);
        return base == before_->end() ? nullptr : &base->second;
    }

private:
    const PulledColumns* before_;
    const PulledColumns* changes_;
};

//! `at(name)` yields the column or nullptr; shared by the map and view forms.
template <class Lookup>
const PulledColumn* pick_local_authority_at(const Lookup& at) {
    static const char* const kLocalSpellings[] = {
        "localMatrix", "omni:fabric:localMatrix", "omni:xform",
    };
    const PulledColumn* best = nullptr;
    for (const char* name : kLocalSpellings) {
        const PulledColumn* col = at(name);
        if (!col || col->deleted) continue;
        if (!best || col->ordinal >= best->ordinal) best = col;
    }
    return best;
}

inline auto map_lookup(const PulledColumns& cols) {
    return [&cols](const char* name) -> const PulledColumn* {
        const auto it = cols.find(name);
        return it == cols.end() ? nullptr : &it->second;
    };
}

const PulledColumn* pick_local_authority(
        const PulledColumns& cols);

const PulledColumn* pick_local_authority(const AuthorityView& cols);

// Official Fabric hierarchy accepts either authority form. Local writes are
// composed downward; a direct worldMatrix write is back-solved to local and
// kept for that update. Select the newest form per prim so legacy Fabric
// producers that publish world matrices remain visible while the canonical
// Runtime Core physics lane (omni:xform + reset=true) stays local-authoritative.

template <class Lookup>
const PulledColumn* pick_world_authority_at(const Lookup& at) {
    static const char* const kWorldSpellings[] = {
        "omni:fabric:worldMatrix", "worldMatrix",
    };
    const PulledColumn* best = nullptr;
    for (const char* name : kWorldSpellings) {
        const PulledColumn* col = at(name);
        if (!col || col->deleted) continue;
        if (!best || col->ordinal >= best->ordinal) best = col;
    }
    return best;
}

const PulledColumn* pick_world_authority(
        const PulledColumns& cols);

const PulledColumn* pick_world_authority(const AuthorityView& cols);

// Share this adoption decision across classifiers and all three mirror passes.
// Native logical proxies use their composed public world on an ordinal tie;
// ordinary prims keep the Core local-authority tie rule. A strictly newer
// explicit local write wins in either case; a missing world never wins.
bool reuse_authority_lookups();
const PulledColumn* newer_world_authority(const PulledColumn* local,
        const PulledColumn* world, bool native_proxy);
template <class Cols>
const PulledColumn* pick_newer_world_authority_in(const Cols& cols, bool native_proxy) {
    const PulledColumn* world = pick_world_authority(cols);
    if (!world) return nullptr;
    return newer_world_authority(pick_local_authority(cols), world, native_proxy);
}

const PulledColumn* pick_newer_world_authority(const PulledColumns& cols,
                                              bool native_proxy = false);

const PulledColumn* pick_newer_world_authority(const AuthorityView& cols,
                                               bool native_proxy = false);

// A reset local is already in world space. Preserve local authority, but
// publish its independently matching world from the same source ordinal too:
// bare Fabric mirrors otherwise miss unchanged-reset descendant dirtiness.
// Unknown flags, unequal/stale worlds and malformed matrices keep the old lane.
const PulledColumn* matching_reset_world(
        const PulledColumns& cols,
        const PulledColumn* local, const PulledColumn* world);

const PulledColumn* matching_reset_world(const PulledColumns& cols,
                                          const PulledColumn* local);

// A source world is an additional hierarchy publication, never a replacement
// authority. Admit a current local/world pair only when its actual parent chain
// proves forward composition and native inverse/backsolve agreement. Rendering
// population can expose a correct current world with reporting ordinal zero;
// its bytes, not equal metadata stamps, must satisfy the full proof.
using WorldMatrix = std::array<double, 16>;
using SourceParents = std::map<std::string, std::string>;

bool finite_affine_matrix(const PulledColumn* column, WorldMatrix* out);

bool known_reset_value(const PulledColumns& columns, bool* value);

using OvrTransformPair = std::pair<const PulledColumn*, const PulledColumn*>;
using OvrTransformSelections = std::map<const PulledColumns*, OvrTransformPair>;
OvrTransformPair ovr_select_transforms(const PulledColumns& columns);
OvrTransformPair ovr_selected_transforms(const PulledColumns& columns,
                                        const OvrTransformSelections* selections);
bool nonreset_world_pair(const PulledColumns& columns,
                         const PulledColumn* local, const PulledColumn* world);

bool nonreset_world_pair(const PulledColumns& columns);
WorldMatrix world_identity();

// USD/Fabric matrices use row vectors: childWorld = local * parentWorld.
WorldMatrix world_product(const WorldMatrix& a, const WorldMatrix& b);

bool world_close(const WorldMatrix& a, const WorldMatrix& b);

bool inverse_parent_world(const WorldMatrix& matrix, WorldMatrix* inverse);

// Strings are copied while the public result is retained. Never infer native
// reparenting from slash-separated names or retain views after result release.
bool clear_mirror_write_slot(MirrorWriteSlot* cache, const char* operation);

template<bool Raw = false, class ParentSink>
bool read_source_parents_to(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                         const std::vector<std::string>& paths, ParentSink&& publish, MirrorWriteSlot* cache = nullptr,
                         std::span<const ovx_primpath_t> path_ids = {}) {
    if (paths.empty()) return true;
    if (!path_ids.empty() && path_ids.size() != paths.size()) {
        set_be_err("mirror composition: parent identity count mismatch"); return false;
    }
    ovr::detail::WallProfile profile("source-parents", ordinal);
    auto* dictionary = ovstage_get_path_dictionary(stage);
    const char* setting = std::getenv("OVR_PARENT_PATH_CACHE");
    const bool use_cache = cache && (!setting || std::strcmp(setting, "0") != 0);
    if (cache && cache->unusable) {
        set_be_err("mirror composition: parent path-list retirement is unproven"); return false;
    }
    const bool cache_hit = use_cache && cache->owner == stage &&
        cache->dictionary == dictionary && cache->path_list != OVX_INVALID_PRIMPATH_LIST &&
        cache->paths == paths;
    ovx_primpath_list_t list = cache_hit ? cache->path_list : OVX_INVALID_PRIMPATH_LIST;
    if (!cache_hit) {
        if (use_cache && !clear_mirror_write_slot(cache, "replace parent path list")) return false;
        std::vector<ovx_string_t> names;
        if (path_ids.empty()) {
            names.reserve(paths.size());
            for (const auto& path : paths) names.push_back(to_ovx(path));
        }
        if (use_cache) {
            cache->owner = stage; cache->dictionary = dictionary; cache->paths = paths;
        }
        const bool created = dictionary && (path_ids.empty()
            ? path_dictionary_create_path_list_from_strings(dictionary, names.data(), names.size(), &list)
            : path_dictionary_create_path_list_from_paths(dictionary, path_ids.data(), path_ids.size(), &list)
            ).status == OVX_API_SUCCESS;
        if (use_cache) cache->path_list = list;
        if (!created) {
            set_be_err("mirror composition: parent path list failed");
            if (use_cache) (void)clear_mirror_write_slot(cache, "failed parent path list");
            return false;
        }
    }
    profile.mark(path_ids.empty() ? "path-list-strings" : "path-list-ids");
    ovstage_hierarchy_handle_t handle = OVSTAGE_INVALID_HIERARCHY_HANDLE;
    const auto queued = ovstage_get_hierarchy(stage, list, ordinal, OVSTAGE_HIERARCHY_PARENT, &handle);
    profile.mark("enqueue");
    const bool list_released = use_cache || path_dictionary_release_path_list_reference(dictionary, list).status == OVX_API_SUCCESS;
    bool ok = inst_complete(stage, queued, "mirror composition parent lookup");
    profile.mark("wait");
    ovstage_hierarchy_result_t result{};
    bool fetched = false;
    try { if (ok) {
        fetched = ovstage_fetch_hierarchy_result(stage, handle, &result) == OVSTAGE_OK;
        profile.mark("fetch");
        ok = fetched && result.ordinal == ordinal && result.input_count == paths.size() && result.items;
        for (size_t i = 0; ok && i < paths.size(); ++i) {
            const auto& item = result.items[i];
            ok = item.status == OVSTAGE_OK && item.path_count <= 1 &&
                 item.path_offset <= result.path_count && item.path_count <= result.path_count-item.path_offset;
            if constexpr (Raw) {
                if (ok && item.path_count && !result.paths) ok = false;
                if (ok) publish(i, item.path_count ? &result.paths[item.path_offset] : nullptr);
            } else {
                std::string_view parent;
                if (ok && item.path_count) {
                    ok = result.paths != nullptr;
                    if (ok) {
                        const auto& path = result.paths[item.path_offset];
                        ovx_string_t name = path.string;
                        if (!ovr::source::namesString(path))
                            ok = path_dictionary_get_strings_from_tokens(dictionary, &path.token, 1, &name).status == OVX_API_SUCCESS;
                        ok = ok && name.ptr && name.length && name.ptr[0] == '/';
                        if (ok) parent = std::string_view(name.ptr, name.length);
                    }
                }
                if (ok) publish(i, parent);
            }
        }
    }
    } catch (...) { ok = false; }
    profile.mark("decode");
    if (fetched && ovstage_release_hierarchy_result(stage, &result) != OVSTAGE_OK) ok = false;
    if (handle != OVSTAGE_INVALID_HIERARCHY_HANDLE &&
        !inst_complete(stage, ovstage_release_hierarchy(stage, handle), "mirror composition parent release")) ok = false;
    profile.mark("release");

    if (!ok || !list_released) { set_be_err("mirror composition: incomplete parent lookup"); return false; }
    return true;
}

bool read_source_parents(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                         const std::vector<std::string>& paths, SourceParents* parents, MirrorWriteSlot* cache = nullptr,
                         std::span<const ovx_primpath_t> path_ids = {});

// Only these columns participate in the mirror's transform-authority rule.
bool is_transform_authority_column(const std::string& name);

bool transform_authority_changed(
        const PulledColumns& before,
        const PulledColumns& changes,
        bool complete_snapshot, bool native_proxy = false);

// Reset changes affect hierarchy even when all matrix payloads are unchanged.
// Keep them in kDelta so the actual flag is copied, then restamp the selected
// authoritative matrix before computing hierarchy (the reset-only listener
// does not currently enqueue descendants). Match the same world/proxy/local
// selection used by the other mirror paths; never change its authority.
bool can_refresh_reset_xform_stack(
        const PulledColumns& columns,
        const std::string& attribute, bool native_proxy);
bool can_refresh_reset_xform_stack(
        const ovr::source::SnapshotRecordColumns& columns,
        const std::string& attribute, bool native_proxy);


// Columns no ovgl read path can consume, so a committed change to one cannot
// alter the picture. Deliberately a NARROW positive list of simulation-only
// namespaces (UsdPhysics / PhysX / articulation drive + state): anything not
// named here stays render-relevant and keeps the full-rebuild baseline, so
// the failure direction is "too slow", never "stale picture". Cross-check
// against ovgl's read universe (ovgl_scene.cpp kGeometryAttrs + the material
// terminal columns) before adding to this list.
bool is_simulation_only_column(const std::string& attr);

// Product/lens parameters are re-derived on every attached step. The attached
// projection currently ignores vertical aperture, aperture offsets and clipping
// range; EditPump still writes these Camera fields. These fields and the exact
// UI/RTX/runtime metadata below have no resident geometry/material scene consumer.
// Columns are still mirrored verbatim; only scene-cache invalidation is skipped.
// Warehouse Play authored RenderProduct.ecoMode and FabricStageInfo.lastGlobalTime
// together and rebuilt unchanged geometry/textures for over two minutes.
// Keep a positive list: an arbitrary attribute on a Camera or RenderProduct
// may still alter geometry, material bindings, visibility, or hierarchy.
// New/deleted prims and column deletions remain guarded by the delta caller.
bool is_parameter_metadata_refreshable_column(
        const PulledColumns& columns,
        path_dictionary_instance_t* dictionary,
        const std::string& attribute);

bool is_parameter_metadata_refreshable_column(
    const ovr::source::SnapshotRecordColumns&, path_dictionary_instance_t*, const std::string&);

bool is_point_instance_pose_column(const PulledColumns& columns,
    path_dictionary_instance_t* dictionary, const std::string& attribute);
bool is_point_instance_pose_column(const ovr::source::SnapshotRecordColumns& columns,
    path_dictionary_instance_t* dictionary, const std::string& attribute);


// Exact applied APIs observed in the complete Warehouse startup window. The
// scene only asks for PhysicsCollisionAPI on already enumerated geometry; none
// of these APIs adds a geometry/material/light/native-instance consumer. Never
// infer safety from an OmniRtx prefix or from an unknown schema's spelling.
bool isolated_render_configuration_schemas(
        const PulledColumn& column, const std::string& type,
        path_dictionary_instance_t* dictionary);

// Candidate contract: wholly new render-configuration branches only. No
// existing resident-scene descendant, inherited consumer, material target,
// custom schema or native-instance namespace is admitted by this gate.
// Re-derive products as usual, and mirror every accepted column verbatim.
std::set<std::string> new_render_configuration_rows(
        const ovr::source::SceneReadContext& source, const std::set<std::string>& mirrored,
        path_dictionary_instance_t* dictionary, const ovr::source::NativeInstances& instances,
        bool census_unchanged);

// Rebuild the prim/attr existence bookkeeping from the store after a USD
// ingestion op mutated it. Lazy by design: ingestion entries only mark
// be->stage_dirty; the rebuild runs at the next consumer that needs
// bookkeeping (be_prim_has_attr / be_prim_exists / be_read_array /
// be_attr_type / be_reset_stage / be_stage_has_render_product). The rebuild
// uses the same seal-and-advance discipline as be_read_array — the seal makes
// population-authored columns visible and the ordinal advance keeps later
// writes above the new floor, so the single-open-frame trap (finding 13's
// family) cannot re-form.
bool refresh_bookkeeping_if_dirty(be_ctx* be);

// Enqueue-result + wait discipline for the official async population surface
// (exported by the already-linked libovstage). On failure `*err_out` carries
// the population engine's own error text.
std::string pop_error_detail();

bool pop_complete(be_ctx* be, ovstage_population_enqueue_result_t enqueue,
                  const std::string& operation, std::string* err_out);

// Write one pulled column into the mirror at `ord` (single-prim UPSERT).
bool mirror_write_column(be_ctx* be, ovstage_ordinal_t ord, const std::string& path,
                         const std::string& attr, const void* data, size_t nbytes,
                         DLDataType dtype, ovstage_attribute_semantic_t sem, bool is_array);

// Attached-source values already reside in the retained snapshot. Admission
// validates their element sizes and the two reset aliases without building a
// second row store or recording layouts that no consumer reads.
struct SourceValidationRow {
    SourceColumnLayout layout;
    const uint8_t* data = nullptr;
    size_t nbytes = 0;
};

// One prim's columns are admitted together. Only its two reset aliases need
// cross-row state; retain no per-scene map or copied path. The path and source
// payloads must outlive this synchronous validator.
struct SourceAdmissionValidation {
    explicit SourceAdmissionValidation(const std::string& prim) : path(prim) {}
    SourceAdmissionValidation(std::string&&) = delete;
    SourceAdmissionValidation(const std::string&&) = delete;
    const std::string& path;
    std::array<std::optional<SourceValidationRow>, 2> reset_aliases;
};

bool validate_source_admission_row(SourceAdmissionValidation* validation,
                                   const std::string& attr,
                                   const void* data, size_t nbytes, DLDataType dtype,
                                   ovstage_attribute_semantic_t semantic, bool is_array);

// Cumulative mirror-write accounting. Intern counts only native path/query
// construction; warm writes reuse up to eight exact ordered-path queries.

bool clear_mirror_write_slot(MirrorWriteSlot* cache, const char* operation);

// Official OVStage hierarchy computation updates an existing
// omni:fabric:worldMatrix column; it intentionally does not invent one. Seed
// that output alongside the first omni:xform write, exactly as official USD
// population does. The seed is only structural -- the hierarchy pass replaces
// it with the composed value before the render ordinal is sealed.
bool mirror_write_local_transform(be_ctx* be, ovstage_ordinal_t ord,
                                  const std::string& path,
                                  const uint8_t* bytes, size_t nbytes);

// Delete a whole prim from the mirror at `ord`.
bool mirror_delete_prim(be_ctx* be, ovstage_ordinal_t ord, const std::string& path);

// Author real DistantLight prims directly into the provider-owned OVStage.
// Their +Z axes point toward the light in camera-local coordinates. Consumers
// rotate those directions for each render product; camera orbit never writes
// these rows. No source/USD stage or renderer-global camera is modified.
bool ensure_viewport_lights(be_ctx* be, ovstage_ordinal_t ordinal);

// Tombstone named attributes on one mirrored prim at `ord` (per-attribute
// delete: the prim and its sibling columns live on). The mirror is an
// accumulating UPSERT store, so a column the attached stage deleted must be
// tombstoned here too or every warmed renderer keeps rendering it forever
// (fast-path adversary F2, 2026-07-19). Deleting a column the mirror never
// carried is an engine-level idempotent no-op; the queried prim must exist.
bool mirror_delete_columns(be_ctx* be, ovstage_ordinal_t ord, const std::string& path,
                           const std::vector<std::string>& attrs);

// USD Camera schema defaults (authored values override; population only
// mirrors AUTHORED attributes, so unauthored ones fall back to the schema).
constexpr float kUsdDefaultFocalLength = 50.0f;
constexpr float kUsdDefaultHorizontalAperture = 20.955f;

bool pulled_scalar_f32(const PulledScene& scene, const std::string& prim,
                       const std::string& attr, float* out);

const PulledColumn* pulled_live_column(const PulledScene& scene,
                                       const std::string& prim,
                                       const char* attr);

bool pulled_float_scalar(const ovr::source::ColumnValueView& column, double* out);
bool pulled_uint32_scalar(const ovr::source::ColumnValueView& column, uint32_t* out);
bool pulled_int32_scalar(const ovr::source::ColumnValueView& column, int32_t* out);
// omni:sensor:frameLimit as a frame count, or kUnlimitedFrames. The released
// schema's signed int is unlimited when negative (the default is -1) and
// renders no frames at 0, as in OVRTX; an earlier schema's unsigned int is
// unlimited at 0. False, leaving *out unchanged, for any other type.
bool pulled_frame_limit(const ovr::source::ColumnValueView& column, uint64_t* out);
bool pulled_bool_scalar(const ovr::source::ColumnValueView& column, bool* out);
bool pulled_rational_f64(const ovr::source::ColumnValueView& column, ovrtx_ovgl_cadence::Rational* out);

bool pulled_float_scalar(const PulledColumn& column, double* out);

bool pulled_uint32_scalar(const PulledColumn& column, uint32_t* out);

bool pulled_bool_scalar(const PulledColumn& column, bool* out);

bool pulled_rational_f64(const PulledColumn& column,
                         ovrtx_ovgl_cadence::Rational* out);

// The Depth-class image var ovgl expresses: the official 0.4 depth AOV with
// image-plane (perpendicular, camera-linear) semantics. The rasterizer's
// z-buffer linearizes to exactly this quantity; DepthSD (reverse-z unitless)
// is pinned broken in the official 0.4.0 C readback and DistanceToCameraSD
// (Euclidean) is a possible follow-on — see the contract-ledger notes.
constexpr const char* kDepthVarName = "DistanceToImagePlaneSD";

// Stage units -> meters for the depth payload. OVStage 0.2 publishes requested
// stage metadata on the root prim under the `usd-metadata:` namespace. A stage
// that never went through population (raw-authored columns) has no row, and
// the official USD fallback 0.01 applies — measured
// on the official 0.4 engine: with metersPerUnit unauthored, DistanceTo*SD
// payloads read stage units x 0.01 (official-depth probe, 2026-07-20).
constexpr double kUsdFallbackMetersPerUnit = 0.01;

double pulled_meters_per_unit(const ovr::source::SceneReadContext& source);

// ── CONTRACT-BACKLOG round helpers (query snapshot / picking / selection) ────

int be_sem_of(ovstage_attribute_semantic_t s);

// Discovery preserves the legacy flattened attribute surface without reading
// the renderer-owned stage. The source owns token IDs; stored strings own their
// lifetime independently of either stage and of subsequent failed updates.
std::map<std::string, SnapPrim> prepare_discovery(
    be_ctx* be, const ovr::source::SceneReadContext& source, path_dictionary_instance_t* dictionary,
    const std::map<std::string, std::vector<std::string>>* changes = nullptr);

ovstage_attribute_semantic_t ovstage_sem_of(int be_sem);

bool prim_is_pickable(be_ctx* be, const std::string& path);

// One GPU query per rectangle. A failure must reach the caller rather than
// becoming an empty selection or thousands of synchronous point queries.
// Non-pickable front surfaces still occlude the surfaces behind them.
bool sample_pick_rect(be_ctx* be, float l, float t, float r, float b,
                      std::vector<PickHitBE>* out, std::string* err);

bool publish_selection(be_ctx* be);

}
} // extern C++  // namespace

