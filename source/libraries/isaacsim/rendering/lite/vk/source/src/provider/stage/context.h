// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

#pragma once
// Private stage attachment, retained snapshot and sensor scheduling state.
// SPDX-License-Identifier: Apache-2.0
// Stage attachment, scene interpretation and render scheduling.
// Derived from Kit ovrtx-gl at 9109cccafe9db6962996da361f0fde8709ca59ac;
// maintained here independently of its OpenGL renderer and build scripts.
#include "backend_interface.h"
#include "render_product.h"
#include "selection_metadata.h"
#include "selection_state.h"
#include "materials/material_session.h"
#include "provider/source/attribute_reader.h"
#include "provider/source/scene_attributes.h"
#include "provider/source/scene_reader_context.h"
#include "provider/source/parent_read_validation.h"
#include "provider/source/world_read.h"
#include "provider/source/world_selection.h"
#include "provider/source/snapshot_column_bindings.h"
#include "provider/source/source_path_query.h"
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
#include "provider/source/fabric_world_reader.h"
#include "provider/source/fabric_changes.h"
#endif
#include "provider/source/read_worker.h"
#include "provider/lighting/camera_exposure.h"
#include "provider/source/transform_updates.h"
#include "provider/source/stage_api.h"
#include "camera_pose_history.h"
#include "core/wall_profile.h"
#include "provider/render_output.h"
#include "provider/scene/transform_transaction.h"
#include "provider/scene/visibility_state.h"
#include <optional>
#include "provider/path_resolution.h"
#include "provider/sorted_lookup.h"
#include "mirror_tensor_shape.h"
#include "render_var_policy.h"
#include "sensor_cadence.h"
#include "ovgl_scene.h"
#include "ovgl_viewport_lights.h"
#include "provider/source/native_instances.h"
#include "journal_ingestion.h"

#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>
#include "public_stage_paths.h"
#include "renderer_interface.h"
#include <ovx/types.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <atomic>
#include <future>
#include <thread>
#include <memory>
#include <new>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#ifdef __linux__
#include <sys/syscall.h>
#include <dlfcn.h>
#include <unistd.h>
#endif

namespace ovr::provider::stage {

using namespace ovr::source;

inline constexpr const char* kLocalMatrixAttribute = "omni:xform";
inline constexpr const char* kWorldMatrixAttribute = "omni:fabric:worldMatrix";
inline constexpr const char* kResetXformStackAttribute = "omni:resetXformStack";

}  // namespace
using namespace ovr::provider::stage;

namespace ovr::provider::stage {

// One enumerated attribute / prim of a be_scene_snapshot (CONTRACT-BACKLOG
// query round). Payload metadata is snapshot-owned; attribute names are
// interned in be_ctx. Pointers stay valid until be_snapshot_release / be_destroy.
struct SnapAttr {
    std::string_view name;
    DLDataType dtype{};
    bool is_array = false;
    int semantic = BE_SEM_NONE;
};
struct SnapPrim {
    std::string path;
    std::string type;
    std::vector<SnapAttr> attrs;
};

// Selection-outline styling (CONTRACT-BACKLOG selection round). Colors are
// straight-alpha RGBA in [0,1].
struct SelStyle {
    float outline[4] = {1.0f, 0.6f, 0.0f, 1.0f};  // official default orange
    float fill[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

struct PendingPickRect {
    float l = 0, t = 0, r = 0, b = 0;
};

struct PickHitBE {
    uint64_t geometry_id{};
    std::string path;
    double pos[3] = {0, 0, 0};
};

bool is_simulation_only_column(const std::string& attr);
bool is_transform_column(const std::string& attr);

// These two native rows belong to the GL provider, even if a source happens
// to author the same paths. No source-light census or photometric parsing.
inline bool is_viewport_light_path(const std::string& path) {
    return path == ovgl::detail::kViewportLightPaths[0] ||
           path == ovgl::detail::kViewportLightPaths[1];
}
inline void discard_viewport_light_collisions(PulledScene& scene) {
    for (const char* path : ovgl::detail::kViewportLightPaths) scene.erase(path);
}

inline bool pulled_columns_equal(const PulledColumn& a, const PulledColumn& b) {
    // Payload identity excludes provenance. Transform restamps additionally
    // need the per-prim authority check below: newer identical local/world
    // bytes can select a different matrix to forward to the mirror.
    return ovr::source::equalColumnValue(a, b);
}

}  // namespace
using namespace ovr::provider::stage;

using SourceColumnLayout = std::tuple<uint8_t, uint8_t, uint16_t,
                                     ovstage_attribute_semantic_t, bool, size_t>;

// Most prims have only a few columns. Keep their ordered names contiguous;
// the renderer-owned name pool also owns names used by retained discovery.
using SourceAttributeNames = std::vector<std::string_view>;
inline bool has_source_attribute(const SourceAttributeNames& names, std::string_view name) {
    return std::binary_search(names.begin(), names.end(), name);
}
inline void erase_source_attribute(SourceAttributeNames& names, std::string_view name) {
    const auto found = std::lower_bound(names.begin(), names.end(), name);
    if (found != names.end() && *found == name) names.erase(found);
}

using MirrorWriteSlot = ovr::source::SourcePathQuery;

// Bindings belong to this source owner/dictionary and transform generation.
// Owned identities are validated by fresh hierarchy reads or a complete application-owned transform window.
struct DirectSourceBindings {
    ovstage_instance_t* owner = nullptr;
    path_dictionary_instance_t* dictionary = nullptr;
    uint64_t generation = 0;
    // Some OVStage revisions omit derived parent rows from the attribute read
    // after a physics publication. The hierarchy API remains a complete
    // current-parent validation for this binding generation.
    bool use_hierarchy_parent_read = false;
    // Current parents were proven for this ordinal; a step's second transform
    // preparation (after a fallback world refresh) need not read them again.
    // Every ordinal, zero included, is valid, so none is held until proven.
    std::optional<ovstage_ordinal_t> parents_validated_ordinal;
    std::vector<std::string> paths;
    SourceQueryIdentity path_identity;
    std::vector<ovr::scene::TransformState::NodeId> nodes;
    std::vector<ovx_token_t> parent_tokens;
    std::vector<std::string> parent_names;
    std::vector<ovx_primpath_t> parent_ids;
    std::vector<ovx_primpath_t> source_ids;
    std::unordered_map<ovx_primpath_t, size_t> source_rows;
};

// Renderer-owned identities and immutable-generation topology. Ordinary source
// admission/rebuilds govern invalidation; complete range windows may select
// affected consumers. Applications do not declare update sets or ownership.
struct WorldConsumerBindings {
    ovstage_instance_t* owner = nullptr;
    path_dictionary_instance_t* dictionary = nullptr;
    uint64_t generation = 0, renderer_revision = 0;
    std::set<std::string> cameras;
    std::vector<std::string> paths;
    SourceQueryIdentity path_identity;
    WorldReadLayout layout;
    std::vector<ovr::scene::TransformEdit> edits;
    ovr::source::WorldSelection selection;
    std::vector<ovr::scene::TransformState::NodeId> changed_nodes;
    std::vector<size_t> selected_rows;
    std::vector<std::string> selected_paths;
    SourceQueryIdentity selected_path_identity;
    WorldReadLayout selected_layout;
    std::vector<ovr::scene::TransformEdit> selected_edits;
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
    std::unique_ptr<FabricWorldReader> fabric_reader;
#endif
};
// Complete public world snapshots for the mirror path. These are scratch rows,
// not a no-change declaration; every refresh reads and verifies current values.
struct WorldSnapshotBindings {
    ovstage_instance_t* owner = nullptr;
    path_dictionary_instance_t* dictionary = nullptr;
    ovr::source::SnapshotColumnBindings destinations;
    ovr::source::NumericSnapshotRead::WorldRefreshScratch numeric_scratch;
    std::vector<std::string> paths;
    SourceQueryIdentity path_identity;
    WorldReadLayout layout;
    std::vector<PulledColumn> values;
    // Rows ordered by path for subtree lookup; cleared whenever paths change.
    std::vector<size_t> order;
};
// Current public worlds plus the small set of prototype local dependencies.
// Borrowed snapshot columns are invalidated before any membership mutation.
struct PrototypeWorldBindings {
    const void* snapshot{};
    ovstage_instance_t* owner{};
    path_dictionary_instance_t* dictionary{};
    uint64_t generation{}, local_revision{}, consumer_revision{};
    std::set<std::string> cameras;
    std::vector<std::string> world_paths, local_paths, parent_paths;
    std::vector<const PulledColumn*> world_columns;
    std::vector<ovr::scene::TransformEdit> world_edits, local_inputs;
    std::vector<ovr::scene::ResolvedLocalEdit> local_edits;
    void invalidate() noexcept { generation = 0; }
};
struct be_ctx {
    // Caller-serialized, renderer-local, owning mailbox. Never retains tensors.
    ovr::source::TransformWindow owned_transforms;
    uint64_t owned_after = 0;
    bool owned_notified = false;
    // Host-certified first input ordinal for the next step at
    // declared_input_ordinal (ovrtx.raster.input_window.v1); consumed per step.
    bool input_window_declared = false;
    uint64_t declared_input_start = 0;
    uint64_t declared_input_ordinal = 0;
    uint32_t declared_input_flags = 0; // input_window.v2 flags.

    std::shared_ptr<TransformUpdates> transform_updates;
    // Producer-journal steady-state ingestion; releases handles via reset().
    std::unique_ptr<ovr::provider::stage::JournalIngestion> journal;
    std::unique_ptr<ReadWorker> world_read_worker;
    std::unique_ptr<ReadWorker> change_read_worker;
    std::unique_ptr<ReadWorker> journal_proof_worker;
    ovr::scene::TransformState direct_transforms;
    ovr::scene::TransformWorkspace direct_workspace;
    DirectSourceBindings direct_bindings;
    std::vector<ovr::scene::TransformEdit> direct_edits;
    ovr::scene::VisibilityState direct_visibility;
    const ovr::scene::TransformState* direct_pending = nullptr;
    MirrorWriteSlot direct_parent_paths; // Owns names only; parent values are freshly read.
    MirrorWriteSlot native_world_paths;
    MirrorWriteSlot world_subtree_paths; // Subtree rows of a bounded transform window.
    MirrorWriteSlot selected_world_paths;
    MirrorWriteSlot prototype_input_paths;
    WorldConsumerBindings world_consumers;
    WorldSnapshotBindings world_snapshot;
    PrototypeWorldBindings prototype_worlds;

    bool direct_transforms_valid = false;
    bool direct_world_compatible = false;
    bool direct_mirror_stale = false;
    bool direct_bypass_active = false;
    // A discarded speculative journal frame left unproven instance poses in the
    // renderer: the next ordinary publication refreshes every record.
    bool direct_force_full_publication = false;
    // Journal steps counted for OVR_VERIFY_JOURNAL=N.
    uint64_t journal_verify_steps = 0;
    using DirectLayout = ovr::source::ColumnLayout;
    using DirectEditKind = ovr::source::EditKind;
    using DirectColumn = ovr::source::ColumnPolicy;
    ovr::source::SceneLayouts direct_layouts;
    ovr::source::ColumnPolicyPool direct_layout_pool;
    ovstage_instance_t* direct_layout_owner = nullptr;
    path_dictionary_instance_t* direct_layout_dictionary = nullptr;

    ovstage_instance_t*     stage = nullptr;
    ovgl_renderer_t*        renderer = nullptr;
    // Enabled unconditionally by be_create for every real provider context.
    // Raw data-plane fixtures can still construct an empty be_ctx directly.
    bool viewport_lights_enabled = false;
    bool viewport_lights_dirty = true;
    bool viewport_lights_clear_existing = false;

    // Accumulating write ordinal. All writes target cur_ordinal; be_step runs
    // the two-ordinal cadence and advances it by 2; be_read_array seals and
    // advances by 1.
    ovstage_ordinal_t cur_ordinal = 1;

    // Prim / attribute existence bookkeeping for ovrtx prim-mode semantics.
    std::set<std::string> prims;
    std::map<std::string, std::set<std::string>> attrs;  // prim -> attr names
    // Last accumulating ordinal at which OVRTX authored omni:xform for a
    // prim. A reset-only write also restamps the unchanged local transform,
    // which is a conservative trigger across official incremental hierarchy
    // implementations. Tracking avoids replacing a real local edit queued in
    // the same frame.
    std::map<std::string, ovstage_ordinal_t> local_write_ordinals;

    // Camera state mirrors the last successfully configured render product.
    bool cam_valid = false;
    int  width = 0, height = 0;
    ovgl_camera_t last_cam{};
    // Match the renderer default and retain the current product projection.
    ovgl_projection_t last_projection{OVGL_PROJECTION_PERSPECTIVE, 1.0, 0.0, 0.0, 0.0, 0.0};

    // Last rendered RGBA8 buffer. Published results take immutable snapshots;
    // each render writes a new frame on a host allocation that no result/map
    // still observes, reusing released allocations from a bounded pool.
    ovrtx_ovgl_detail::FrameStorage frame;
    bool have_frame = false;

    // ── Attach lane (ovrtx 0.4) ──
    // Borrowed external instance (never written; consumed only through its
    // official 28-slot public vtable + path-dictionary vtable).
    ovstage_instance_t* ext = nullptr;
    // Admitted source membership, retained to detect disappearance on re-anchor.
    std::set<std::string> mirror_pulled;
    // Admitted source columns plus derived localMatrix metadata. Payloads stay
    // in attached_pull; these shared names support deletion and discovery.
    std::map<std::string, SourceAttributeNames> mirror_cols;
    // Steady-state cache for be_step_attached (perf; 2026-07-18 rig profile:
    // ~2.8 s/step of which >99% re-derived unchanged state). Holds the merged
    // committed snapshot of the attached stage as of `attached_pull_ordinal`.
    // Sound because committed data is sealed and immutable, so a step at the
    // same ordinal is a byte-identical pull and a later ordinal is exactly the
    // prior snapshot + the changes in (attached_pull_ordinal, ordinal].
    // Invalidated whenever the mirror stops matching it (be_reset_stage —
    // which attach/detach also route through).
    std::optional<ovr::source::NumericSnapshotRead> attached_pull;
    // Units of the last successfully rendered source, also valid after a failed update.
    std::optional<double> attached_meters_per_unit;
    ovr::source::NumericSnapshotRead::ValueUpdateScratch attached_value_updates;
    ovstage_ordinal_t attached_pull_ordinal = 0;
    bool attached_pull_valid = false;
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
    std::unique_ptr<FabricChanges> fabric_changes;
#endif
    // Owned topology paired with the last successful attached snapshot. It is
    // only consulted while that snapshot remains valid; failed steps and
    // attach/reset already invalidate that shared admission guard.
    ovr::source::NativeInstances attached_native_instances;
    bool attached_native_instances_valid = false;
    // Instance-proxy paths seen by the last complete proxy-world read, for the
    // census they were read under (supplement_native_proxy_worlds).
    ovr::source::NativeInstances proxy_world_census;
    std::vector<std::string> proxy_world_paths;
    bool proxy_world_paths_valid = false;
    // Scene-scale policy decided once per attachment, before the backend is
    // created (OVR_LARGE_SCENE, OVR_LARGE_SCENE_PRIMS; docs/dsx-realtime.md).
    bool large_scene_decided = false;
    bool large_scene = false;
    // Application stage-notification contract (OVR_STAGE_NOTIFICATIONS_*),
    // declared per renderer and kept across attachments and resets.
    uint32_t stage_notifications = 0;
    // Renderer-owned snapshot revision, advanced on a complete refresh.
    // Structural/schema edits synchronize through update_from_stage().
    uint64_t attached_snapshot_revision = 0;
    // Match-all handle for the delta pull, pinned to attached_snapshot_revision.
    PullQuery attached_pull_query;
    std::set<std::string> attached_attribute_universe;
    // Attribute registry size observed with that universe's complete read; 0
    // when unknown. Growth means a first-time name invisible to range proofs.
    size_t attached_registry_attributes = 0;
    // Highest population ordinal acknowledged by update_from_stage but not
    // yet consumed by an attached step. Population's public pairing contract
    // calls this a re-anchor: the next step takes a complete public snapshot,
    // then diffs it against attached_pull so only changed columns reach the
    // mirror. This preserves deletion/new-column correctness without the
    // multi-second whole-scene rewrite of an unconditional cold rebuild.
    // Every ordinal, zero included, is valid: pending says whether one is held.
    ovstage_ordinal_t attached_snapshot_ordinal = 0;
    bool attached_snapshot_pending = false;
    // Mirror ordinal the last successful attached step rendered at; renders
    // for proven-unchanged steps reuse it so ovgl keeps its cached scene.
    ovstage_ordinal_t attached_render_ordinal = 0;
    // Per-product / per-var outputs of the last be_step_attached (or the
    // detached real-RenderProduct step, extra E2). `data` is RGBA8 for
    // BE_VAR_FMT_RGBA8 and row-major float32 meters for BE_VAR_FMT_F32_DEPTH
    // (both w*h*4 bytes; see the iface enumeration contract).
    struct AttachedVar {
        std::string render_var_path;
        std::string source_name;
        std::string source_type;
        std::shared_ptr<const ovrtx_ovgl_detail::FrameBuffer> data;
        int format = BE_VAR_FMT_RGBA8;
        int w = 0, h = 0;
    };
    struct AttachedProduct {
        std::string path;
        bool converged = true;
        // One AttachedProduct is one produced sensor frame.  A product may
        // therefore occur multiple times in this vector; the ABI side groups
        // adjacent rows back into one render-product output.
        double frame_start_time = 0.0;
        double frame_end_time = 0.0;
        std::vector<AttachedVar> vars;
        // Pick results of this product's render (CONTRACT-BACKLOG picking).
        bool has_pick = false;
        std::vector<PickHitBE> pick_hits;
    };
    std::vector<AttachedProduct> attached_products;

    // Successful-step sensor history.  Only products present in the latest
    // set survive: omission intentionally discards partial cadence history,
    // as required by ovrtx 0.4.  Updates are prepared transactionally and
    // committed only after every due render succeeds.
    struct SensorHistory {
        std::string sensor_path;
        bool has_sensor_rate = false;
        bool auto_triggered = false;
        bool continuous_exposure = false;
        bool partial_outputs = true;
        ovrtx_ovgl_cadence::Rational capture_duration{0.0, 1.0};
        uint64_t auto_frames_produced = 0;
        uint64_t auto_frame_limit = ovrtx_ovgl_cadence::kUnlimitedFrames;
        // SensorInfo owns these independently of timing mode. A live
        // continuous -> instant/auto edit therefore carries a partial
        // exposure's start into the next accepted full callback.
        uint64_t frame_split_index = 0;
        int64_t full_frame_start_nanoseconds = 0;
        double full_frame_start_time = 0.0;
        ovrtx_ovgl_cadence::History cadence;
        ovrtx_ovgl_cadence::ContinuousHistory continuous;
        // Camera T1 is observed on every selected successful step, even when
        // cadence produces no frame. This lives in the same pending/commit
        // transaction as cadence so a later render or result-mapping failure
        // cannot leak a future pose into the next step.
        ovrtx_ovgl_camera_history::ProductHistory camera;
    };
    std::map<std::string, SensorHistory> sensor_history;
    // A rendered step is not API-visible until ovrtx_ovgl.cpp has collected
    // and stored every output handle. Keep the next cadence here so an
    // allocation/mapping failure above the backend seam can still roll back.
    std::map<std::string, SensorHistory> pending_sensor_history;
    bool sensor_history_pending = false;

    // Local (open_usd) lane per-step derivation cache. The legacy product
    // step re-pulled the WHOLE scene every frame only to re-derive an
    // unchanged product list + camera scalars (measured 292 ms/step on
    // Kitchen_set while the actual GPU draw was 1.7 ms). Valid while every
    // committed change since `local_products_ordinal` is a pure transform
    // column (is_transform_column) — anything else re-derives via the full
    // pull. Invalidated with the stage (be_reset_stage).
    std::vector<DerivedProduct> local_products;
    std::vector<std::string> local_product_keys;
    // Products skipped by a step because they did not derive (unknown prim,
    // no camera, ...) — warned once per path, not per step: Kit's viewport
    // loop steps its configured list at frame rate.
    std::set<std::string> warned_skipped_products;
    // OVStage intentionally rejects a plural write containing two public
    // names which alias the same Fabric column.  The attached USD population
    // can expose both spellings during a live transform edit; report the
    // compatibility fallback once, not on every subsequent camera/object
    // move that encounters the same source shape.
    bool warned_path_batch_alias_fallback = false;
    // A public OVStage destination can already own a byte-compatible scalar
    // column under the alternate DLPack bool/uint8 spelling. Report the
    // provider-neutral type reconciliation once rather than per mirrored row.
    bool warned_bool8_type_reconciliation = false;
    ovstage_ordinal_t local_products_ordinal = 0;
    bool local_products_valid = false;
    uint64_t local_structure_gen = 0;
    StructureProbe local_structure_probe;
    // Match-all handle for the local delta pull, pinned to local_structure_gen.
    PullQuery local_pull_query;
    std::set<std::string> local_attribute_universe;

    // Immutable names outlive every publication and retained query snapshot.
    // Rehash does not invalidate element references; reset may clear names only
    // when no old snapshot survives the stage replacement.
    std::unordered_set<std::string> snapshot_names;
    std::string_view snapshot_name(const std::string& name) {
        return *snapshot_names.insert(name).first;
    }
    void note_source_attribute(const std::string& path, const std::string& name) {
        auto& names = mirror_cols[path];
        const auto next = std::lower_bound(names.begin(), names.end(), name);
        if (next == names.end() || *next != name)
            names.insert(next, snapshot_name(name));
    }

    // Metadata from the last successful attached publication; no payload bytes.
    std::map<std::string, SnapPrim> published_discovery;

    // ── Query snapshots (CONTRACT-BACKLOG query round) ──
    std::map<unsigned long long, std::vector<SnapPrim>> snapshots;
    unsigned long long next_snapshot = 1;

    std::vector<PickHitBE> immediate_pick_hits;
    // ── Selection outline + pickable + pick state (CONTRACT-BACKLOG) ──
    bool sel_enabled = false;
    int sel_width = 2;
    int sel_fill_mode = 1;  // OVRTX_SELECTION_FILL_MODE_GLOBAL
    std::map<std::string, uint8_t> sel_groups;   // path -> group (non-zero)
    std::map<uint8_t, SelStyle> sel_styles;      // group -> style
    std::map<std::string, bool> pickable_state;  // absent == pickable
    std::map<std::string, PendingPickRect> pending_pick_rects;  // product -> rect

    bool sel_dirty = true;

    // ── Detached USD-ingestion lane (finding 43) ──
    // An _open_usd_* population op has succeeded on be->stage.
    bool populated = false;
    // Bookkeeping refresh pending: population authored prims the prim/attr
    // existence sets have not seen yet. Refreshed lazily (see
    // refresh_bookkeeping_if_dirty) — never inside the ingestion entry, so
    // the caller-owned accumulating ordinal is not sealed under the writer.
    bool stage_dirty = false;

    bool reuse_noted_prims = true;
    void note(const std::string& path) { prims.insert(path); }
    void note(const std::string& path, const std::string& attr) {
        if (!reuse_noted_prims) {
            prims.insert(path);
            attrs[path].insert(attr);
            return;
        }
        auto found = attrs.lower_bound(path);
        if (found == attrs.end() || found->first != path) {
            prims.insert(path);
            found = attrs.try_emplace(found, path);
        }
        found->second.insert(attr);
    }
    bool has_attr(const std::string& path, const std::string& attr) const {
        auto it = attrs.find(path);
        return it != attrs.end() && it->second.count(attr) > 0;
    }
};

