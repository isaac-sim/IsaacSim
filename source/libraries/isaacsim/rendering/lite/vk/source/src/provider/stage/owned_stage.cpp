// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene_sync.h"
#include "products.h"
#include "frame_layout.h"
#include "runtime_abi.h"
#include <ovr/extensions.h>

using namespace ovr::provider::stage;

extern "C" {


int be_register_schema_paths(const char* const* paths, size_t count) {
    std::vector<ovx_string_t> views;
    views.reserve(count);
    for (size_t i = 0; i < count; ++i) views.push_back(to_ovx_view(paths[i]));
    return ovstage_population_register_usd_schemas(views.data(), views.size()) == OVSTAGE_OK ? 0 : 1;
}

be_ctx* be_create(const char* name) {
    ovr::detail::WallProfile wall("provider-create", 0);
    be_ctx* be = new be_ctx();
    be->viewport_lights_enabled = true;

    ovstage_instance_desc_t desc{};
    desc.name = name;
    if (ovstage_create_instance(&desc, &be->stage) != OVSTAGE_OK || !be->stage) {
        const auto error = ovstage_get_last_error();
        set_be_err("ovstage_create_instance failed: " +
                   std::string(error.ptr ? error.ptr : "", error.length));
        delete be;
        return nullptr;
    }
    if (const std::string mismatch = released_runtime_mismatch(be->stage); !mismatch.empty()) {
        set_be_err("ovstage_create_instance: " + mismatch);
        // The loader that created the instance also destroys it, through
        // that runtime's own tables rather than this build's layout.
        ovstage_destroy_instance(be->stage);
        delete be;
        return nullptr;
    }
    wall.mark("owned-stage");
    ovgl_renderer_desc_t rd{};
    rd.gpu_device_id = 0;
    // The OVRTX bridge has no sample-count setting at construction. Let the
    // raster preset choose, while direct OVGL callers can request 1x or 4x.
    rd.samples_per_pixel = 0;
    rd.max_bounces = 1;
    rd.name = name ? name : "ovrtx_ovgl";
    if (ovgl_create_renderer(&rd, &be->renderer).status != 0 || !be->renderer) {
        set_be_err("ovgl_create_renderer failed");
        ovstage_destroy_instance(be->stage);
        delete be;
        return nullptr;
    }
    wall.mark("renderer");
    if (ovgl_attach_ovstage(be->renderer, be->stage).status != 0) {
        set_be_err("ovgl_attach_ovstage failed");
        ovgl_destroy_renderer(be->renderer);
        ovstage_destroy_instance(be->stage);
        delete be;
        return nullptr;
    }
    wall.mark("attach");
    return be;
}

struct ovgl_renderer* be_get_ovgl_renderer(be_ctx* be) {
    return be ? be->renderer : nullptr;
}

int be_destroy(be_ctx* be) {
    if (!be) return 0;
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
    if (be->fabric_changes && !be->fabric_changes->close()) return 1;
    be->fabric_changes.reset();
#endif
    if (!clear_mirror_write_slot(&be->direct_parent_paths, "destroy source parent path list")) return 1;
    if (!clear_mirror_write_slot(&be->native_world_paths, "destroy source world query")) return 1;
    if (!clear_mirror_write_slot(&be->world_subtree_paths, "destroy source world subtree query")) return 1;
    if (!clear_mirror_write_slot(&be->selected_world_paths, "destroy selected world query")) return 1;
    if (!clear_mirror_write_slot(&be->prototype_input_paths, "destroy prototype input query")) return 1;
    if (!clear_structure_probe(
            &be->local_structure_probe,
            "local structure probe query release"))
        return 1;
    // Release pinned match-all handles before their stages are destroyed.
    if (!clear_pull_query(&be->attached_pull_query,
                          "attached pull query release"))
        return 1;
    if (be->journal && !be->journal->reset()) return 1;
    if (!clear_pull_query(&be->local_pull_query,
                          "local pull query release"))
        return 1;
    if (be->renderer) {
        const ovgl_result_t result = ovgl_destroy_renderer(be->renderer);
        if (result.status != 0) {
            const ovx_string_t error = ovgl_get_last_error();
            set_be_err(std::string("ovgl_destroy_renderer: ") +
                       std::string(error.ptr ? error.ptr : "",
                                   error.ptr ? error.length : 0));
            return 1;
        }
        be->renderer = nullptr;
    }
    if (be->stage) ovstage_destroy_instance(be->stage);
    delete be;
    return 0;
}

int be_reset_stage(be_ctx* be) {
    if (!be || !be->stage) {
        set_be_err("reset_stage: null backend");
        return 1;
    }
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
    if (be->fabric_changes && !be->fabric_changes->close()) {
        set_be_err("reset_stage: native listener cleanup failed");
        return 1;
    }
    be->fabric_changes.reset();
#endif
    if (!clear_mirror_write_slot(&be->direct_parent_paths, "reset source parent path list")) return 1;
    if (!clear_mirror_write_slot(&be->native_world_paths, "reset source world query")) return 1;
    if (!clear_mirror_write_slot(&be->world_subtree_paths, "reset source world subtree query")) return 1;
    if (!clear_mirror_write_slot(&be->selected_world_paths, "reset selected world query")) return 1;
    if (!clear_mirror_write_slot(&be->prototype_input_paths, "reset prototype input query")) return 1;
    be->direct_bindings = {};
    be->large_scene_decided = false;
    be->world_consumers = {};
    be->world_snapshot = {};
    be->prototype_worlds = {};
    be->direct_edits.clear();
    be->transform_updates.reset();
    // The local-lane derivation cache describes the outgoing stage contents.
    be->local_products_valid = false;
    be->local_products.clear();
    be->local_product_keys.clear();
    be->sensor_history.clear();
    be->pending_sensor_history.clear();
    be->sensor_history_pending = false;
    be->local_structure_gen = 0;
    (void)clear_pull_query(&be->local_pull_query, "reset local pull query release");
    be->local_attribute_universe.clear();
    // Tombstone every tracked prim at a fresh ordinal. Bookkeeping is retained
    // unless every delete and release completes and the ordinal seals, so a
    // failed reset can be retried without losing the paths that still need
    // deletion.
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) {
        set_be_err("reset_stage: no path dictionary");
        return 1;
    }
    // Population-authored prims must be tombstoned too: fold them into the
    // tracked set first (lazy ingestion bookkeeping).
    if (!refresh_bookkeeping_if_dirty(be)) {
        set_be_err(std::string("reset_stage: ") + g_be_err);
        return 1;
    }
    ovstage_ordinal_t o = be->cur_ordinal;
    if (o == std::numeric_limits<ovstage_ordinal_t>::max()) {
        set_be_err("reset_stage: ordinal space exhausted");
        return 1;
    }
    // Keep using this ordinal until it is sealed. Whole-prim deletes are
    // idempotent at a given ordinal, so a partial failure can safely retry
    // instead of skipping past an open accumulating frame.
    // Bound each query while avoiding one whole-stage commit per prim. The
    // tracked strings remain stable until every batch and the final seal pass;
    // an early return retains the complete set for the existing ordinal retry.
    constexpr size_t kResetBatchSize = 256;
    auto next_prim = be->prims.cbegin();
    while (next_prim != be->prims.cend()) {
        const std::string& p = *next_prim; // Identify the first path on failure.
        ovx_string_t paths[kResetBatchSize];
        size_t count = 0;
        for (; next_prim != be->prims.cend() && count < kResetBatchSize; ++next_prim) {
            if (be->ext && !is_viewport_light_path(*next_prim)) continue;
            paths[count++] = to_ovx(*next_prim);
        }
        if (!count) continue;
        ovx_primpath_list_t plist = OVX_INVALID_PRIMPATH_LIST;
        const ovx_api_result_t path_result =
            path_dictionary_create_path_list_from_strings(dict, paths, count, &plist);
        if (path_result.status != OVX_API_SUCCESS || plist == OVX_INVALID_PRIMPATH_LIST) {
            if (plist != OVX_INVALID_PRIMPATH_LIST &&
                path_dictionary_release_path_list_reference(dict, plist).status !=
                    OVX_API_SUCCESS) {
                set_be_err("reset_stage: failed path-list cleanup for " + p);
                return 1;
            }
            set_be_err("reset_stage: create path list failed for " + p);
            return 1;
        }

        ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
        const ovstage_api_status_t query_status =
            ovstage_query_from_path_list(be->stage, plist, &qh);
        const ovx_api_result_t path_release =
            path_dictionary_release_path_list_reference(dict, plist);
        if (query_status != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
            if (qh != OVSTAGE_INVALID_QUERY_HANDLE &&
                !complete_enqueue(be, ovstage_release_query(be->stage, qh),
                                  "reset_stage failed-query cleanup")) {
                return 1;
            }
            if (path_release.status != OVX_API_SUCCESS) {
                set_be_err("reset_stage: path list release failed for " + p);
                return 1;
            }
            set_be_err("reset_stage: query failed for " + p);
            return 1;
        }
        if (path_release.status != OVX_API_SUCCESS) {
            (void)complete_enqueue(be, ovstage_release_query(be->stage, qh),
                                   "reset_stage query cleanup");
            set_be_err("reset_stage: path list release failed for " + p);
            return 1;
        }

        const bool delete_ok = complete_enqueue(
            be, ovstage_delete_attributes(be->stage, qh, nullptr, 0, o),
            "reset_stage delete " + p);
        const bool query_release_ok = complete_enqueue(
            be, ovstage_release_query(be->stage, qh),
            "reset_stage query release " + p);
        if (!delete_ok || !query_release_ok) {
            return 1;
        }
    }
    be->viewport_lights_dirty = true;
    be->viewport_lights_clear_existing = false;
    bool ordinal_sealed = false;
    if (!seal_ordinal(be, o, &ordinal_sealed, false)) {
        // A successful floor advance followed by an op-handle release failure
        // still closes the ordinal; preserve that fact while retaining the
        // prim bookkeeping so a later reset can retry at the next ordinal.
        if (ordinal_sealed) be->cur_ordinal = o + 1;
        return 1;
    }
    be->cur_ordinal = o + 1;
    be->prims.clear();
    be->attrs.clear();
    be->local_write_ordinals.clear();
    be->have_frame = false;
    be->frame.reset();
    be->attached_products.clear();
    // The mirror no longer matches any retained attached pull; the next
    // attached step must take the full pull + mirror path. (Attach and detach
    // both route through this reset.)

    be->direct_transforms_valid = false;
    be->direct_mirror_stale = false;
    be->direct_bypass_active = false;
    be->direct_layouts.clear();
    be->direct_layout_pool.clear();
    be->attached_pull.reset();
    be->attached_meters_per_unit.reset();
    be->published_discovery.clear();
    be->mirror_cols.clear();
    if (be->snapshots.empty()) be->snapshot_names.clear();
    be->attached_pull_valid = false;
    be->attached_pull_ordinal = 0;
    be->owned_transforms = {};
    be->owned_after = 0;
    be->owned_notified = false;
    be->input_window_declared = false;
    be->declared_input_start = 0;
    be->declared_input_ordinal = 0;
    be->attached_render_ordinal = 0;
    be->attached_snapshot_revision = 0;
    (void)clear_pull_query(&be->attached_pull_query, "reset attached pull query release");
    if (be->journal) (void)be->journal->reset();
    be->attached_registry_attributes = 0;
    be->attached_attribute_universe.clear();
    be->attached_snapshot_ordinal = 0;
    be->attached_snapshot_pending = false;
    // USD-source reset (finding 43): the store rows are tombstoned above, but
    // the population engine still retains the opened USD + its mirrored-path
    // set. Clear both so add-reference / apply-time after a reset behave like
    // a fresh renderer instead of resurrecting the old scene.
    if (be->populated) {
        std::string perr;
        if (!pop_complete(be, ovstage_population_reset_usd(be->stage),
                          "reset_stage population reset", &perr)) {
            set_be_err(perr);
            return 1;
        }
        const bool applied = pop_complete(
            be, ovstage_population_apply_usd_changes(be->stage, be->cur_ordinal),
            "reset_stage population apply", &perr);
        if (!applied) {
            set_be_err(perr);
            return 1;
        }
        // Population writes into the caller-owned accumulating
        // ordinal; it does not seal or advance the floor.
        be->stage_dirty = true;
        if (!refresh_bookkeeping_if_dirty(be)) {
            set_be_err(std::string("reset_stage population apply: ") + g_be_err);
            return 1;
        }
        be->populated = false;
    }
    // Attach/detach and legacy scene reset share this success boundary. A failed
    // reset retains its material session so the operation remains retryable.
    ovr_release_material_session(be->renderer);
    // The private stage handle survives reset. Rebind it to end renderer
    // correspondence and capture fits even when the next source has identical
    // mesh paths, vertex bytes and instance layouts.
    if (ovgl_attach_ovstage(be->renderer, be->stage).status != 0) {
        set_be_err("reset_stage: renderer reattachment failed");
        return 1;
    }
    return 0;
}

int be_reset_sensor_history(be_ctx* be) {
    if (!be) return 1;
    be->sensor_history.clear();
    be->pending_sensor_history.clear();
    be->sensor_history_pending = false;
    return 0;
}

void be_commit_sensor_history(be_ctx* be) {
    if (!be || !be->sensor_history_pending) return;
    be->sensor_history = std::move(be->pending_sensor_history);
    be->pending_sensor_history.clear();
    be->sensor_history_pending = false;
}

void be_discard_sensor_history(be_ctx* be) {
    if (!be) return;
    be->pending_sensor_history.clear();
    be->sensor_history_pending = false;
}

int be_prim_has_attr(be_ctx* be, const char* path, const char* attr) {
    if (!be || !path || !attr) return 0;
    if (!refresh_bookkeeping_if_dirty(be)) return 0;
    return be->has_attr(path, attr) ? 1 : 0;
}

int be_prim_exists(be_ctx* be, const char* path) {
    if (!be || !path) return 0;
    if (!refresh_bookkeeping_if_dirty(be)) return 0;
    return be->prims.count(path) ? 1 : 0;
}

int be_set_prim_type(be_ctx* be, const char* path, const char* type) {
    if (!be || !path || !type) return 1;
    if (is_viewport_light_path(path)) {
        set_be_err("viewport light paths are owned by the OpenGL provider"); return 1;
    }
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) { set_be_err("no path dictionary"); return 1; }
    const std::string type_str(type);
    ovx_string_t ts = to_ovx(type_str);
    ovx_token_t tok = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dict, &ts, 1, &tok).status
            != OVX_API_SUCCESS || tok == OVX_INVALID_TOKEN) {
        set_be_err("intern prim type");
        return 1;
    }
    // usd-prim-type is a fixed (flat) interned uint64 token, one per prim.
    if (!write_bytes(be, be->cur_ordinal, path, "usd-prim-type", &tok,
                     sizeof(tok), /*ragged=*/false, OVSTAGE_SEMANTIC_NONE,
                     /*whole_tokens=*/true))
        return 1;
    be->note(path);
    return 0;
}

int be_write_array(be_ctx* be, const char* path, const char* attr,
                   const uint8_t* bytes, size_t nbytes) {
    if (!be || !path || !attr) return 1;
    if (is_viewport_light_path(path)) {
        set_be_err("viewport light paths are owned by the OpenGL provider"); return 1;
    }
    if (!write_bytes(be, be->cur_ordinal, path, attr, bytes, nbytes,
                     /*ragged=*/true, OVSTAGE_SEMANTIC_NONE))
        return 1;
    be->note(path, attr);
    return 0;
}

int be_write_typed(be_ctx* be, const char* path, const char* attr,
                   const uint8_t* bytes, size_t nbytes,
                   uint8_t dtype_code, uint8_t dtype_bits, uint16_t dtype_lanes,
                   int is_array, int be_semantic) {
    if (!be || !path || !attr) return 1;
    if (is_viewport_light_path(path)) {
        set_be_err("viewport light paths are owned by the OpenGL provider"); return 1;
    }
    DLDataType dt{};
    dt.code = dtype_code;
    dt.bits = dtype_bits;
    dt.lanes = dtype_lanes;
    // mirror_write_column carries exactly the type/shape discipline the
    // engine's typed columns accept (proven by the attach-mirror lane); reuse
    // it so official writes land on population-authored columns.
    if (!mirror_write_column(be, be->cur_ordinal, path, attr, bytes, nbytes, dt,
                             ovstage_sem_of(be_semantic), is_array != 0))
        return 1;
    be->note(path, attr);
    return 0;
}

int be_set_local_xform(be_ctx* be, const char* path, const double m16[16]) {
    if (!be || !path || !m16) return 1;
    if (is_viewport_light_path(path)) {
        set_be_err("viewport light paths are owned by the OpenGL provider"); return 1;
    }
    if (!mirror_write_local_transform(
            be, be->cur_ordinal, path,
            reinterpret_cast<const uint8_t*>(m16), 16 * sizeof(double)))
        return 1;
    be->local_write_ordinals[path] = be->cur_ordinal;
    return 0;
}

int be_write_bool(be_ctx* be, const char* path, const char* attr, int value) {
    if (!be || !path || !attr) return 1;
    if (is_viewport_light_path(path)) {
        set_be_err("viewport light paths are owned by the OpenGL provider"); return 1;
    }
    uint8_t v = value ? 1 : 0;
    if (!write_bytes(be, be->cur_ordinal, path, attr, &v, 1,
                     /*ragged=*/false, OVSTAGE_SEMANTIC_NONE))
        return 1;

    // Keep the upstream library byte-identical while compensating for its
    // current reset-only dirty-window gap at this consumer boundary.
    if (std::strcmp(attr, kResetXformStackAttribute) == 0 &&
        be->local_write_ordinals[path] != be->cur_ordinal) {
        std::vector<uint8_t> local;
        DLDataType dtype{};
        bool is_array = false;
        ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
        if (read_attr_host(be, be->cur_ordinal, path, kLocalMatrixAttribute, local,
                           &dtype, &is_array, &semantic)) {
            if (!mirror_write_local_transform(
                    be, be->cur_ordinal, path, local.data(), local.size())) {
                set_be_err("omni:resetXformStack: failed to restamp omni:xform");
                return 1;
            }
            be->local_write_ordinals[path] = be->cur_ordinal;
        }
    }
    be->note(path, attr);
    return 0;
}

int be_read_array(be_ctx* be, const char* path, const char* attr,
                  uint8_t* out, size_t* inout_nbytes) {
    if (!be || !path || !attr || !inout_nbytes) return 1;
    // Seal pending writes so freshly-authored values are readable, then POINT
    // read. Advance the ordinal by one so later writes stay above the floor.
    ovstage_ordinal_t rord = be->cur_ordinal;
    if (!seal_ordinal(be, rord)) return 1;
    be->cur_ordinal = rord + 1;

    std::vector<uint8_t> bytes;
    if (!read_attr_host(be, rord, path, attr, bytes)) {
        *inout_nbytes = 0;
        return 1;
    }
    size_t cap = *inout_nbytes;
    *inout_nbytes = bytes.size();
    if (out && cap > 0 && !bytes.empty())
        std::memcpy(out, bytes.data(), std::min(cap, bytes.size()));
    return 0;
}

int be_attr_type(be_ctx* be, const char* path, const char* attr,
                 uint8_t* out_dtype_code, uint8_t* out_dtype_bits,
                 uint16_t* out_dtype_lanes, int* out_is_array, int* out_semantic) {
    if (!be || !path || !attr) return 1;
    // Same seal-on-read discipline as be_read_array: pending writes become
    // visible, and the accumulating ordinal advances past the new floor.
    ovstage_ordinal_t rord = be->cur_ordinal;
    if (!seal_ordinal(be, rord)) return 1;
    be->cur_ordinal = rord + 1;

    std::vector<uint8_t> bytes;
    DLDataType dtype{};
    bool is_array = false;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    if (!read_attr_host(be, rord, path, attr, bytes, &dtype, &is_array, &semantic))
        return 1;
    if (out_dtype_code) *out_dtype_code = dtype.code;
    if (out_dtype_bits) *out_dtype_bits = dtype.bits;
    if (out_dtype_lanes) *out_dtype_lanes = dtype.lanes;
    if (out_is_array) *out_is_array = is_array ? 1 : 0;
    if (out_semantic) *out_semantic = be_sem_of(semantic);
    return 0;
}

int be_set_camera(be_ctx* be, const double eye[3], const double target[3],
                  const double up[3], double fov_y_rad, int width, int height) {
    if (!be || !eye || !target || !up) return 1;
    ovgl_camera_t cam{};
    for (int i = 0; i < 3; ++i) { cam.eye[i] = eye[i]; cam.target[i] = target[i]; cam.up[i] = up[i]; }
    cam.fov_y_rad = fov_y_rad;
    cam.image_width = width;
    cam.image_height = height;
    if (ovgl_set_camera(be->renderer, &cam).status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        set_be_err(std::string("ovgl_set_camera: ") +
                   std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0));
        return 1;
    }
    be->width = width;
    be->height = height;
    be->cam_valid = true;
    be->last_cam = cam;
    return 0;
}

int be_set_ao_settings(be_ctx* be, int enabled, float radius, float bias,
                       float intensity, float strength) {
    if (!be || !be->renderer) return 1;
    if (ovgl_set_ao_settings(be->renderer, enabled, radius, bias,
                             intensity, strength).status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        set_be_err(std::string("ovgl_set_ao_settings: ") +
                   std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0));
        return 1;
    }
    return 0;
}

int be_get_ao_settings(be_ctx* be, int* enabled, float* radius, float* bias,
                       float* intensity, float* strength) {
    if (!be || !be->renderer) return 1;
    if (ovgl_get_ao_settings(be->renderer, enabled, radius, bias,
                             intensity, strength).status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        set_be_err(std::string("ovgl_get_ao_settings: ") +
                   std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0));
        return 1;
    }
    return 0;
}

int be_set_point_cloud(be_ctx* be, int32_t slot, const void* data,
                       uint32_t count, uint32_t stride, uint32_t position_offset,
                       int32_t intensity_offset, const double xform[16],
                       float point_size, float intensity_min, float intensity_max) {
    if (!be || !be->renderer) return 1;
    ovgl_point_cloud_t cloud{};
    cloud.data = data;
    cloud.count = count;
    cloud.stride = stride;
    cloud.position_offset = position_offset;
    cloud.intensity_offset = intensity_offset;
    // An all-zero xform means IDENTITY to ovgl, which is exactly what a
    // zero-initialised struct already carries -- so a caller passing NULL is
    // saying "the records are already in world space" rather than leaving the
    // transform undefined.
    if (xform) {
        for (int i = 0; i < 16; ++i) cloud.xform[i] = xform[i];
    }
    cloud.point_size = point_size;
    cloud.intensity_min = intensity_min;
    cloud.intensity_max = intensity_max;
    if (ovgl_set_point_cloud(be->renderer, slot, &cloud).status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        set_be_err(std::string("ovgl_set_point_cloud: ") +
                   std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0));
        return 1;
    }
    return 0;
}

int be_set_point_cloud_visible(be_ctx* be, int32_t slot, int visible) {
    if (!be || !be->renderer) return 1;
    if (ovgl_set_point_cloud_visible(be->renderer, slot, visible).status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        set_be_err(std::string("ovgl_set_point_cloud_visible: ") +
                   std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0));
        return 1;
    }
    return 0;
}

int be_clear_point_clouds(be_ctx* be) {
    if (!be || !be->renderer) return 1;
    if (ovgl_clear_point_clouds(be->renderer).status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        set_be_err(std::string("ovgl_clear_point_clouds: ") +
                   std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0));
        return 1;
    }
    return 0;
}

int be_step(be_ctx* be, char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) { std::snprintf(err, errlen, "%s", m.c_str()); }
        return 1;
    };
    if (!be) return 1;
    if (!be->cam_valid) return fail("no camera set (call the camera extension first)");
    if (be->width <= 0 || be->height <= 0) return fail("invalid render resolution");

    ovstage_ordinal_t o = be->cur_ordinal;
    if (!seal_ordinal(be, o)) return fail("seal(local) failed");

    if (!compute_hierarchy(be, o, o + 1, "compute hierarchy"))
        return fail(g_be_err);
    if (!seal_ordinal(be, o + 1)) return fail("seal(world) failed");

    size_t frame_bytes = 0;
    if (!checked_image_byte_size(be->width, be->height, 4, &frame_bytes))
        return fail("render resolution exceeds the 128 MiB host-frame limit");
    be->have_frame = false;
    auto* frame = be->frame.beginWrite(frame_bytes);
    if (!frame)
        return fail("allocating the host render frame failed");
    if (!publish_selection(be)) return fail(g_be_err);
    ovgl_result_t rr = ovr_render_frame(be->renderer, o + 1, frame,
                                         be->width, be->height);
    if (rr.status != 0) {
        ovx_string_t e = ovgl_get_last_error();
        return fail(std::string("ovgl_render_frame: ") +
                    std::string(e.ptr ? e.ptr : "", e.ptr ? e.length : 0));
    }
    be->cur_ordinal = o + 2;
    be->have_frame = true;
    // kit-ovlibs divergence (shading round 1): see force_opaque_alpha above.
    force_opaque_alpha(*frame);
    return 0;
}

int be_map_output(be_ctx* be, const uint8_t** out_rgba, int* width, int* height) {
    if (!be || !be->have_frame) return 1;
    if (out_rgba) *out_rgba = be->frame.data();
    if (width) *width = be->width;
    if (height) *height = be->height;
    return 0;
}

int be_acquire_output(be_ctx* be, void** out_owner,
                      const uint8_t** out_rgba, size_t* out_nbytes,
                      int* width, int* height) {
    if (out_owner) *out_owner = nullptr;
    if (!be || !be->have_frame || !out_owner) return 1;
    using Snapshot = ovrtx_ovgl_detail::FrameStorage::Snapshot;
    Snapshot snapshot = be->frame.snapshot();
    if (!snapshot || !snapshot->data()) return 1;
    auto* owner = new (std::nothrow) Snapshot(std::move(snapshot));
    if (!owner) return 1;
    *out_owner = owner;
    if (out_rgba) *out_rgba = (*owner)->data();
    if (out_nbytes) *out_nbytes = (*owner)->size();
    if (width) *width = be->width;
    if (height) *height = be->height;
    return 0;
}

void be_release_frame(void* owner) {
    using Snapshot = ovrtx_ovgl_detail::FrameStorage::Snapshot;
    delete static_cast<Snapshot*>(owner);
}

const char* be_last_error(void) { return g_be_err.c_str(); }

/* gl_core leveled sink (src/ovgl/gl_core/gl_log.h — not on this TU's include
 * path; the plain-C prototypes are declared here verbatim). */
extern "C" void gl_log_set_threshold(int threshold);
extern "C" void gl_log_set_hook(void (*fn)(void*, int, const char*, const char*),
                                void* user);

int be_set_log_level(const char* level) {
    if (!level || !level[0]) {
        set_be_err("empty log level");
        return 1;
    }
    const std::string l(level);
    int threshold;
    if (l == "verbose" || l == "debug") threshold = 0;      /* GL_LOG_VERBOSE */
    else if (l == "info") threshold = 1;                    /* GL_LOG_INFO */
    else if (l == "warn" || l == "warning") threshold = 2;  /* GL_LOG_WARN */
    else if (l == "error") threshold = 3;                   /* GL_LOG_ERROR */
    else if (l == "fatal") threshold = 4;                   /* GL_LOG_FATAL */
    else {
        set_be_err("unknown log level '" + l + "'");
        return 1;
    }
    gl_log_set_threshold(threshold);
    return 0;
}

int be_set_log_forwarder(be_log_forward_fn fn, void* user) {
    gl_log_set_hook(fn, user);
    return 0;
}

// ── attach lane (ovrtx 0.4) ──────────────────────────────────────────────────

int be_attach_external_stage(be_ctx* be, void* external_instance,
                             char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be) return 1;
    if (be->ext) return fail("an ovstage is already attached");
    ovstage_instance_t* ext = static_cast<ovstage_instance_t*>(external_instance);
    if (!ext || !ext->data_plane.vtable || !ext->data_plane.context)
        return fail("attached instance is not a {vtable, context} ovstage bundle");
    // Identify the runtime before the first call through its vtable. Only the
    // data_plane {vtable, context} pair, within an older instance's 16 bytes,
    // has been read so far.
    if (const std::string mismatch = released_runtime_mismatch(ext); !mismatch.empty()) return fail(mismatch);

    // Vtable-version guard: this renderer is compiled against the canonical
    // OVStage headers. A skewed instance must fail loudly at attach, never
    // dispatch slots using a different layout.
    uint32_t maj = 0, min = 0, pat = 0;
    ovstage_get_version(ext, &maj, &min, &pat);
    if (maj != OVSTAGE_VERSION_MAJOR || min != OVSTAGE_VERSION_MINOR) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "attached ovstage reports ABI %u.%u.%u; this renderer requires the "
                      "official %u.%u vtable", maj, min, pat,
                      OVSTAGE_VERSION_MAJOR, OVSTAGE_VERSION_MINOR);
        return fail(buf);
    }

    // Drop any legacy-authored scene: while attached the renderer renders the
    // scene held by the attached ovstage instead of one it built itself.
    if (be_reset_stage(be) != 0)
        return fail(std::string("attach: mirror reset failed: ") + g_be_err);
    be->mirror_pulled.clear();
    be->mirror_cols.clear();
    be->attached_products.clear();
    be->ext = ext;
    return 0;
}

int be_detach_external_stage(be_ctx* be) {
    if (!be) return 1;
    if (!be->ext) {
        set_be_err("no ovstage is attached");
        return 1;
    }
    // Release against the still-live stage, before be->ext is dropped below.
    if (!clear_pull_query(&be->attached_pull_query,
                          "attached pull query release"))
        return 1;
    if (be->journal && !be->journal->reset()) return 1;
    // Keep the attachment on failure so reset/restoration remain retryable.
    // A failed reset can already have deleted a prefix. A subsequent step must
    // repopulate the mirror instead of trusting its formerly resident state.
    be->attached_pull_valid = false;
    be->attached_native_instances_valid = false;
    if (be_reset_stage(be) != 0) return 1;
    be->ext = nullptr;
    be->attached_products.clear();
    be->mirror_pulled.clear();
    be->mirror_cols.clear();
    return 0;
}

int be_has_external_stage(be_ctx* be) { return (be && be->ext) ? 1 : 0; }

int be_external_write_floor(be_ctx* be, int64_t* out_floor) {
    if (!be || !be->ext || !out_floor) return 1;
    // Token 0 without a string names the global floor.
    ovr::source::TokenOrString global{};
    global.token = {};
    global.string = ovx_string_t{nullptr, 0};
    ovstage_ordinal_query_handle_t oh{};
    ovstage_enqueue_result_t oe = ovstage_get_attribute_write_floor(be->ext, global, &oh);
    if (oe.status != OVSTAGE_OK) {
        set_be_err("attached stage: get_attribute_write_floor failed");
        return 1;
    }
    ovstage_ordinal_t floor_ord = 0;
    const ovstage_api_status_t fe =
        ovstage_fetch_ordinal(be->ext, oh, OVSTAGE_TIMEOUT_INFINITE, &floor_ord);
    const bool released =
        inst_complete(be->ext, ovstage_release_ordinal_query(be->ext, oh),
                      "attached write-floor query release");
    if (!inst_complete(be->ext, oe, "attached write-floor query") || fe != OVSTAGE_OK ||
        !released) {
        set_be_err("attached stage: fetch_ordinal(write floor) failed");
        return 1;
    }
    *out_floor = floor_ord;
    return 0;
}

int be_declare_transforms(be_ctx* be, uint64_t after, uint64_t ordinal,
                          const uint64_t* paths, size_t count) {
    if (!be) return 1;
    be->owned_transforms = {};
    be->owned_after = 0;
    be->owned_notified = false;
    if (!be->ext || !after || ordinal <= after || (!paths && count)) return 1;
    // A declaration never establishes a baseline or overrides an earlier
    // undeclared notification. Lack of a baseline is a normal full-read case.
    if (!be->attached_pull_valid || be->attached_pull_ordinal != after ||
        be->attached_snapshot_pending) return 0;
    ovr::source::TransformWindow value;
    value.ordinal = ordinal;
    if (count) value.paths.assign(paths, paths + count);
    be->owned_transforms = std::move(value);
    be->owned_after = after;
    return 0;
}

int be_declare_input_window_flags(be_ctx* be, uint64_t input_start, uint64_t ordinal, uint32_t flags) {
    if (!be) return 1;
    be->input_window_declared = false;
    be->declared_input_start = 0;
    be->declared_input_ordinal = 0;
    be->declared_input_flags = 0;
    if (!be->ext || !input_start || input_start > ordinal || (flags & ~OVR_INPUT_WINDOW_POSE_ONLY)) return 1;
    be->input_window_declared = true;
    be->declared_input_start = input_start;
    be->declared_input_ordinal = ordinal;
    be->declared_input_flags = flags;
    return 0;
}

int be_declare_input_window(be_ctx* be, uint64_t input_start, uint64_t ordinal) {
    return be_declare_input_window_flags(be, input_start, ordinal, 0);
}

int be_set_stage_notifications(be_ctx* be, uint32_t contract) {
    if (!be || contract > 2) return 1;
    be->stage_notifications = contract;
    return 0;
}

int be_get_stage_notifications(be_ctx* be, uint32_t* contract) {
    if (!be || !contract) return 1;
    *contract = be->stage_notifications;
    return 0;
}

int be_update_external_stage(be_ctx* be, int64_t ordinal,
                             char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be) return fail("update attached stage: null backend");
    if (!be->ext) return fail("update attached stage: no ovstage is attached");

    // Conservatively re-anchor on the standard update notification: it can
    // follow population, whose complete changes are not guaranteed to appear
    // in an ordinary attribute range read. The call itself does NOT prove a
    // structural mutation; applications may issue it before every step. This
    // full-read cost remains an integration limitation until we can distinguish
    // those cases through reliable public change coverage. Retain the previous
    // snapshot for a value diff at or beyond the notified ordinal.
    // Ordinals are signed and zero is valid, so a pending notification is
    // tracked apart from its ordinal. owned_after is nonzero only while a
    // transform declaration is held (be_declare_transforms rejects zero).
    const ovstage_ordinal_t notified = ordinal;
    const bool owned = be->attached_pull_valid && be->owned_after != 0 &&
        be->owned_after == static_cast<uint64_t>(be->attached_pull_ordinal) &&
        be->owned_transforms.ordinal == static_cast<uint64_t>(notified);
    if (!be->attached_snapshot_pending || notified > be->attached_snapshot_ordinal)
        be->attached_snapshot_ordinal = notified;
    be->attached_snapshot_pending = true;
    be->owned_notified = owned;
    if (owned) return 0; // Contract excludes membership/topology changes.
    be->owned_transforms = {};
    be->owned_after = 0;
    // Public query membership is fixed at creation. Population/schema
    // synchronization drops discovery before the next complete snapshot.
    if (!clear_pull_query(&be->attached_pull_query,
                          "update attached pull query release"))
        return fail(g_be_err);
    return 0;
}

 // extern C++  // namespace


} // extern C
