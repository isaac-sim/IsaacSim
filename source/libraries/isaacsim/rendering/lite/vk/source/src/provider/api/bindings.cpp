// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

using namespace ovr::provider::api;

extern "C" {

ovrtx_result_t ovrtx_map_attribute(ovrtx_renderer_t* instance,
                                   const ovrtx_binding_desc_or_handle_t* b,
                                   ovrtx_mapping_desc_t d,
                                   ovrtx_attribute_mapping_t* out) {
    if (out) { out->map_handle = {}; std::memset(&out->dl, 0, sizeof(out->dl)); }
    return guard_c_api("ovrtx_map_attribute", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_map_attribute",
        "Attribute mapping should now be performed on an ovstage instance via "
        "ovstage_map_attribute and ovstage_fetch_map_next; first obtain a query handle with "
        "ovstage_query or ovstage_query_from_path_list.");
    if (!instance || !instance->be || !b || !out) {
        set_err("ovrtx_map_attribute: null argument");
        return {OVRTX_API_ERROR};
    }
    if (attached_reject(instance, "ovrtx_map_attribute")) return {OVRTX_API_ERROR};
    ovrtx_binding_desc_t resolved_desc;
    std::vector<ovx_string_t> resolved_paths_storage;
    const ovrtx_binding_desc_t* bdp = resolve_binding_desc(
        instance, b, "ovrtx_map_attribute", &resolved_desc, &resolved_paths_storage);
    if (!bdp) return {OVRTX_API_ERROR};
    const ovrtx_binding_desc_t& bd = *bdp;
    if (bd.prims_list_handle != OVX_INVALID_PRIMPATH_LIST) {
        set_err("ovrtx_map_attribute: persistent prim-list handles are not supported by the ovgl backend");
        return {OVRTX_API_ERROR};
    }
    if (!ovr::source::namesString(bd.attribute_name)) {
        set_err("ovrtx_map_attribute: token attribute names are not supported by the ovgl backend");
        return {OVRTX_API_ERROR};
    }
    if ((bd.flags & ~OVRTX_BINDING_FLAG_OPTIMIZE) != 0) {
        set_err("ovrtx_map_attribute: invalid binding flags");
        return {OVRTX_API_ERROR};
    }
    // CPU mappings only (device_type carries DLDevice codes).
    if (d.device_type == kDLCUDA || d.device_type == kDLCUDAManaged) {
        set_err("ovrtx_map_attribute: CUDA synchronization is not supported by the ovgl backend");
        return {OVRTX_API_ERROR};
    }
    if (d.device_type != 0 && d.device_type != kDLCPU) {
        set_err("ovrtx_map_attribute: invalid map device type");
        return {OVRTX_API_ERROR};
    }
    if (!validate_string_repr(bd.attribute_name.string, "ovrtx_map_attribute",
                              "attribute name", false, true)) {
        return {OVRTX_API_ERROR};
    }
    const std::string in_attr = sv(bd.attribute_name.string);
    if (const char* private_attr = find_private_structural_attribute(in_attr)) {
        set_private_structural_attribute_error("ovrtx_map_attribute", private_attr);
        return {OVRTX_API_ERROR};
    }
    if (bd.attribute_type.is_array) {
        // Official note: variable-length array attributes cannot be mapped —
        // each prim may hold a different element count.
        set_err("ovrtx_map_attribute: array attributes cannot be mapped (use ovrtx_write_attribute)");
        return {OVRTX_API_ERROR};
    }
    const ovrtx_attribute_semantic_t sem = bd.attribute_type.semantic;
    if (sem == OVRTX_SEMANTIC_TOKEN_STRING || sem == OVRTX_SEMANTIC_PATH_STRING) {
        set_err("ovrtx_map_attribute: string attributes cannot be mapped (use ovrtx_write_attribute)");
        return {OVRTX_API_ERROR};
    }
    if (sem != OVRTX_SEMANTIC_NONE && sem != OVRTX_SEMANTIC_XFORM_MAT4x4) {
        set_err("ovrtx_map_attribute: attribute semantic is not supported by the ovgl backend");
        return {OVRTX_API_ERROR};
    }
    if (bd.prim_mode != OVRTX_BINDING_PRIM_MODE_EXISTING_ONLY &&
        bd.prim_mode != OVRTX_BINDING_PRIM_MODE_MUST_EXIST &&
        bd.prim_mode != OVRTX_BINDING_PRIM_MODE_CREATE_NEW) {
        set_err("ovrtx_map_attribute: invalid binding prim mode");
        return {OVRTX_API_ERROR};
    }
    if (!bd.prim_list.prim_paths || bd.prim_list.num_paths < 1) {
        set_err("ovrtx_map_attribute: empty prim list");
        return {OVRTX_API_ERROR};
    }
    if (bd.prim_list.num_paths > kMaxPortablePrimCount) {
        set_err("ovrtx_map_attribute: prim list exceeds the portable backend limit");
        return {OVRTX_API_ERROR};
    }
    std::vector<std::string> paths;
    paths.reserve(bd.prim_list.num_paths);
    for (size_t i = 0; i < bd.prim_list.num_paths; ++i) {
        if (!validate_string_repr(bd.prim_list.prim_paths[i], "ovrtx_map_attribute",
                                  "prim path", false, true)) {
            return {OVRTX_API_ERROR};
        }
        paths.push_back(sv(bd.prim_list.prim_paths[i]));
    }
    // Effective element layout: XFORM_MAT4x4 maps as double[16] rows.
    DLDataType effective_dtype = bd.attribute_type.dtype;
    if (sem == OVRTX_SEMANTIC_XFORM_MAT4x4) {
        effective_dtype.code = kDLFloat;
        effective_dtype.bits = 64;
        effective_dtype.lanes = 16;
    }
    size_t elem_bytes = 0;
    if (!dtype_element_bytes(effective_dtype, &elem_bytes)) {
        set_err("ovrtx_map_attribute: invalid binding dtype");
        return {OVRTX_API_ERROR};
    }
    const std::string be_attr = translate_attr(in_attr);
    // MUST_EXIST validation is DEFERRED to unmap execution (official shape:
    // "Map succeeds (deferred validation), but unmap should fail" — upstream
    // test_map_attribute_must_exist_failure); the commit write's MUST_EXIST
    // preflight raises "path or attribute not found in stage" then.

    auto mapping = std::make_unique<AttrMapping>();
    mapping->desc.paths = paths;
    mapping->desc.attr = in_attr;
    mapping->desc.type = bd.attribute_type;
    mapping->desc.prim_mode = bd.prim_mode;
    mapping->desc.flags = bd.flags;
    if (paths.size() > std::numeric_limits<size_t>::max() / elem_bytes) {
        set_err("ovrtx_map_attribute: mapping size overflows host storage");
        return {OVRTX_API_ERROR};
    }
    mapping->buffer.assign(paths.size() * elem_bytes, 0);
    // Prefill each row with the committed value so a partial in-place edit
    // (the documented map-write pattern) commits the untouched remainder
    // unchanged rather than zeros.
    for (size_t i = 0; i < paths.size(); ++i) {
        std::vector<uint8_t> current(elem_bytes);
        size_t n = current.size();
        if (be_read_array(instance->be, paths[i].c_str(), be_attr.c_str(),
                          current.data(), &n) == 0 && n == elem_bytes) {
            std::memcpy(mapping->buffer.data() + i * elem_bytes, current.data(), elem_bytes);
        }
    }
    mapping->shape1 = static_cast<int64_t>(paths.size());
    mapping->dl.data = mapping->buffer.data();
    mapping->dl.device.device_type = kDLCPU;
    mapping->dl.device.device_id = 0;
    mapping->dl.ndim = 1;
    mapping->dl.dtype = effective_dtype;
    mapping->dl.shape = &mapping->shape1;
    mapping->dl.strides = nullptr;
    mapping->dl.byte_offset = 0;

    const ovrtx_map_handle_t mh{instance->next_attr_map_handle++};
    out->map_handle = mh;
    out->dl = mapping->dl;
    instance->attr_maps[mh] = std::move(mapping);
    return ovrtx_result_t{OVRTX_API_SUCCESS};
    });
}

ovrtx_enqueue_result_t ovrtx_unmap_attribute(ovrtx_renderer_t* instance,
                                             ovrtx_map_handle_t h, ovrtx_cuda_sync_t s) {
    return guard_c_api("ovrtx_unmap_attribute",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_unmap_attribute",
        "Unmap committed attribute writes on an ovstage instance via ovstage_unmap_attribute "
        "or ovstage_unmap_group.");
    if (!instance) {
        set_err("ovrtx_unmap_attribute: null renderer");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_unmap_attribute"))
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (s.stream != 0 || s.wait_event != 0) {
        set_err("ovrtx_unmap_attribute: CUDA synchronization is not supported by the ovgl backend");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    auto it = instance->attr_maps.find(h);
    if (it == instance->attr_maps.end()) {
        set_err("ovrtx_unmap_attribute: invalid map handle");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    AttrMapping* mapping = it->second.get();
    // Commit through the ordinary write path (one packed tensor of shape
    // [prim_count]); the mapping survives a failed commit so the caller can
    // observe the error and retry.
    std::vector<ovx_string_t> path_views;
    path_views.reserve(mapping->desc.paths.size());
    for (const std::string& p : mapping->desc.paths) path_views.push_back(ovx_of(p));
    ovrtx_binding_desc_or_handle_t commit{};
    commit.binding_handle = {};
    commit.binding_desc.prim_list.prim_paths = path_views.data();
    commit.binding_desc.prim_list.num_paths = path_views.size();
    commit.binding_desc.prims_list_handle = {};
    commit.binding_desc.attribute_name.token = {};
    commit.binding_desc.attribute_name.string = ovx_of(mapping->desc.attr);
    commit.binding_desc.attribute_type = mapping->desc.type;
    commit.binding_desc.prim_mode = mapping->desc.prim_mode;
    commit.binding_desc.flags = mapping->desc.flags;
    ovrtx_input_buffer_t data{};
    data.tensors = &mapping->dl;
    data.tensor_count = 1;
    const ovrtx_enqueue_result_t written =
        ovrtx_write_attribute(instance, &commit, &data, OVRTX_DATA_ACCESS_SYNC);
    if (written.status != OVRTX_API_SUCCESS) {
        // The official engine detects an array-attribute mapping at DEFERRED
        // UNMAP execution (mapAttributeImpl is synchronous) and reports the
        // "operation is non-array" shape (upstream NVBug 5953284 pin). Match
        // that shape when the commit failed because the backing column is an
        // array while the mapping was scalar.
        const std::string commit_error = sv(ovrtx_get_last_error());
        const std::string be_attr = translate_attr(mapping->desc.attr);
        uint8_t code = 0, bits = 0;
        uint16_t lanes = 0;
        int store_is_array = 0, store_semantic = BE_SEM_NONE;
        bool array_mismatch = false;
        for (const std::string& p : mapping->desc.paths) {
            if (be_attr_type(instance->be, p.c_str(), be_attr.c_str(), &code, &bits,
                             &lanes, &store_is_array, &store_semantic) == 0) {
                array_mismatch = store_is_array != 0;
                break;
            }
        }
        if (array_mismatch) {
            set_err("ovrtx_unmap_attribute: the mapped attribute '" +
                    mapping->desc.attr + "' is an array attribute; the mapping "
                    "operation is non-array (use ovrtx_write_attribute for array "
                    "attributes)");
        } else {
            set_err(commit_error);
        }
        return written;
    }
    instance->attr_maps.erase(it);
    return written;
    });
}

ovrtx_enqueue_result_t ovrtx_create_attribute_binding(ovrtx_renderer_t* instance,
                                                      const ovrtx_binding_desc_t* d,
                                                      ovrtx_attribute_binding_handle_t* out) {
    if (out) *out = {};
    return guard_c_api("ovrtx_create_attribute_binding",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    const ovrtx_enqueue_result_t bad{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_create_attribute_binding",
        "Persistent attribute bindings have no direct ovstage equivalent; obtain a reusable "
        "query handle with ovstage_query or ovstage_query_from_path_list instead.");
    if (!instance || !instance->be || !d || !out) {
        set_err("ovrtx_create_attribute_binding: null argument");
        return bad;
    }
    if (attached_reject(instance, "ovrtx_create_attribute_binding")) return bad;
    if (d->prims_list_handle != OVX_INVALID_PRIMPATH_LIST) {
        set_err("ovrtx_create_attribute_binding: persistent prim-list handles are not supported by the ovgl backend");
        return bad;
    }
    if (!ovr::source::namesString(d->attribute_name)) {
        set_err("ovrtx_create_attribute_binding: token attribute names are not supported by the ovgl backend");
        return bad;
    }
    if (!validate_string_repr(d->attribute_name.string, "ovrtx_create_attribute_binding",
                              "attribute name", false, true)) {
        return bad;
    }
    const std::string in_attr = sv(d->attribute_name.string);
    if (const char* private_attr = find_private_structural_attribute(in_attr)) {
        set_private_structural_attribute_error("ovrtx_create_attribute_binding", private_attr);
        return bad;
    }
    if ((d->flags & ~OVRTX_BINDING_FLAG_OPTIMIZE) != 0) {
        set_err("ovrtx_create_attribute_binding: invalid binding flags");
        return bad;
    }
    if (d->prim_mode != OVRTX_BINDING_PRIM_MODE_EXISTING_ONLY &&
        d->prim_mode != OVRTX_BINDING_PRIM_MODE_MUST_EXIST &&
        d->prim_mode != OVRTX_BINDING_PRIM_MODE_CREATE_NEW) {
        set_err("ovrtx_create_attribute_binding: invalid binding prim mode");
        return bad;
    }
    const ovrtx_attribute_semantic_t sem = d->attribute_type.semantic;
    if (sem != OVRTX_SEMANTIC_NONE &&
        sem != OVRTX_SEMANTIC_XFORM_MAT4x4 &&
        sem != OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f &&
        sem != OVRTX_SEMANTIC_XFORM_POS3d_ROT3x3f &&
        sem != OVRTX_SEMANTIC_TOKEN_STRING &&
        sem != OVRTX_SEMANTIC_PATH_STRING) {
        set_err("ovrtx_create_attribute_binding: attribute semantic is not supported by the ovgl backend");
        return bad;
    }
    if (d->prim_list.num_paths > kMaxPortablePrimCount) {
        set_err("ovrtx_create_attribute_binding: prim list exceeds the portable backend limit");
        return bad;
    }
    if (!d->prim_list.prim_paths || d->prim_list.num_paths < 1) {
        set_err("ovrtx_create_attribute_binding: empty prim list");
        return bad;
    }
    StoredBinding sb;
    sb.paths.reserve(d->prim_list.num_paths);
    for (size_t i = 0; i < d->prim_list.num_paths; ++i) {
        if (!validate_string_repr(d->prim_list.prim_paths[i], "ovrtx_create_attribute_binding",
                                  "prim path", false, true)) {
            return bad;
        }
        sb.paths.push_back(sv(d->prim_list.prim_paths[i]));
    }
    // MUST_EXIST validates at creation (the official "Failed to create
    // attribute binding" family); schema-known settings columns exist by
    // schema whenever the prim does.
    if (d->prim_mode == OVRTX_BINDING_PRIM_MODE_MUST_EXIST) {
        const std::string be_attr = translate_attr(in_attr);
        const bool settings_attr = schema_settings_attr(in_attr);
        for (const std::string& p : sb.paths) {
            if (!be_prim_has_attr(instance->be, p.c_str(), be_attr.c_str()) &&
                !(settings_attr && be_prim_exists(instance->be, p.c_str()))) {
                set_err("ovrtx_create_attribute_binding: Failed to create attribute binding, "
                        "path or attribute not found in stage: " + p + "." + in_attr);
                return bad;
            }
        }
    }
    sb.attr = in_attr;
    sb.type = d->attribute_type;
    sb.prim_mode = d->prim_mode;
    sb.flags = d->flags;
    const ovrtx_attribute_binding_handle_t handle{instance->next_binding_handle++};
    instance->bindings[handle] = std::move(sb);
    *out = handle;
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_enqueue_result_t ovrtx_destroy_attribute_binding(ovrtx_renderer_t* instance,
                                                       ovrtx_attribute_binding_handle_t h) {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED("ovrtx_destroy_attribute_binding",
                               "Release a query handle on an ovstage instance via ovstage_release_query.");
    if (!instance) {
        set_err("ovrtx_destroy_attribute_binding: null renderer");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_destroy_attribute_binding"))
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (instance->bindings.erase(h) == 0) {
        set_err("ovrtx_destroy_attribute_binding: invalid attribute binding handle");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    return {OVRTX_API_SUCCESS, instance->next_op()};
}

} // extern "C"
