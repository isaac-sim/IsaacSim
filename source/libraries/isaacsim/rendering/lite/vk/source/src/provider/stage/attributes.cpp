// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene_sync.h"
#include "provider/source/read_group_view.h"
#include "provider/source/scene_acquisition.h"
#include <algorithm>
#include <cstring>

namespace ovr::provider::stage {

bool complete_enqueue(be_ctx* be, ovstage_enqueue_result_t enqueue,
                      const std::string& operation, bool* out_completed) {
    if (out_completed) *out_completed = false;
    if (!be || !be->stage || enqueue.status != OVSTAGE_OK ||
        enqueue.op_index == OVSTAGE_INVALID_OP_ID) {
        // Synchronous OVStage diagnostics are thread-local and survive only
        // until the next API call.  Capture them before even asking for the
        // generic status spelling; otherwise malformed live-stage edits show
        // up as an unactionable "enqueue failed" and the viewport's retry
        // loop looks like a hang.
        const ovx_string_t detail = ovstage_get_last_error();
        std::string message = operation + " enqueue failed (status=" +
                              std::to_string(static_cast<int>(enqueue.status)) + ")";
        if (detail.ptr && detail.length)
            message += ": " + std::string(detail.ptr, detail.length);
        set_be_err(message);
        return false;
    }

    ovstage_op_wait_result_t wait_result{};
    const ovstage_api_status_t wait_status =
        ovstage_wait_op(be->stage, enqueue.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait_result);
    // Only this operation's own failure fails it; other operations' failures
    // the wait lists belong to their callers.
    const bool completed = wait_status == OVSTAGE_OK || wait_status == OVSTAGE_ERROR_OP_FAILED;
    const bool failed = !completed ||
                        ovr::source::waited_operation_failed(wait_status, wait_result, enqueue.op_index);
    std::string wait_detail;
    if (failed) {
        const ovx_string_t detail = ovstage_get_last_op_error(be->stage, enqueue.op_index);
        if (detail.ptr && detail.length) wait_detail.assign(detail.ptr, detail.length);
    }
    // Free the op only once it is known to have completed.
    const ovstage_api_status_t release_status =
        completed ? ovstage_release_op(be->stage, enqueue.op_index) : OVSTAGE_OK;
    if (!failed && out_completed) *out_completed = true;
    if (failed) {
        std::string message = operation + " wait failed (status=" +
                              std::to_string(static_cast<int>(wait_status)) + ")";
        if (!wait_detail.empty()) message += ": " + wait_detail;
        set_be_err(message);
        return false;
    }
    if (release_status != OVSTAGE_OK) {
        set_be_err(operation + " op release failed");
        return false;
    }
    return true;
}

bool complete_bool8_reconciling_write(
        be_ctx* be, ovstage_query_handle_t query,
        ovr::source::TokenOrString attribute, ovstage_ordinal_t ordinal,
        const ovstage_write_data_t& write, const std::string& operation,
        const uint8_t* binary_values, size_t binary_value_count) {
    const ovstage_enqueue_result_t first = ovstage_write_attribute(
        be->stage, query, attribute, ordinal, write, OVSTAGE_PRIM_MODE_UPSERT);
    if (first.status == OVSTAGE_OK &&
        first.op_index != OVSTAGE_INVALID_OP_ID)
        return complete_enqueue(be, first, operation);

    const ovx_string_t first_detail_value = ovstage_get_last_error();
    const std::string first_detail =
        first_detail_value.ptr && first_detail_value.length
            ? std::string(first_detail_value.ptr, first_detail_value.length)
            : std::string();
    const DLTensor* tensor = write.tensors;
    const bool binary_payload = binary_values && binary_value_count > 0 &&
        std::all_of(binary_values, binary_values + binary_value_count,
                    [](uint8_t value) { return value <= 1; });
    const bool can_reconcile =
        first.status == OVSTAGE_ERROR_INVALID_ARGUMENT &&
        first.op_index == OVSTAGE_INVALID_OP_ID &&
        write.semantic == OVSTAGE_SEMANTIC_NONE && !write.is_array &&
        write.tensor_count == 1 && tensor && tensor->dtype.bits == 8 &&
        tensor->dtype.lanes == 1 &&
        (tensor->dtype.code == kDLBool || tensor->dtype.code == kDLUInt) &&
        binary_payload;
    if (can_reconcile) {
        DLTensor alternate_tensor = *tensor;
        alternate_tensor.dtype.code =
            tensor->dtype.code == kDLBool ? kDLUInt : kDLBool;
        ovstage_write_data_t alternate_write = write;
        alternate_write.tensors = &alternate_tensor;
        const ovstage_enqueue_result_t retry = ovstage_write_attribute(
            be->stage, query, attribute, ordinal, alternate_write,
            OVSTAGE_PRIM_MODE_UPSERT);
        if (retry.status == OVSTAGE_OK &&
            retry.op_index != OVSTAGE_INVALID_OP_ID) {
            if (!be->warned_bool8_type_reconciliation) {
                /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
                std::fprintf(
                    stderr,
                    "ovrtx_ovgl: reconciled a byte-compatible bool/uint8 "
                    "mirror column with its established OVStage type\n");
                be->warned_bool8_type_reconciliation = true;
            }
            return complete_enqueue(be, retry, operation + " bool8 retry");
        }
        const ovx_string_t retry_detail_value = ovstage_get_last_error();
        std::string retry_detail =
            retry_detail_value.ptr && retry_detail_value.length
                ? std::string(retry_detail_value.ptr,
                              retry_detail_value.length)
                : std::string();
        std::string message = operation + " enqueue failed (status=" +
                              std::to_string(static_cast<int>(first.status)) +
                              ")";
        if (!first_detail.empty()) message += ": " + first_detail;
        message += "; bool8 retry failed (status=" +
                   std::to_string(static_cast<int>(retry.status)) + ")";
        if (!retry_detail.empty()) message += ": " + retry_detail;
        set_be_err(message);
        return false;
    }

    std::string message = operation + " enqueue failed (status=" +
                          std::to_string(static_cast<int>(first.status)) + ")";
    if (!first_detail.empty()) message += ": " + first_detail;
    set_be_err(message);
    return false;
}

bool seal_ordinal(be_ctx* be, ovstage_ordinal_t ordinal, bool* out_sealed,
                  bool include_viewport_lights) {
    if (out_sealed) *out_sealed = false;
    if (include_viewport_lights && !ensure_viewport_lights(be, ordinal)) return false;
    ovstage_write_floor_desc_t d{};
    d.ordinal = ordinal;
    d.scope = OVSTAGE_SCOPE_ALL;
    d.attributes = nullptr;
    d.attribute_count = 0;
    const bool success = complete_enqueue(be, ovstage_advance_write_floor(be->stage, &d),
                                          "advance_write_floor", out_sealed);
    // Direct scene updates advance renderer revisions without writing this
    // private stage. Rebuilds must read owned lights at its actual publication.
    if (success) ovr_set_viewport_read_ordinal(be->renderer, ordinal);
    return success;
}

bool write_bytes(be_ctx* be, ovstage_ordinal_t ord, const std::string& path,
                 const std::string& attr, const void* data, size_t nbytes,
                 bool ragged, ovstage_attribute_semantic_t sem,
                 bool whole_tokens) {
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) { set_be_err("no path dictionary"); return false; }

    ovx_string_t ps = to_ovx(path);
    ovx_primpath_list_t plist = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_strings(dict, &ps, 1, &plist).status
            != OVX_API_SUCCESS || plist == OVX_INVALID_PRIMPATH_LIST) {
        set_be_err("create_path_list_from_strings(" + path + ")");
        return false;
    }
    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    ovstage_api_status_t qe = ovstage_query_from_path_list(be->stage, plist, &qh);
    path_dictionary_release_path_list_reference(dict, plist);
    if (qe != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
        set_be_err("query_from_path_list(" + path + ")");
        return false;
    }

    DLTensor t{};
    t.data = const_cast<void*>(data);
    t.device.device_type = kDLCPU;
    t.device.device_id = 0;
    t.dtype.code = kDLUInt;
    /* Reserved token columns (usd-prim-type / usd-schemas) must be written
     * as whole {kDLUInt,64,1} token elements: the store's write contract
     * rejects byte-granular spellings for them (read-group-ordinal port). */
    t.dtype.bits = whole_tokens ? 64 : 8;
    t.dtype.lanes = 1;
    const size_t elems = whole_tokens ? nbytes / sizeof(uint64_t) : nbytes;
    int64_t shape[2];
    if (ragged) {
        t.ndim = 2;
        shape[0] = 1;
        shape[1] = static_cast<int64_t>(elems);
    } else {
        t.ndim = 1;
        shape[0] = static_cast<int64_t>(elems);
    }
    t.shape = shape;
    t.strides = nullptr;
    t.byte_offset = 0;

    ovstage_write_data_t wd{};
    wd.tensors = &t;
    wd.managed_tensors = nullptr;
    wd.tensor_count = 1;
    wd.count = 0;
    wd.index_map = nullptr;
    wd.mask = nullptr;
    wd.cuda_sync = ovstage_cuda_sync_t{};
    wd.semantic = sem;
    wd.is_array = (t.ndim >= 2);  /* the 2-D [1, n] row marker is the ragged form here */

    const auto sot = ovr::source::stringName(attr);

    ovstage_enqueue_result_t er = ovstage_write_attribute(
        be->stage, qh, sot, ord, wd, OVSTAGE_PRIM_MODE_UPSERT);
    // The write completes before its query is released, and reports its outcome.
    const bool written = complete_enqueue(be, er, "write_attribute(" + path + "." + attr + ")");
    ovr::source::release_query(be->stage, qh);
    return written;
}

bool read_attr_host(be_ctx* be, ovstage_ordinal_t ordinal,
                    const std::string& prim_path, const std::string& attr_name,
                    std::vector<uint8_t>& out,
                    DLDataType* out_dtype, bool* out_is_array,
                    ovstage_attribute_semantic_t* out_semantic) {
    out.clear();
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) { set_be_err("no path dictionary"); return false; }

    ovx_string_t an = to_ovx(attr_name);
    ovx_token_t tok = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dict, &an, 1, &tok).status
            != OVX_API_SUCCESS || tok == OVX_INVALID_TOKEN) {
        set_be_err("intern(" + attr_name + ")");
        return false;
    }
    ovx_string_t ps = to_ovx(prim_path);
    ovx_primpath_list_t plist = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_strings(dict, &ps, 1, &plist).status
            != OVX_API_SUCCESS || plist == OVX_INVALID_PRIMPATH_LIST) {
        set_be_err("path(" + prim_path + ")");
        return false;
    }
    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    ovstage_api_status_t qe = ovstage_query_from_path_list(be->stage, plist, &qh);
    path_dictionary_release_path_list_reference(dict, plist);
    if (qe != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
        set_be_err("query(" + prim_path + ")");
        return false;
    }

    ovstage_read_handle_t rh = OVSTAGE_INVALID_READ_HANDLE;
    ovstage_ordinal_range_t range{0, ordinal, false};  // latest <= ordinal
    ovstage_enqueue_result_t er =
        ovstage_read_attributes(be->stage, qh, &tok, 1, range, &rh);
    if (er.status != OVSTAGE_OK || rh == OVSTAGE_INVALID_READ_HANDLE) {
        if (er.status == OVSTAGE_OK) complete_enqueue(be, er, "read_attributes");
        ovr::source::release_query(be->stage, qh);
        set_be_err("read_attributes(" + prim_path + "." + attr_name + ")");
        return false;
    }
    bool got = false, err = false;
    for (;;) {
        ovstage_read_group_t native_group{};
        ovstage_api_status_t fr =
            ovr::source::fetch_read_group(be->stage, rh, OVSTAGE_TIMEOUT_INFINITE, &native_group);
        if (fr == OVSTAGE_ERROR_END_OF_ITERATION) break;
        if (fr != OVSTAGE_OK) { err = true; break; }
        const ovr::source::ReadGroupView view(ovr::source::read_column(native_group, 0));
        if (native_group.column_count != 1 || !view.valid()) {
            ovr::source::release_read_group(be->stage, &native_group);
            err = true;
            break;
        }
        const auto& g = view.get();
        if (!got && !g.is_delete && g.data.tensor_count >= 1 && g.data.tensors &&
            g.prims.count > 0) {
            const DLTensor& t0 = g.data.tensors[0];
            const uint8_t* base = t0.data
                                      ? static_cast<const uint8_t*>(t0.data) + t0.byte_offset
                                      : nullptr;
            size_t elem = (static_cast<size_t>(t0.dtype.bits) *
                           static_cast<size_t>(t0.dtype.lanes) + 7) / 8;
            if (elem == 0) elem = 1;
            size_t total =
                (t0.ndim > 0 && t0.shape) ? static_cast<size_t>(t0.shape[0]) * elem : 0;
            const uint64_t* offs =
                (g.data.tensor_count >= 2 && g.data.tensors[1].data)
                    ? static_cast<const uint64_t*>(g.data.tensors[1].data)
                    : nullptr;
            size_t b0 = 0, b1 = total;
            if (offs) { b0 = static_cast<size_t>(offs[0]); b1 = static_cast<size_t>(offs[1]); }
            if (b1 >= b0 && b1 <= total && (b1 == b0 || base)) {
                out.resize(b1 - b0);
                if (b1 > b0) std::memcpy(out.data(), base + b0, b1 - b0);
                if (out_dtype) *out_dtype = t0.dtype;
                if (out_is_array) *out_is_array = g.is_array;
                if (out_semantic) *out_semantic = g.semantic;
                got = true;
            }
        }
        ovr::source::release_read_group(be->stage, &native_group);
    }
    if (!complete_enqueue(be, er, "read_attributes(" + prim_path + "." + attr_name + ")")) err = true;
    ovr::source::release_read(be->stage, rh);
    ovr::source::release_query(be->stage, qh);
    if (err) return false;
    return got;
}

bool compute_hierarchy(be_ctx* be, ovstage_ordinal_t input_ordinal,
                       ovstage_ordinal_t output_ordinal,
                       const std::string& operation) {
    if (!be || !be->stage) {
        set_be_err(operation + ": null OVStage instance");
        return false;
    }
    return inst_complete(
        be->stage,
        ovstage_compute_hierarchy(
            be->stage,
            OVSTAGE_HIERARCHY_COMPUTATION_MODEL_DEFAULT_CPU,
            input_ordinal,
            output_ordinal),
        operation);
}

bool supplement_native_proxy_worlds(ovstage_instance_t* stage,
        ovstage_ordinal_t ordinal, const ovr::source::NativeInstances& instances,
        PulledScene* delta, std::optional<PulledScene>& latest_worlds,
        const std::vector<std::string>* transform_roots, be_ctx* proxy_cache) {
    latest_worlds.reset();
    if (!instances.has_instances()) return true;
    // Proxy worlds derive from placement ancestors and prototype contents.
    // A bounded window touching neither namespace cannot change them.
    if (transform_roots && std::none_of(transform_roots->begin(), transform_roots->end(),
            [&](const std::string& root) { return instances.intersects_namespace(root); }))
        return true;
    std::set<std::string> attributes{"omni:fabric:worldMatrix", "worldMatrix"};
    // Bounded window (H58): only proxies at or below its transform roots can
    // move. Read those exact paths, known from the last complete read under
    // the same census, into the delta and leave latest_worlds empty, as for a
    // window touching no instance namespace. Factory: a complete read of
    // 19,611 rows for 353 proxies took ~45 ms per frame.
    static const bool bounded_proxies = [] {
        const char* value = std::getenv("OVR_BOUNDED_PROXY_WORLDS");
        return !value || std::strcmp(value, "0") != 0;
    }();
    if (transform_roots && proxy_cache && bounded_proxies && proxy_cache->proxy_world_paths_valid &&
        proxy_cache->proxy_world_census.same_census(instances) &&
        std::none_of(transform_roots->begin(), transform_roots->end(),
            [&](const std::string& root) { return instances.touches_prototype(root); })) {
        std::vector<std::string> selected;
        for (const auto& path : proxy_cache->proxy_world_paths)
            if (std::any_of(transform_roots->begin(), transform_roots->end(),
                    [&](const std::string& root) { return path_is_ancestor_or_self(root, path); }))
                selected.push_back(path);
        if (selected.empty()) return true;
        if (auto batch = ovr::source::acquireSceneBatch(stage, ordinal, selected, attributes)) {
            for (const auto& row : batch->values)
                for (const auto& column : row.second)
                    if (ovr::source::NativeInstances::is_world_matrix(column.first))
                        (*delta)[row.first][column.first] = column.second;
            return true;
        }
    }
    auto& worlds = latest_worlds.emplace();
    // This read supplements derived transforms only. Prim types and schemas
    // belong to structural discovery; fetching them here creates one group per
    // typed prim in this runtime, only to discard every metadata column below.
    if (!pull_scene(stage, ordinal, &worlds, nullptr, &attributes, true,
                    nullptr, nullptr, /*include_reserved=*/false)) return false;
    if (proxy_cache) {
        proxy_cache->proxy_world_paths.clear();
        for (const auto& row : worlds)
            if (instances.is_proxy(row.first)) proxy_cache->proxy_world_paths.push_back(row.first);
        proxy_cache->proxy_world_census = instances;
        proxy_cache->proxy_world_paths_valid = true;
    }
    for (const auto& row : worlds) {
        if (!instances.is_proxy(row.first)) continue;
        for (const auto& column : row.second) {
            if (ovr::source::NativeInstances::is_world_matrix(column.first))
                (*delta)[row.first][column.first] = column.second;
        }
    }
    return true;
}

} // namespace ovr::provider::stage
