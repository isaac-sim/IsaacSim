// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

using namespace ovr::provider::api;

extern "C" {

ovrtx_enqueue_result_t ovrtx_read_attribute(ovrtx_renderer_t* instance,
                                            const ovrtx_binding_desc_or_handle_t* binding,
                                            const ovrtx_read_dest_t* read_dest,
                                            ovrtx_read_handle_t* out_read_handle) {
    if (out_read_handle) *out_read_handle = {};
    return guard_c_api("ovrtx_read_attribute",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_read_attribute",
        "Attribute reads should now be performed on an ovstage instance via "
        "ovstage_read_attributes; first obtain a query handle with ovstage_query or "
        "ovstage_query_from_path_list.");
    if (!instance || !instance->be || !binding || !out_read_handle) {
        set_err("ovrtx_read_attribute: null argument");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_read_attribute"))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    ovrtx_binding_desc_t resolved_desc;
    std::vector<ovx_string_t> resolved_paths;
    const ovrtx_binding_desc_t* bdp = resolve_binding_desc(
        instance, binding, "ovrtx_read_attribute", &resolved_desc, &resolved_paths);
    if (!bdp) return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    const ovrtx_binding_desc_t& bd = *bdp;
    if (bd.prims_list_handle != OVX_INVALID_PRIMPATH_LIST) {
        set_err("ovrtx_read_attribute: persistent prim-list handles are not supported by the ovgl backend");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (!ovr::source::namesString(bd.attribute_name)) {
        set_err("ovrtx_read_attribute: token attribute names are not supported by the ovgl backend");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if ((bd.flags & ~OVRTX_BINDING_FLAG_OPTIMIZE) != 0) {
        set_err("ovrtx_read_attribute: invalid binding flags");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (bd.prim_list.num_paths > kMaxPortablePrimCount) {
        set_err("ovrtx_read_attribute: prim list exceeds the portable backend limit");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (!bd.prim_list.prim_paths || bd.prim_list.num_paths < 1) {
        set_err("ovrtx_read_attribute: empty prim list");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (bd.prim_mode == OVRTX_BINDING_PRIM_MODE_CREATE_NEW ||
        (bd.prim_mode != OVRTX_BINDING_PRIM_MODE_EXISTING_ONLY &&
         bd.prim_mode != OVRTX_BINDING_PRIM_MODE_MUST_EXIST)) {
        set_err("ovrtx_read_attribute: invalid or unsupported binding prim mode");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (bd.attribute_type.is_array && read_dest) {
        set_err("ovrtx_read_attribute: a destination tensor is not valid for array attributes");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (read_dest &&
        (read_dest->access_cuda_sync.stream != 0 || read_dest->access_cuda_sync.wait_event != 0 ||
         read_dest->done_cuda_sync.stream != 0 || read_dest->done_cuda_sync.wait_event != 0)) {
        set_err("ovrtx_read_attribute: CUDA synchronization is not supported by the ovgl backend");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    for (size_t i = 0; i < bd.prim_list.num_paths; ++i) {
        if (!validate_string_repr(bd.prim_list.prim_paths[i], "ovrtx_read_attribute",
                                  "prim path", false, true)) {
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
    }
    if (!validate_string_repr(bd.attribute_name.string, "ovrtx_read_attribute",
                              "attribute name", false, true)) {
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    const std::string in_attr = sv(bd.attribute_name.string);
    if (const char* private_attr = find_private_structural_attribute(in_attr)) {
        set_private_structural_attribute_error("ovrtx_read_attribute", private_attr);
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    const std::string be_attr = translate_attr(in_attr);

    // Optional-hint resolution (finding 44 / extra E4). Official binding doc:
    // "attribute_type serves as an optional type hint for reads; if
    // zero-initialized the system returns the native type" — and the official
    // python wrapper never sets a hint at all. The native type is the
    // write-time type: resolved from this renderer's write registry first,
    // then from the typed bucket store for population-ingested columns
    // (be_attr_type). is_array is likewise "resolved from stage" in the
    // no-hint path; with a hint present the current echo-the-hint behavior is
    // kept (official hint-vs-stage precedence is unmeasured — E4 residual).
    DLDataType effective_dtype = bd.attribute_type.dtype;
    bool effective_is_array = bd.attribute_type.is_array;
    ovrtx_attribute_semantic_t effective_semantic = bd.attribute_type.semantic;
    // OVStage 0.2 ASSET_PATH_ID columns surface directly as scalar
    // (authored_id, resolved_id) uint64 pairs.
    bool asset_lane = false;
    const bool no_hint = (bd.attribute_type.dtype.bits == 0 ||
                          bd.attribute_type.dtype.lanes == 0) &&
                         bd.attribute_type.semantic == OVRTX_SEMANTIC_NONE;
    if (no_hint) {
        bool resolved = false;
        for (size_t i = 0; i < bd.prim_list.num_paths; ++i) {
            const auto it = instance->native_types.find(
                std::make_pair(sv(bd.prim_list.prim_paths[i]), be_attr));
            if (it == instance->native_types.end()) continue;
            if (!resolved) {
                effective_dtype = it->second.dtype;
                effective_is_array = it->second.is_array;
                effective_semantic = it->second.semantic;
                resolved = true;
            } else if (!dtype_equal(effective_dtype, it->second.dtype) ||
                       effective_is_array != it->second.is_array ||
                       effective_semantic != it->second.semantic) {
                set_err("ovrtx_read_attribute: the listed prims disagree on the "
                        "attribute's native type; supply a dtype hint");
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
        }
        for (size_t i = 0; !resolved && i < bd.prim_list.num_paths; ++i) {
            // Typed bucket store: the stored dtype IS the native type. Since
            // the CONTRACT-BACKLOG round every adapter write is typed, so the
            // old "u8-stamped means untyped" sentinel is gone — u8 columns
            // (population byte-strings like `string` attrs, legacy byte
            // payloads) honestly read back as bytes, the official no-hint
            // shape.
            uint8_t code = 0, bits = 0;
            uint16_t lanes = 0;
            int store_is_array = 0, store_semantic = BE_SEM_NONE;
            const std::string p = sv(bd.prim_list.prim_paths[i]);
            if (be_attr_type(instance->be, p.c_str(), be_attr.c_str(), &code,
                             &bits, &lanes, &store_is_array, &store_semantic) == 0 &&
                bits != 0 && lanes != 0) {
                if (store_semantic == BE_SEM_ASSET) {
                    asset_lane = true;
                    effective_dtype.code = kDLUInt;
                    effective_dtype.bits = 64;
                    effective_dtype.lanes = 2;
                    effective_is_array = false;
                } else {
                    effective_dtype.code = code;
                    effective_dtype.bits = bits;
                    effective_dtype.lanes = lanes;
                    effective_is_array = store_is_array != 0;
                }
                effective_semantic = OVRTX_SEMANTIC_NONE;
                resolved = true;
            }
        }
        if (!resolved) {
            bool any_has = false;
            for (size_t i = 0; !any_has && i < bd.prim_list.num_paths; ++i) {
                const std::string p = sv(bd.prim_list.prim_paths[i]);
                any_has = be_prim_has_attr(instance->be, p.c_str(), be_attr.c_str()) != 0;
            }
            if (!any_has) {
                // No listed prim carries the attribute: an EMPTY result, not
                // a type error — the official engine reports no data (its
                // wrapper raises "Read returned no data ...") rather than
                // demanding a hint. MUST_EXIST still errors per-prim below.
                effective_dtype = dtype_u8();
                effective_is_array = false;
                effective_semantic = OVRTX_SEMANTIC_NONE;
                resolved = true;
            }
        }
        if (!resolved) {
            set_err("ovrtx_read_attribute: this untyped backend requires a valid read dtype hint");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        if (effective_is_array && read_dest) {
            set_err("ovrtx_read_attribute: a destination tensor is not valid for array attributes");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
    }
    const bool string_semantic = effective_semantic == OVRTX_SEMANTIC_TOKEN_STRING ||
                                 effective_semantic == OVRTX_SEMANTIC_PATH_STRING;
    // Raw id columns (the official token/path payload) read back as plain
    // u64 data — the caller resolves them through the path dictionary.
    const bool id_semantic = effective_semantic == OVRTX_SEMANTIC_TOKEN_ID ||
                             effective_semantic == OVRTX_SEMANTIC_PATH_ID;
    if (bd.attribute_type.semantic == OVRTX_SEMANTIC_PATH_STRING &&
        !bd.attribute_type.is_array) {
        set_err("ovrtx_read_attribute: path-string semantics must be arrays");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (effective_semantic != OVRTX_SEMANTIC_NONE && !string_semantic && !id_semantic) {
        set_err("ovrtx_read_attribute: requested semantic is not supported by the ovgl backend");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    size_t output_element_bytes = 0;
    if (!dtype_element_bytes(effective_dtype, &output_element_bytes)) {
        set_err("ovrtx_read_attribute: this untyped backend requires a valid read dtype hint");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (string_semantic && !dtype_is(effective_dtype, kDLUInt, 128, 1)) {
        set_err("ovrtx_read_attribute: string reads require an ovx_string_t dtype hint");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }

    std::vector<std::vector<uint8_t>> values;
    values.reserve(bd.prim_list.num_paths);
    for (size_t i = 0; i < bd.prim_list.num_paths; ++i) {
        const std::string path = sv(bd.prim_list.prim_paths[i]);
        if (!be_prim_has_attr(instance->be, path.c_str(), be_attr.c_str())) {
            if (bd.prim_mode == OVRTX_BINDING_PRIM_MODE_MUST_EXIST) {
                set_err("ovrtx_read_attribute: attribute not found in stage: " + path + "." + in_attr);
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
            continue;
        }

        std::vector<uint8_t> value(1u << 16);
        size_t n = value.size();
        if (be_read_array(instance->be, path.c_str(), be_attr.c_str(), value.data(), &n) != 0) {
            set_err("ovrtx_read_attribute: failed to read: " + path + "." + in_attr);
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        if (n > value.size()) {  // grow + re-read (point read is stable across ordinals)
            value.assign(n, 0);
            size_t n2 = value.size();
            if (be_read_array(instance->be, path.c_str(), be_attr.c_str(), value.data(), &n2) != 0 || n2 > value.size()) {
                set_err("ovrtx_read_attribute: re-read failed: " + path + "." + in_attr);
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
            n = n2;
        }
        value.resize(n);
        values.push_back(std::move(value));
    }

    // ASSET columns are already uint64x2 in OVStage 0.2. Validate the native
    // scalar width instead of translating through the retired 0.1 byte-string
    // representation.
    if (asset_lane) {
        for (auto& value : values) {
            if (value.size() != 2 * sizeof(uint64_t)) {
                set_err("ovrtx_read_attribute: stored asset payload is not uint64x2");
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
        }
    }

    auto rr = std::make_unique<ReadResult>();
    rr->prim_count = values.size();
    rr->is_array = effective_is_array;
    rr->dtype = effective_dtype;
    if (string_semantic) {
        // Determine the backing payload: columns written through the official
        // token/path surface hold u64 ids (resolve back to strings through
        // the dictionary); byte-string columns pass through as raw bytes.
        int id_kind = 0;  // 0 = bytes, 1 = token ids, 2 = path ids
        for (size_t i = 0; id_kind == 0 && i < bd.prim_list.num_paths; ++i) {
            const auto it = instance->native_types.find(
                std::make_pair(sv(bd.prim_list.prim_paths[i]), be_attr));
            if (it == instance->native_types.end()) continue;
            if (it->second.semantic == OVRTX_SEMANTIC_TOKEN_ID) id_kind = 1;
            else if (it->second.semantic == OVRTX_SEMANTIC_PATH_ID) id_kind = 2;
        }
        for (size_t i = 0; id_kind == 0 && i < bd.prim_list.num_paths; ++i) {
            uint8_t code = 0, bits = 0;
            uint16_t lanes = 0;
            int store_is_array = 0, store_semantic = BE_SEM_NONE;
            const std::string p = sv(bd.prim_list.prim_paths[i]);
            if (be_attr_type(instance->be, p.c_str(), be_attr.c_str(), &code, &bits,
                             &lanes, &store_is_array, &store_semantic) == 0) {
                if (store_semantic == BE_SEM_TOKEN_ID) id_kind = 1;
                else if (store_semantic == BE_SEM_PATH_ID) id_kind = 2;
                break;
            }
        }
        // Per-prim string rows (id columns may hold several ids per prim —
        // multi-token arrays are first-class).
        std::vector<std::vector<std::string>> prim_strings(values.size());
        size_t total_strings = 0;
        for (size_t i = 0; i < values.size(); ++i) {
            const std::vector<uint8_t>& value = values[i];
            if (id_kind != 0) {
                if (value.size() % sizeof(uint64_t) != 0) {
                    set_err("ovrtx_read_attribute: stored id payload is not a whole "
                            "number of ids");
                    return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
                }
                const size_t n = value.size() / sizeof(uint64_t);
                for (size_t k = 0; k < n; ++k) {
                    uint64_t id = 0;
                    std::memcpy(&id, value.data() + k * sizeof(uint64_t), sizeof(id));
                    std::string s;
                    bool ok = false;
                    if (id_kind == 2) {
                        ok = path_id_to_string(instance, id, &s);
                    } else {
                        path_dictionary_instance_t* dict = renderer_path_dictionary(instance);
                        if (dict && dict->vtable) {
                            ovx_token_t token = static_cast<ovx_token_t>(id);
                            ovx_string_t resolved{};
                            ok = dict->vtable->get_strings_from_tokens(
                                     dict->context, &token, 1, &resolved).status ==
                                     OVX_API_SUCCESS && resolved.ptr;
                            if (ok) s.assign(resolved.ptr, resolved.length);
                        }
                    }
                    if (!ok) {
                        set_err("ovrtx_read_attribute: failed to resolve a stored id "
                                "through the path dictionary");
                        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
                    }
                    prim_strings[i].push_back(std::move(s));
                }
            } else if (value.empty()) {
                prim_strings[i].emplace_back();
            } else {
                prim_strings[i].emplace_back(
                    reinterpret_cast<const char*>(value.data()), value.size());
            }
            total_strings += prim_strings[i].size();
        }
        // Own every string in stable storage BEFORE building ovx views.
        rr->strings.reserve(total_strings);
        std::vector<std::pair<size_t, size_t>> rows(values.size());  // (first, count)
        for (size_t i = 0; i < values.size(); ++i) {
            rows[i] = {rr->strings.size(), prim_strings[i].size()};
            for (std::string& s : prim_strings[i]) rr->strings.push_back(std::move(s));
        }
        if (rr->is_array) {
            rr->bytes.resize(values.size());
            rr->shapes.resize(values.size());
            for (size_t i = 0; i < values.size(); ++i) {
                rr->bytes[i].resize(rows[i].second * sizeof(ovx_string_t));
                for (size_t k = 0; k < rows[i].second; ++k) {
                    const ovx_string_t view = ovx_of(rr->strings[rows[i].first + k]);
                    std::memcpy(rr->bytes[i].data() + k * sizeof(view), &view, sizeof(view));
                }
                rr->shapes[i] = static_cast<int64_t>(rows[i].second);
            }
        } else {
            for (size_t i = 0; i < values.size(); ++i) {
                if (rows[i].second != 1) {
                    set_err("ovrtx_read_attribute: scalar string read found a "
                            "multi-value row; read it as an array attribute");
                    return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
                }
            }
            if (values.size() > std::numeric_limits<size_t>::max() / sizeof(ovx_string_t)) {
                set_err("ovrtx_read_attribute: string result size overflows host storage");
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
            rr->bytes.resize(1);
            rr->bytes[0].resize(values.size() * sizeof(ovx_string_t));
            for (size_t i = 0; i < values.size(); ++i) {
                const ovx_string_t view = ovx_of(rr->strings[rows[i].first]);
                std::memcpy(rr->bytes[0].data() + i * sizeof(view), &view, sizeof(view));
            }
            rr->shapes.push_back(static_cast<int64_t>(values.size()));
        }
    } else if (rr->is_array) {
        rr->bytes = std::move(values);
        rr->shapes.resize(rr->bytes.size());
        for (size_t i = 0; i < rr->bytes.size(); ++i) {
            if (rr->bytes[i].size() % output_element_bytes != 0 ||
                rr->bytes[i].size() / output_element_bytes > static_cast<size_t>(std::numeric_limits<int64_t>::max())) {
                set_err("ovrtx_read_attribute: stored array byte width does not match the requested dtype");
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
            rr->shapes[i] = static_cast<int64_t>(rr->bytes[i].size() / output_element_bytes);
        }
    } else {
        size_t total = 0;
        for (const auto& value : values) {
            if (value.size() != output_element_bytes) {
                set_err("ovrtx_read_attribute: stored scalar byte width does not match the requested dtype");
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
            if (value.size() > std::numeric_limits<size_t>::max() - total) {
                set_err("ovrtx_read_attribute: result size overflows host storage");
                return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
            }
            total += value.size();
        }
        rr->bytes.resize(1);
        rr->bytes[0].reserve(total);
        for (const auto& value : values)
            rr->bytes[0].insert(rr->bytes[0].end(), value.begin(), value.end());
        rr->shapes.push_back(static_cast<int64_t>(values.size()));
    }

    if (read_dest && read_dest->tensor) {
        DLTensor& destination = *read_dest->tensor;
        size_t capacity = 0;
        if (!validate_cpu_tensor(destination, "ovrtx_read_attribute", &capacity))
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        if (destination.ndim != 1 || !destination.shape ||
            destination.shape[0] != static_cast<int64_t>(rr->prim_count)) {
            set_err("ovrtx_read_attribute: destination shape must be [prim_count]");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        if (!dtype_is(destination.dtype, rr->dtype.code, rr->dtype.bits, rr->dtype.lanes)) {
            set_err("ovrtx_read_attribute: destination dtype does not match the read result");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        const size_t required = rr->bytes.empty() ? 0 : rr->bytes[0].size();
        if (capacity < required) {
            set_err("ovrtx_read_attribute: destination tensor is too small");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        if (required > 0)
            std::memcpy(tensor_base(destination), rr->bytes[0].data(), required);
        rr->used_destination = true;
    }

    const ovrtx_read_handle_t rh{instance->next_read_handle++};
    instance->reads[rh] = std::move(rr);
    *out_read_handle = rh;
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_result_t ovrtx_fetch_read_result(ovrtx_renderer_t* instance,
                                       ovrtx_read_handle_t read_handle,
                                       ovrtx_timeout_t /*timeout*/,
                                       ovrtx_read_output_t* out) {
    if (out) std::memset(out, 0, sizeof(*out));
    return guard_c_api("ovrtx_fetch_read_result", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_fetch_read_result",
        "Fetch read results on an ovstage instance via ovstage_fetch_read_next; release "
        "each group with ovstage_release_groups.");
    if (!instance || !out) { set_err("ovrtx_fetch_read_result: null argument"); return {OVRTX_API_ERROR}; }
    if (attached_reject(instance, "ovrtx_fetch_read_result")) return {OVRTX_API_ERROR};
    auto it = instance->reads.find(read_handle);
    if (it == instance->reads.end()) { set_err("ovrtx_fetch_read_result: invalid read handle"); return {OVRTX_API_ERROR}; }
    ReadResult* rr = it->second.get();
    if (!rr->used_destination && rr->buffers.empty() && !rr->bytes.empty()) {
        rr->buffers.resize(rr->bytes.size());
        for (size_t i = 0; i < rr->buffers.size(); ++i) {
            rr->buffers[i] = ovrtx_output_buffer_t{};
            DLTensor& dl = rr->buffers[i].dl;
            dl.data = rr->bytes[i].empty() ? nullptr : rr->bytes[i].data();
            dl.device.device_type = kDLCPU;
            dl.device.device_id = 0;
            dl.ndim = 1;
            dl.dtype = rr->dtype;
            dl.shape = &rr->shapes[i];
            dl.strides = nullptr;
            dl.byte_offset = 0;
        }
    }

    // 0.4: ovrtx_read_map_handle_t is gone — the read handle itself is passed
    // to ovrtx_release_read_result, and ovrtx_read_output_t carries no handle.
    out->buffers = rr->buffers.empty() ? nullptr : rr->buffers.data();
    out->buffer_count = rr->buffers.size();
    out->prim_count = rr->prim_count;
    out->is_array = rr->is_array;
    return ovrtx_result_t{OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_release_read_result(ovrtx_renderer_t* instance,
                                         ovrtx_read_handle_t read_handle,
                                         ovrtx_cuda_sync_t sync) {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_release_read_result",
        "Release read resources on an ovstage instance via ovstage_release_read; also call "
        "ovstage_release_groups for any groups previously fetched with ovstage_fetch_read_next.");
    if (!instance) { set_err("ovrtx_release_read_result: null renderer"); return {OVRTX_API_ERROR}; }
    if (attached_reject(instance, "ovrtx_release_read_result")) return {OVRTX_API_ERROR};
    if (sync.stream != 0 || sync.wait_event != 0) {
        set_err("ovrtx_release_read_result: CUDA synchronization is not supported by the ovgl backend");
        return {OVRTX_API_ERROR};
    }
    auto it = instance->reads.find(read_handle);
    if (it == instance->reads.end()) {
        set_err("ovrtx_release_read_result: invalid read handle");
        return {OVRTX_API_ERROR};
    }
    instance->reads.erase(it);
    return {OVRTX_API_SUCCESS};
}

} // extern "C"
