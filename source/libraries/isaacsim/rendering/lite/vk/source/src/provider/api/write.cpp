// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

using namespace ovr::provider::api;

extern "C" {

ovrtx_enqueue_result_t ovrtx_write_attribute(ovrtx_renderer_t* instance,
                                             const ovrtx_binding_desc_or_handle_t* binding,
                                             const ovrtx_input_buffer_t* data_array,
                                             ovrtx_data_access_t data_access) {
    return guard_c_api("ovrtx_write_attribute",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    const ovrtx_enqueue_result_t bad{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_write_attribute",
        "Attribute writes should now be performed on an ovstage instance via "
        "ovstage_write_attribute; first obtain a query handle with ovstage_query or "
        "ovstage_query_from_path_list.");

    if (!instance || !instance->be || !binding || !data_array) {
        set_err("ovrtx_write_attribute: null argument");
        return bad;
    }
    if (attached_reject(instance, "ovrtx_write_attribute")) return bad;
    be_ctx* be = instance->be;
    ovrtx_binding_desc_t resolved_desc;
    std::vector<ovx_string_t> resolved_paths;
    const ovrtx_binding_desc_t* bdp = resolve_binding_desc(
        instance, binding, "ovrtx_write_attribute", &resolved_desc, &resolved_paths);
    if (!bdp) return bad;
    const ovrtx_binding_desc_t& bd = *bdp;
    if (bd.prims_list_handle != OVX_INVALID_PRIMPATH_LIST) {
        set_err("ovrtx_write_attribute: persistent prim-list handles are not supported by the ovgl backend");
        return bad;
    }
    if (!ovr::source::namesString(bd.attribute_name)) {
        set_err("ovrtx_write_attribute: token attribute names are not supported by the ovgl backend");
        return bad;
    }
    if ((bd.flags & ~OVRTX_BINDING_FLAG_OPTIMIZE) != 0) {
        set_err("ovrtx_write_attribute: invalid binding flags");
        return bad;
    }
    if (data_access != OVRTX_DATA_ACCESS_ASYNC && data_access != OVRTX_DATA_ACCESS_SYNC) {
        set_err("ovrtx_write_attribute: invalid data access mode");
        return bad;
    }
    if (data_array->access_cuda_sync.stream != 0 || data_array->access_cuda_sync.wait_event != 0 ||
        data_array->done_cuda_sync.stream != 0 || data_array->done_cuda_sync.wait_event != 0) {
        set_err("ovrtx_write_attribute: CUDA synchronization is not supported by the ovgl backend");
        return bad;
    }

    std::vector<std::string> paths;
    if (bd.prim_list.num_paths > kMaxPortablePrimCount) {
        set_err("ovrtx_write_attribute: prim list exceeds the portable backend limit");
        return bad;
    }
    if (bd.prim_list.prim_paths && bd.prim_list.num_paths > 0) {
        paths.reserve(bd.prim_list.num_paths);
        for (size_t i = 0; i < bd.prim_list.num_paths; ++i) {
            if (!validate_string_repr(bd.prim_list.prim_paths[i], "ovrtx_write_attribute",
                                      "prim path", false, true)) {
                return bad;
            }
            paths.push_back(sv(bd.prim_list.prim_paths[i]));
        }
    }
    if (paths.empty()) {
        set_err("ovrtx_write_attribute: empty prim list");
        return bad;
    }

    if (!validate_string_repr(bd.attribute_name.string, "ovrtx_write_attribute",
                              "attribute name", false, true)) {
        return bad;
    }
    const std::string in_attr = sv(bd.attribute_name.string);
    if (const char* private_attr = find_private_structural_attribute(in_attr)) {
        set_private_structural_attribute_error("ovrtx_write_attribute", private_attr);
        return bad;
    }
    const ovrtx_binding_prim_mode_t mode = bd.prim_mode;
    const ovrtx_attribute_semantic_t sem = bd.attribute_type.semantic;
    const bool is_array = bd.attribute_type.is_array;
    if (sem != OVRTX_SEMANTIC_NONE &&
        sem != OVRTX_SEMANTIC_XFORM_MAT4x4 &&
        sem != OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f &&
        sem != OVRTX_SEMANTIC_XFORM_POS3d_ROT3x3f &&
        sem != OVRTX_SEMANTIC_TOKEN_STRING &&
        sem != OVRTX_SEMANTIC_PATH_STRING) {
        set_err("ovrtx_write_attribute: attribute semantic is not supported by the ovgl backend");
        return bad;
    }
    if ((sem == OVRTX_SEMANTIC_XFORM_MAT4x4 ||
         sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f ||
         sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT3x3f) && is_array) {
        set_err("ovrtx_write_attribute: transform semantics must not be arrays");
        return bad;
    }
    if (sem == OVRTX_SEMANTIC_PATH_STRING && !is_array) {
        set_err("ovrtx_write_attribute: path-string semantics must be arrays");
        return bad;
    }
    if ((sem == OVRTX_SEMANTIC_TOKEN_STRING || sem == OVRTX_SEMANTIC_PATH_STRING) &&
        data_access != OVRTX_DATA_ACCESS_SYNC) {
        set_err("ovrtx_write_attribute: string semantic types require synchronous data access");
        return bad;
    }
    if (mode != OVRTX_BINDING_PRIM_MODE_EXISTING_ONLY &&
        mode != OVRTX_BINDING_PRIM_MODE_MUST_EXIST &&
        mode != OVRTX_BINDING_PRIM_MODE_CREATE_NEW) {
        set_err("ovrtx_write_attribute: invalid binding prim mode");
        return bad;
    }
    const size_t dirty_size = (paths.size() + 7) / 8;
    if ((!data_array->dirty_bits && data_array->dirty_bits_size != 0) ||
        (data_array->dirty_bits && data_array->dirty_bits_size < dirty_size)) {
        set_err("ovrtx_write_attribute: dirty bit vector is smaller than the prim binding");
        return bad;
    }

    // Deprecated direct-write names (byte-exact vvg messages).
    if (in_attr == "omni:fabric:localMatrix") {
        set_err("Writing 'omni:fabric::localMatrix' is deprecated. Use 'omni:xform' instead. See ovrtx_attributes.h for how to access transforms.");
        return bad;
    }
    if (in_attr == "omni:fabric:worldMatrix") {
        set_err("Writing 'omni:fabric::worldMatrix' is deprecated. Use 'omni:xform' and 'omni:resetXformStack' instead. See ovrtx_attributes.h for how to access transforms.");
        return bad;
    }

    const std::string be_attr = translate_attr(in_attr);

    // Schema-known renderer-settings columns (omni:rtx namespace) exist by
    // schema on every existing prim — the measured official shape (oracle:
    // write of omni:rtx:rtpt:maxBounces on the never-authored /Render/Camera
    // succeeds and round-trips as uint32 [17]).
    const bool settings_attr = schema_settings_attr(in_attr);
    auto attr_exists = [&](const std::string& p) -> bool {
        if (be_prim_has_attr(be, p.c_str(), be_attr.c_str())) return true;
        return settings_attr && be_prim_exists(be, p.c_str());
    };
    // MUST_EXIST: pre-validate every (prim, attr) pair; name the first missing.
    if (mode == OVRTX_BINDING_PRIM_MODE_MUST_EXIST) {
        for (const std::string& p : paths) {
            if (!attr_exists(p)) {
                set_err("ovrtx_write_attribute: Failed to create attribute binding, "
                        "path or attribute not found in stage: " + p + "." + in_attr +
                        " (op_id=" + std::to_string(OVRTX_INVALID_HANDLE) + ")");
                return bad;
            }
        }
    }
    auto want_write = [&](size_t index, const std::string& p) -> bool {
        if (data_array->dirty_bits &&
            (data_array->dirty_bits[index / 8] & (uint8_t(1) << (index % 8))) == 0)
            return false;
        if (mode == OVRTX_BINDING_PRIM_MODE_EXISTING_ONLY) return attr_exists(p);
        return true;
    };
    const bool creating = (mode == OVRTX_BINDING_PRIM_MODE_CREATE_NEW);

    // ── Transform semantics ──
    if (sem == OVRTX_SEMANTIC_XFORM_MAT4x4 ||
        sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f ||
        sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT3x3f) {
        const size_t esz = (sem == OVRTX_SEMANTIC_XFORM_MAT4x4) ? 128
                         : (sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f) ? 56 : 64;
        const bool expected_binding_dtype =
            (sem == OVRTX_SEMANTIC_XFORM_MAT4x4 &&
             dtype_is(bd.attribute_type.dtype, kDLFloat, 64, 16)) ||
            (sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f &&
             dtype_is(bd.attribute_type.dtype, kDLUInt, 8, 56)) ||
            (sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT3x3f &&
             dtype_is(bd.attribute_type.dtype, kDLUInt, 8, 64));
        if (!expected_binding_dtype) {
            set_err("ovrtx_write_attribute: binding dtype does not match the transform semantic");
            return bad;
        }
        const DLTensor* tv = data_array->tensors;
        const uint64_t tc = data_array->tensor_count;
        if (!tv || tc == 0) { set_err("ovrtx_write_attribute: xform buffer empty"); return bad; }
        if (tc != 1) {
            set_err("ovrtx_write_attribute: scalar transforms require one packed tensor");
            return bad;
        }
        std::vector<size_t> sizes(tc);
        for (uint64_t i = 0; i < tc; ++i) {
            if (!validate_cpu_tensor(tv[i], "ovrtx_write_attribute", &sizes[i])) return bad;
            // Layout-compatible acceptance (the measured official shape): the
            // element code/bits must match the semantic; the component count
            // may live in dtype.lanes OR in trailing shape dims (numpy sends
            // shape (N,4,4) with lanes=1, warp sends shape (N,) with
            // lanes=16). The byte-size check below enforces the exact fold.
            const bool expected_dtype =
                (sem == OVRTX_SEMANTIC_XFORM_MAT4x4 &&
                 tv[i].dtype.code == kDLFloat && tv[i].dtype.bits == 64) ||
                (sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f &&
                 tv[i].dtype.code == kDLUInt && tv[i].dtype.bits == 8) ||
                (sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT3x3f &&
                 tv[i].dtype.code == kDLUInt && tv[i].dtype.bits == 8);
            if (!expected_dtype) {
                set_err("ovrtx_write_attribute: tensor dtype does not match the transform semantic");
                return bad;
            }
        }
        if (paths.size() > std::numeric_limits<size_t>::max() / esz ||
            sizes[0] != paths.size() * esz) {
            set_err("ovrtx_write_attribute: xform tensor size must match the prim binding");
            return bad;
        }
        for (size_t i = 0; i < paths.size(); ++i) {
            if (!want_write(i, paths[i])) continue;
            const uint8_t* eptr = tensor_base(tv[0]) + i * esz;
            if (!eptr) { set_err("ovrtx_write_attribute: xform tensor layout"); return bad; }
            double m[16];
            if (sem == OVRTX_SEMANTIC_XFORM_MAT4x4) compose_mat4x4(eptr, m);
            else if (sem == OVRTX_SEMANTIC_XFORM_POS3d_ROT4f_SCALE3f) compose_pos_rot_scale(eptr, m);
            else compose_pos_rot3x3(eptr, m);
            if (be_set_local_xform(be, paths[i].c_str(), m) != 0) {
                set_err(std::string("ovrtx_write_attribute: ") + be_last_error());
                return bad;
            }
            // Native type registry (finding 44): the store holds the COMPOSED
            // double[16] matrix regardless of the transform input semantic.
            DLDataType mat{};
            mat.code = kDLFloat;
            mat.bits = 64;
            mat.lanes = 16;
            instance->record_native_type(paths[i], be_attr, mat, false, OVRTX_SEMANTIC_NONE);
        }
        return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    }

    // ── Token / path string semantics (values are ovx_string_t, 16 bytes) ──
    // CONTRACT-BACKLOG round: the strings are INTERNED into the renderer's
    // path dictionary and stored as u64 id columns (TOKEN_ID /
    // RELATIONSHIP_PATH_ID) — the official 0.1 payload shape population
    // authors, which is what the official reads hand back (raw ids resolved
    // by the caller through the path dictionary). Multi-string arrays store
    // one ragged u64 row per prim, so multi-token arrays are first-class.
    if (sem == OVRTX_SEMANTIC_TOKEN_STRING || sem == OVRTX_SEMANTIC_PATH_STRING) {
        if (!dtype_is(bd.attribute_type.dtype, kDLUInt, 128, 1)) {
            set_err("ovrtx_write_attribute: string bindings must use ovx_string_t dtype");
            return bad;
        }
        path_dictionary_instance_t* dict = renderer_path_dictionary(instance);
        if (!dict || !dict->vtable) {
            set_err("ovrtx_write_attribute: the renderer has no path dictionary");
            return bad;
        }
        const DLTensor* tv = data_array->tensors;
        const uint64_t tc = data_array->tensor_count;
        if (!tv || tc == 0) { set_err("ovrtx_write_attribute: string buffer empty"); return bad; }
        if ((is_array && tc != paths.size()) || (!is_array && tc != 1)) {
            set_err(is_array
                        ? "ovrtx_write_attribute: string arrays require one tensor per prim"
                        : "ovrtx_write_attribute: scalar string attributes require one packed tensor");
            return bad;
        }
        std::vector<size_t> sizes(tc);
        for (uint64_t i = 0; i < tc; ++i) {
            if (!validate_cpu_tensor(tv[i], "ovrtx_write_attribute", &sizes[i])) return bad;
            if (!dtype_is(tv[i].dtype, kDLUInt, 128, 1)) {
                set_err("ovrtx_write_attribute: string tensors must contain ovx_string_t elements");
                return bad;
            }
            if (sizes[i] % sizeof(ovx_string_t) != 0) {
                set_err("ovrtx_write_attribute: string tensor layout");
                return bad;
            }
        }
        if (!is_array &&
            (paths.size() > std::numeric_limits<size_t>::max() / sizeof(ovx_string_t) ||
             sizes[0] != paths.size() * sizeof(ovx_string_t))) {
            set_err("ovrtx_write_attribute: string tensor size must match the prim binding");
            return bad;
        }
        const bool token_kind = sem == OVRTX_SEMANTIC_TOKEN_STRING;
        auto intern_one = [&](const ovx_string_t& value, uint64_t* out_id) -> bool {
            if (!validate_string_repr(value, "ovrtx_write_attribute", "string value",
                                      token_kind, true)) {
                return false;
            }
            if (token_kind) {
                ovx_token_t token = OVX_INVALID_TOKEN;
                if (dict->vtable->create_tokens_from_strings(dict->context, &value, 1,
                                                             &token).status != OVX_API_SUCCESS ||
                    token == OVX_INVALID_TOKEN) {
                    set_err("ovrtx_write_attribute: failed to intern a token string");
                    return false;
                }
                *out_id = token.raw_id;
                return true;
            }
            ovx_primpath_t path_id{};
            if (dict->vtable->create_paths_from_strings(dict->context, &value, 1,
                                                        &path_id).status != OVX_API_SUCCESS ||
                path_id == OVX_INVALID_PRIMPATH) {
                set_err("ovrtx_write_attribute: failed to intern a prim path string");
                return false;
            }
            *out_id = path_id.raw_id;
            return true;
        };
        const int be_sem = token_kind ? BE_SEM_TOKEN_ID : BE_SEM_PATH_ID;
        DLDataType id_dtype{};
        id_dtype.code = kDLUInt;
        id_dtype.bits = 64;
        id_dtype.lanes = 1;
        for (size_t i = 0; i < paths.size(); ++i) {
            if (!want_write(i, paths[i])) continue;
            std::vector<uint64_t> ids;
            if (is_array) {
                const size_t n = sizes[i] / sizeof(ovx_string_t);
                const uint8_t* base = tensor_base(tv[i]);
                if (!base && n != 0) { set_err("ovrtx_write_attribute: string tensor layout"); return bad; }
                ids.resize(n);
                for (size_t k = 0; k < n; ++k) {
                    ovx_string_t value{};
                    std::memcpy(&value, base + k * sizeof(ovx_string_t), sizeof(value));
                    if (!intern_one(value, &ids[k])) return bad;
                }
            } else {
                const uint8_t* value_bytes = tensor_base(tv[0]) + i * sizeof(ovx_string_t);
                ovx_string_t value{};
                std::memcpy(&value, value_bytes, sizeof(value));
                ids.resize(1);
                if (!intern_one(value, &ids[0])) return bad;
            }
            if (be_write_typed(be, paths[i].c_str(), be_attr.c_str(),
                               reinterpret_cast<const uint8_t*>(ids.data()),
                               ids.size() * sizeof(uint64_t), kDLUInt, 64, 1,
                               is_array ? 1 : 0, be_sem) != 0) {
                set_err(std::string("ovrtx_write_attribute: ") + be_last_error());
                return bad;
            }
            // Native type: the stored column is u64 ids; no-hint reads hand
            // the raw ids back (official shape — resolve via the dictionary).
            instance->record_native_type(
                paths[i], be_attr, id_dtype, is_array,
                token_kind ? OVRTX_SEMANTIC_TOKEN_ID : OVRTX_SEMANTIC_PATH_ID);
        }
        return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    }

    // ── omni:xform via the dtype/shape API (semantic NONE) ──
    // The official python binds transforms as dtype="float64", shape=(4,4)
    // (binding dtype float64 x16, semantic NONE). The transform column MUST
    // go through the transform seam — a raw byte write would bypass
    // Official OVStage's omni:xform contract.
    if (be_attr == "omni:xform" && sem == OVRTX_SEMANTIC_NONE) {
        if (is_array) {
            set_err("ovrtx_write_attribute: omni:xform must be a scalar binding");
            return bad;
        }
        size_t binding_bytes = 0;
        if (bd.attribute_type.dtype.code != kDLFloat || bd.attribute_type.dtype.bits != 64 ||
            !dtype_element_bytes(bd.attribute_type.dtype, &binding_bytes) ||
            binding_bytes != 16 * sizeof(double)) {
            set_err("ovrtx_write_attribute: omni:xform requires a float64 binding "
                    "with 16 components per prim");
            return bad;
        }
        const DLTensor* tv = data_array->tensors;
        const uint64_t tc = data_array->tensor_count;
        if (!tv || tc == 0) { set_err("ovrtx_write_attribute: xform buffer empty"); return bad; }
        if (tc != 1) {
            set_err("ovrtx_write_attribute: scalar transforms require one packed tensor");
            return bad;
        }
        size_t total = 0;
        if (!validate_cpu_tensor(tv[0], "ovrtx_write_attribute", &total)) return bad;
        if (tv[0].dtype.code != kDLFloat || tv[0].dtype.bits != 64) {
            set_err("ovrtx_write_attribute: tensor dtype does not match the binding dtype");
            return bad;
        }
        if (paths.size() > std::numeric_limits<size_t>::max() / (16 * sizeof(double)) ||
            total != paths.size() * 16 * sizeof(double)) {
            set_err("ovrtx_write_attribute: xform tensor size must match the prim binding");
            return bad;
        }
        for (size_t i = 0; i < paths.size(); ++i) {
            if (!want_write(i, paths[i])) continue;
            const uint8_t* eptr = tensor_base(tv[0]) + i * 16 * sizeof(double);
            double m[16];
            compose_mat4x4(eptr, m);
            if (be_set_local_xform(be, paths[i].c_str(), m) != 0) {
                set_err(std::string("ovrtx_write_attribute: ") + be_last_error());
                return bad;
            }
            DLDataType mat{};
            mat.code = kDLFloat;
            mat.bits = 64;
            mat.lanes = 16;
            instance->record_native_type(paths[i], be_attr, mat, false, OVRTX_SEMANTIC_NONE);
        }
        return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    }

    // ── omni:resetXformStack (bool, semantic NONE) ──
    if (be_attr == "omni:resetXformStack") {
        // Both the DLPack bool dtype (kDLBool, what numpy/warp bools export)
        // and plain uint8 flags are accepted — one byte per prim either way.
        auto is_bool8 = [](const DLDataType& dt) {
            return (dt.code == kDLUInt || dt.code == kDLBool) && dt.bits == 8 &&
                   dt.lanes == 1;
        };
        if (sem != OVRTX_SEMANTIC_NONE || is_array ||
            !is_bool8(bd.attribute_type.dtype)) {
            set_err("ovrtx_write_attribute: resetXformStack requires a scalar uint8 binding");
            return bad;
        }
        const DLTensor* tv = data_array->tensors;
        const uint64_t tc = data_array->tensor_count;
        if (!tv || tc == 0) { set_err("ovrtx_write_attribute: bool buffer empty"); return bad; }
        if (tc != 1) {
            set_err("ovrtx_write_attribute: scalar bool attributes require one packed tensor");
            return bad;
        }
        std::vector<size_t> sizes(tc);
        for (uint64_t i = 0; i < tc; ++i) {
            if (!validate_cpu_tensor(tv[i], "ovrtx_write_attribute", &sizes[i])) return bad;
            if (!is_bool8(tv[i].dtype)) {
                set_err("ovrtx_write_attribute: resetXformStack tensors must be uint8");
                return bad;
            }
        }
        if (sizes[0] != paths.size()) {
            set_err("ovrtx_write_attribute: bool tensor size must match the prim binding");
            return bad;
        }
        for (size_t i = 0; i < paths.size(); ++i) {
            if (!want_write(i, paths[i])) continue;
            const uint8_t* base = tensor_base(tv[0]) + i;
            int v = base ? (base[0] != 0) : 0;
            if (be_write_bool(be, paths[i].c_str(), be_attr.c_str(), v) != 0) {
                set_err(std::string("ovrtx_write_attribute: ") + be_last_error());
                return bad;
            }
            instance->record_native_type(paths[i], be_attr, bd.attribute_type.dtype,
                                         false, OVRTX_SEMANTIC_NONE);
        }
        return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    }

    // ── Raw array / geometry attributes (raw per-prim byte payloads) ──
    {
        size_t binding_element_bytes = 0;
        if (!dtype_element_bytes(bd.attribute_type.dtype, &binding_element_bytes) ||
            (bd.attribute_type.dtype.bits % 8) != 0) {
            set_err("ovrtx_write_attribute: raw bindings require a byte-addressable dtype");
            return bad;
        }
        const DLTensor* tv = data_array->tensors;
        const uint64_t tc = data_array->tensor_count;
        if (!tv || tc == 0) { set_err("ovrtx_write_attribute: array buffer empty"); return bad; }
        if ((is_array && tc != paths.size()) || (!is_array && tc != 1)) {
            set_err(is_array
                        ? "ovrtx_write_attribute: array attributes require one tensor per prim"
                        : "ovrtx_write_attribute: scalar attributes require one packed tensor");
            return bad;
        }
        std::vector<size_t> sizes(tc);
        for (uint64_t i = 0; i < tc; ++i) {
            if (!validate_cpu_tensor(tv[i], "ovrtx_write_attribute", &sizes[i])) return bad;
            // Layout-compatible acceptance (the measured official shape): the
            // element code/bits must match the binding; the component count
            // may live in dtype.lanes OR in trailing shape dims (numpy sends
            // (N,3) float32 with lanes=1 against a float32 x3 binding). The
            // byte-size checks below enforce whole binding elements.
            if (tv[i].dtype.code != bd.attribute_type.dtype.code ||
                tv[i].dtype.bits != bd.attribute_type.dtype.bits) {
                set_err("ovrtx_write_attribute: tensor dtype does not match the binding dtype");
                return bad;
            }
            if (is_array && sizes[i] % binding_element_bytes != 0) {
                set_err("ovrtx_write_attribute: array tensor is not a whole number of "
                        "binding elements");
                return bad;
            }
        }
        if (!is_array &&
            (paths.size() > std::numeric_limits<size_t>::max() / binding_element_bytes ||
             sizes[0] != paths.size() * binding_element_bytes)) {
            set_err("ovrtx_write_attribute: scalar tensor size must match the prim binding");
            return bad;
        }
        // OVStage 0.2 stores asset values in the same official
        // (authored_id, resolved_id) uint64x2 form exposed by OVRTX.
        bool asset_write = false;
        if (!is_array && dtype_is(bd.attribute_type.dtype, kDLUInt, 64, 2)) {
            for (const std::string& p : paths) {
                uint8_t sc = 0, sb = 0;
                uint16_t sl = 0;
                int sa = 0, ss = BE_SEM_NONE;
                if (be_attr_type(be, p.c_str(), be_attr.c_str(), &sc, &sb, &sl,
                                 &sa, &ss) == 0) {
                    asset_write = ss == BE_SEM_ASSET;
                    break;
                }
            }
        }
        for (size_t i = 0; i < paths.size(); ++i) {
            if (!want_write(i, paths[i])) continue;
            const uint8_t* ptr = nullptr;
            size_t nb = 0;
            if (is_array) {
                ptr = tensor_base(tv[i]);
                nb = sizes[i];
            } else {
                ptr = tensor_base(tv[0]) + i * binding_element_bytes;
                nb = binding_element_bytes;
            }
            if (!ptr && nb != 0) { set_err("ovrtx_write_attribute: array tensor layout"); return bad; }
            if (asset_write) {
                if (be_write_typed(be, paths[i].c_str(), be_attr.c_str(),
                                   ptr, nb, kDLUInt, 64, 2, /*is_array=*/0,
                                   BE_SEM_ASSET) != 0) {
                    set_err(std::string("ovrtx_write_attribute: ") + be_last_error());
                    return bad;
                }
                // No registry record: the ASSET store semantic drives the
                // (token, resolved) read shape.
                continue;
            }
            if (creating && be_attr == "points" &&
                be_set_prim_type(be, paths[i].c_str(), "Mesh") != 0) {
                set_err(std::string("ovrtx_write_attribute: ") + be_last_error());
                return bad;
            }
            // Type- and shape-faithful store write: population-authored
            // columns are typed and scalar/ragged-strict; the engine refuses
            // an is_array mismatch, so the official write must land in the
            // column's real form (the tiled-rendering example's
            // inputs:diffuse_color_constant write is the canonical case).
            if (be_write_typed(be, paths[i].c_str(), be_attr.c_str(), ptr, nb,
                               bd.attribute_type.dtype.code,
                               bd.attribute_type.dtype.bits,
                               bd.attribute_type.dtype.lanes,
                               is_array ? 1 : 0, BE_SEM_NONE) != 0) {
                set_err(std::string("ovrtx_write_attribute: ") + be_last_error());
                return bad;
            }
            // Native type registry. Renderer-settings columns: a 32-bit
            // integer write records the SCHEMA type uint32 — the measured
            // official round-trip shape (oracle: int32 [17] written, uint32
            // [17] read back for omni:rtx:rtpt:maxBounces).
            DLDataType record_dtype = bd.attribute_type.dtype;
            if (settings_attr && record_dtype.code == kDLInt && record_dtype.bits == 32)
                record_dtype.code = kDLUInt;
            instance->record_native_type(paths[i], be_attr, record_dtype,
                                         is_array, OVRTX_SEMANTIC_NONE);
        }
        return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    }
    });
}

} // extern "C"
