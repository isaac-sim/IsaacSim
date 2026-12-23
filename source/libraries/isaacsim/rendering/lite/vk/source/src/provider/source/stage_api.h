// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "read_column.h"
#include <ovstage/ovstage.h>
#include <string>
#include <cstring>
#include "public_stage_paths.h"

namespace ovr::source {
inline thread_local std::string g_be_err;
inline void set_be_err(const std::string& message) { g_be_err = message; }
inline ovx_string_t to_ovx(const std::string& s) {
    ovx_string_t out{};
    out.ptr = s.c_str();
    out.length = s.size();
    return out;
}

inline ovx_string_t to_ovx_view(const char* s) {
    ovx_string_t out{};
    out.ptr = s;
    out.length = s ? std::strlen(s) : 0;
    return out;
}

inline bool inst_complete(ovstage_instance_t* inst, ovstage_enqueue_result_t enqueue,
                   const std::string& operation) {
    if (!inst || enqueue.status != OVSTAGE_OK || enqueue.op_index == OVSTAGE_INVALID_OP_ID) {
        set_be_err(operation + " enqueue failed");
        return false;
    }
    ovstage_op_wait_result_t wr{};
    const ovstage_api_status_t ws = ovstage_wait_op(inst, enqueue.op_index, OVSTAGE_TIMEOUT_INFINITE, &wr);
    // Free the op only once it is known to have completed.
    if (ws != OVSTAGE_OK && ws != OVSTAGE_ERROR_OP_FAILED) {
        set_be_err(operation + " wait failed");
        return false;
    }
    const bool failed = waited_operation_failed(ws, wr, enqueue.op_index);
    const ovstage_api_status_t rs = ovstage_release_op(inst, enqueue.op_index);
    if (failed) {
        set_be_err(operation + " wait failed");
        return false;
    }
    if (rs != OVSTAGE_OK) {
        set_be_err(operation + " op release failed");
        return false;
    }
    return true;
}

inline bool dict_token_string(path_dictionary_instance_t* dict, ovx_token_t tok, std::string* out) {
    if (!dict || !dict->vtable || !out || tok == OVX_INVALID_TOKEN) return false;
    ovx_string_t s{};
    if (dict->vtable->get_strings_from_tokens(dict->context, &tok, 1, &s).status != OVX_API_SUCCESS)
        return false;
    out->assign(s.ptr ? s.ptr : "", s.ptr ? s.length : 0);
    return true;
}

// Prim-path handle -> "/a/b/c" through a dictionary's vtable.
inline bool dict_path_string(path_dictionary_instance_t* dict, ovx_primpath_t path, std::string* out) {
    if (!out || path == OVX_INVALID_PRIMPATH) return false;
    std::string s = ovr::source::resolve_path(dict, path);
    if (s.empty()) return false;
    *out = std::move(s);
    return true;
}

// Payload columns (token, relationship and connection values) carry raw IDs.
inline bool dict_token_string(path_dictionary_instance_t* dict, uint64_t token, std::string* out) {
    return dict_token_string(dict, ovx_token_t{token}, out);
}
inline bool dict_path_string(path_dictionary_instance_t* dict, uint64_t path, std::string* out) {
    return dict_path_string(dict, ovx_primpath_t{path}, out);
}

inline size_t dl_elem_bytes(const DLDataType& dt) {
    const size_t bits = static_cast<size_t>(dt.bits) * static_cast<size_t>(dt.lanes);
    return (bits + 7) / 8;
}

inline bool tensor_total_bytes(const DLTensor& t, size_t* out) {
    size_t elems = 1;
    for (int i = 0; i < t.ndim; ++i) {
        if (!t.shape || t.shape[i] < 0) return false;
        elems *= static_cast<size_t>(t.shape[i]);
    }
    const size_t eb = dl_elem_bytes(t.dtype);
    if (eb == 0 && elems != 0) return false;
    *out = elems * eb;
    return true;
}

inline uint64_t load_u64_at(const uint8_t* p) {
    uint64_t v;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

} // namespace ovr::source
