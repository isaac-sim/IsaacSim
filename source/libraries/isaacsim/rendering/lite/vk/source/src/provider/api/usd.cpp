// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

using namespace ovr::provider::api;

extern "C" {
// ══════════════════════════════════════════════════════════════════════════════
// Deprecated USD-ingestion family (finding 43) — FUNCTIONAL over the official
// async ovstage_population_* ABI driven against the renderer's own stage
// (seam: be_usd_* / be_clone). Deprecation macros only announce the
// replacement; the behavioral contract stands, and CRenderApi's non-attached
// lane exercises every one of these. Attached mode keeps the ledgered
// borrow-mode rejection (t20-pinned); the warn-once deprecation lines are
// t40-pinned.
// ══════════════════════════════════════════════════════════════════════════════

extern "C++" {
namespace {

// Route one synchronously-executed deprecated USD op through the official
// error surface (extra E1). Async contract: the enqueue reports SUCCESS with
// a valid op id and an execution failure surfaces through ovrtx_wait_op's
// error_op_ids + ovrtx_get_last_op_error. Under OVRTX_CONFIG_SYNC_MODE the
// call itself returns OVRTX_API_ERROR (ovrtx_get_last_error carries the
// message) while a valid, waitable op id is still delivered
// (ovrtx_enqueue_result_t doc: "a valid operation index is still delivered
// and can be waited on (even though the operation has already failed)").
ovrtx_enqueue_result_t finish_usd_op(ovrtx_renderer_t* instance, int rc,
                                     const char* fn, const char* message) {
    const ovrtx_op_id_t op_id = instance->next_op();
    if (rc == 0) return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, op_id};
    const std::string full =
        std::string(fn) + ": " + (message && message[0] ? message : be_last_error());
    if (instance->sync_mode) {
        set_err(full);
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, op_id};
    }
    instance->pending_op_errors.emplace(op_id, full);
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, op_id};
}

}  // namespace
}  // extern "C++"

ovrtx_enqueue_result_t ovrtx_open_usd_from_file(ovrtx_renderer_t* instance,
                                                ovx_string_t file_name) {
    return guard_c_api("ovrtx_open_usd_from_file",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_open_usd_from_file",
        "Use ovstage_population_open_usd_from_file and render via ovrtx_attach_ovstage / "
        "provider_step_with_stage.");
    if (!instance || !instance->be) {
        set_err("ovrtx_open_usd_from_file: null renderer");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_open_usd_from_file"))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (!validate_string_repr(file_name, "ovrtx_open_usd_from_file", "file name",
                              false, true)) {
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    const std::string path = sv(file_name);
    char err[1024] = {0};
    const int rc = be_usd_open_file(instance->be, path.c_str(), err, sizeof(err));
    // "Resets the current stage to empty and then loads the given file": the
    // backend resets before loading, so the write-time type registry is stale
    // whether or not the load itself succeeded (finding 44).
    instance->native_types.clear();
    return finish_usd_op(instance, rc, "ovrtx_open_usd_from_file", err);
    });
}

ovrtx_enqueue_result_t ovrtx_open_usd_from_string(ovrtx_renderer_t* instance,
                                                  ovx_string_t root_layer_content) {
    return guard_c_api("ovrtx_open_usd_from_string",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_open_usd_from_string",
        "Use ovstage_population_open_usd_from_string and render via ovrtx_attach_ovstage / "
        "provider_step_with_stage.");
    if (!instance || !instance->be) {
        set_err("ovrtx_open_usd_from_string: null renderer");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_open_usd_from_string"))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (!validate_string_repr(root_layer_content, "ovrtx_open_usd_from_string",
                              "root layer content", false, true)) {
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    const std::string usda = sv(root_layer_content);
    char err[1024] = {0};
    const int rc = be_usd_open_string(instance->be, usda.c_str(), err, sizeof(err));
    instance->native_types.clear();  // stage reset + replaced (finding 44)
    return finish_usd_op(instance, rc, "ovrtx_open_usd_from_string", err);
    });
}

extern "C++" {
namespace {

// Shared body of the two add-reference entry points. Enqueue-time contract
// validation ("The prefix path must be an absolute prim path (starting with
// '/') and must not already exist", ovrtx.h) errors at the call; execution
// failures go through the async surface.
ovrtx_enqueue_result_t add_usd_reference_common(ovrtx_renderer_t* instance,
                                                ovx_string_t source,
                                                ovx_string_t prefix_path,
                                                ovrtx_usd_handle_t* out_handle,
                                                bool is_file, const char* fn) {
    clear_err();
    if (out_handle) *out_handle = {};
    if (!instance || !instance->be) {
        set_err(std::string(fn) + ": null renderer");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, fn))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (!validate_string_repr(source, fn, is_file ? "layer file" : "layer content",
                              false, true) ||
        !validate_string_repr(prefix_path, fn, "prefix path", false, true)) {
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    // Contract validation ("The prefix path must be an absolute prim path
    // (starting with '/') and must not already exist", ovrtx.h). MEASURED
    // official shape (2026-07-17 probe): a violation is an EXECUTION error —
    // the enqueue succeeds and the failure surfaces through ovrtx_wait_op —
    // so route it through the async surface, not an enqueue rejection.
    const std::string prefix = sv(prefix_path);
    if (prefix[0] != '/') {
        return finish_usd_op(instance, 1, fn,
                             "prefix path must be an absolute prim path starting with '/'");
    }
    if (prefix == "/" || be_prim_exists(instance->be, prefix.c_str())) {
        const std::string msg = "prefix path '" + prefix + "' already exists";
        return finish_usd_op(instance, 1, fn, msg.c_str());
    }
    const std::string src = sv(source);
    unsigned long long handle = 0;
    char err[1024] = {0};
    const int rc =
        is_file ? be_usd_add_ref_file(instance->be, src.c_str(), prefix.c_str(),
                                      &handle, err, sizeof(err))
                : be_usd_add_ref_string(instance->be, src.c_str(), prefix.c_str(),
                                        &handle, err, sizeof(err));
    if (rc == 0 && out_handle)
        *out_handle = static_cast<ovrtx_usd_handle_t>(handle);
    return finish_usd_op(instance, rc, fn, err);
}

}  // namespace
}  // extern "C++"

ovrtx_enqueue_result_t ovrtx_add_usd_reference_from_file(ovrtx_renderer_t* instance,
                                                         ovx_string_t layer_file,
                                                         ovx_string_t prefix_path,
                                                         ovrtx_usd_handle_t* out_handle) {
    return guard_c_api("ovrtx_add_usd_reference_from_file",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_add_usd_reference_from_file",
        "Use ovstage_population_add_usd_reference_from_file followed by "
        "ovstage_population_apply_usd_changes.");
    return add_usd_reference_common(instance, layer_file, prefix_path, out_handle,
                                    /*is_file=*/true,
                                    "ovrtx_add_usd_reference_from_file");
    });
}

ovrtx_enqueue_result_t ovrtx_add_usd_reference_from_string(ovrtx_renderer_t* instance,
                                                           ovx_string_t layer_content,
                                                           ovx_string_t prefix_path,
                                                           ovrtx_usd_handle_t* out_handle) {
    return guard_c_api("ovrtx_add_usd_reference_from_string",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_add_usd_reference_from_string",
        "Use ovstage_population_add_usd_reference_from_string followed by "
        "ovstage_population_apply_usd_changes.");
    return add_usd_reference_common(instance, layer_content, prefix_path, out_handle,
                                    /*is_file=*/false,
                                    "ovrtx_add_usd_reference_from_string");
    });
}

ovrtx_enqueue_result_t ovrtx_remove_usd(ovrtx_renderer_t* instance, ovrtx_usd_handle_t h) {
    return guard_c_api("ovrtx_remove_usd",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_remove_usd",
        "Use ovstage_population_remove_usd_reference followed by "
        "ovstage_population_apply_usd_changes.");
    if (!instance || !instance->be) {
        set_err("ovrtx_remove_usd: null renderer");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_remove_usd"))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (h == OVRTX_INVALID_USD_HANDLE) {
        set_err("ovrtx_remove_usd: invalid USD reference handle");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    char err[1024] = {0};
    const int rc = be_usd_remove_ref(instance->be, h.raw_id, err, sizeof(err));
    return finish_usd_op(instance, rc, "ovrtx_remove_usd", err);
    });
}

ovrtx_enqueue_result_t ovrtx_clone_usd(ovrtx_renderer_t* instance, ovx_string_t src,
                                       const ovx_string_t* targets, size_t n) {
    return guard_c_api("ovrtx_clone_usd",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_clone_usd",
        "Use ovstage_clone on the attached ovstage instance, then advance the write floor and "
        "render via ovrtx_update_from_stage / provider_step_with_stage.");
    if (!instance || !instance->be) {
        set_err("ovrtx_clone_usd: null renderer");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_clone_usd"))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (!validate_string_repr(src, "ovrtx_clone_usd", "source path", false, true))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (!targets || n == 0) {
        set_err("ovrtx_clone_usd: at least one target path is required");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    std::vector<std::string> target_paths;
    target_paths.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        if (!validate_string_repr(targets[i], "ovrtx_clone_usd", "target path",
                                  false, true)) {
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        target_paths.push_back(sv(targets[i]));
    }
    std::vector<const char*> ctargets;
    ctargets.reserve(n);
    for (const std::string& t : target_paths) ctargets.push_back(t.c_str());
    const std::string source = sv(src);
    char err[1024] = {0};
    // Source-must-exist / targets-must-not-exist are execution semantics
    // enforced by ovstage_clone itself (NOT_FOUND / create-only rejection) —
    // surfaced through the async op error contract like the official engine.
    const int rc = be_clone(instance->be, source.c_str(), ctargets.data(),
                            ctargets.size(), err, sizeof(err));
    return finish_usd_op(instance, rc, "ovrtx_clone_usd", err);
    });
}

ovrtx_enqueue_result_t ovrtx_update_stage_from_usd_time(ovrtx_renderer_t* instance, double t) {
    return guard_c_api("ovrtx_update_stage_from_usd_time",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED("ovrtx_update_stage_from_usd_time",
                               "Use ovstage_population_apply_usd_time.");
    if (!instance || !instance->be) {
        set_err("ovrtx_update_stage_from_usd_time: null renderer");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (attached_reject(instance, "ovrtx_update_stage_from_usd_time"))
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    // `t` is SECONDS (measured official semantic — see be_usd_apply_time).
    // NaN is USD's Default() time and passes through; infinities are rejected
    // at enqueue.
    if (std::isinf(t)) {
        set_err("ovrtx_update_stage_from_usd_time: USD time must be finite or NaN (Default)");
        return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    char err[1024] = {0};
    const int rc = be_usd_apply_time(instance->be, t, err, sizeof(err));
    return finish_usd_op(instance, rc, "ovrtx_update_stage_from_usd_time", err);
    });
}










} // extern C
