// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// OVRTX lifecycle, configuration and stage attachment entry points.
#include "api/dispatch.h"

using namespace ovr::provider::api;

extern "C" {

// ── Version / lifecycle ──────────────────────────────────────────────────────

void ovrtx_get_version(uint32_t* out_major, uint32_t* out_minor, uint32_t* out_patch) {
    clear_err();
    if (out_major) *out_major = OVRTX_VERSION_MAJOR;
    if (out_minor) *out_minor = OVRTX_VERSION_MINOR;
    if (out_patch) *out_patch = OVRTX_VERSION_PATCH;
}

static ovrtx_ovgl::SchemaPaths g_schema_paths;

ovrtx_result_t ovrtx_register_schema_paths(const ovrtx_config_t* config) {
    clear_err();
    try {
        static std::mutex registration_mutex;
        static bool registered = false;
        std::lock_guard<std::mutex> lock(registration_mutex);
        const auto& paths = g_schema_paths.get(config);
        if (registered) return {OVRTX_API_SUCCESS};
        ovrtx_ovgl::prepare_pre_usd_environment(g_schema_paths.root(config));
        ovrtx_ovgl::append_environment_paths("OV_PXR_PLUGINPATH_2511", paths);
        const char* auto_register = std::getenv("OVRTX_PXR_SCHEMA_AUTO_REGISTER");
        if (auto_register && std::string(auto_register) == "1")
            ovrtx_ovgl::append_environment_paths("PXR_PLUGINPATH_NAME", paths);
        std::vector<const char*> pointers;
        for (const auto& path : paths) pointers.push_back(path.c_str());
        if (!pointers.empty() && be_register_schema_paths(pointers.data(), pointers.size()))
            throw std::runtime_error("OVStage rejected schema registration");
        registered = true;
    } catch (const std::exception& error) {
        // logging: allow fprintf - public schema API reports failure through warnings by contract.
        std::fprintf(stderr, "[ovrtx-gl] Schema registration: %s\n", error.what());
    } catch (...) {
        // logging: allow fprintf - public schema API always returns success, including allocation failure.
        std::fprintf(stderr, "[ovrtx-gl] Schema registration failed.\n");
    }
    clear_err();
    return {OVRTX_API_SUCCESS};
}

size_t ovrtx_get_usd_plugin_path_count(const ovrtx_config_t* config) {
    return ovrtx_get_usd_plugin_paths(config, nullptr, 0);
}

size_t ovrtx_get_usd_plugin_paths(const ovrtx_config_t* config,
                                  ovx_string_t* out_paths, size_t capacity) {
    return guard_c_api("ovrtx_get_usd_plugin_paths", size_t{0}, [&]() -> size_t {
        clear_err();
        const auto& paths = g_schema_paths.get(config);
        if (out_paths)
            for (size_t i = 0; i < std::min(paths.size(), capacity); ++i) out_paths[i] = ovx_of(paths[i]);
        return paths.size();
    });
}

ovrtx_result_t ovrtx_initialize(const ovrtx_config_t* config) {
    return guard_c_api("ovrtx_initialize", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        PortableConfig parsed;
        if (!parse_portable_config(config, "ovrtx_initialize", &parsed))
            return ovrtx_result_t{OVRTX_API_ERROR};
        (void)ovrtx_register_schema_paths(config);
        std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
        if (g_system_config_valid && !compatible_config(g_system_config, parsed)) {
            set_err("ovrtx_initialize: config does not match the active ovrtx system");
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        if (!parsed.log_level.empty() &&
            be_set_log_level(parsed.log_level.c_str()) != 0) {
            set_err(std::string("ovrtx_initialize: ") + be_last_error());
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        be_set_log_forwarder(deliver_gl_log_line, nullptr);
        if (!parsed.log_file_path.empty()) {
            // Cache for the first renderer creation (first init wins for the
            // load cycle — official s_initLogFilePath semantics).
            std::lock_guard<std::mutex> log_lock(g_log_mutex);
            if (g_init_log_file_path.empty())
                g_init_log_file_path = parsed.log_file_path;
        }
        if (!g_system_config_valid) {
            g_system_config = parsed;
            g_system_config_valid = true;
        }
        ++g_init_refcount;
        return ovrtx_result_t{OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_shutdown() {
    clear_err();
    std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
    if (g_init_refcount == 0) {
        set_err("ovrtx_shutdown: ovrtx system not initialized");
        return {OVRTX_API_ERROR};
    }
    --g_init_refcount;
    clear_system_config_if_unused();
    return {OVRTX_API_SUCCESS};
}

ovrtx_result_t provider_create_renderer(const ovrtx_config_t* config,
                                     ovrtx_renderer_t** out_renderer) {
    if (out_renderer) *out_renderer = nullptr;
    return guard_c_api("provider_create_renderer", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
        clear_err();
        if (!out_renderer) {
            set_err("provider_create_renderer: out_renderer is null");
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        PortableConfig parsed;
        if (!parse_portable_config(config, "provider_create_renderer", &parsed))
            return ovrtx_result_t{OVRTX_API_ERROR};
        (void)ovrtx_register_schema_paths(config);

        std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
        if (g_system_config_valid && !compatible_config(g_system_config, parsed)) {
            set_err("provider_create_renderer: config does not match the active ovrtx system");
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        std::unique_ptr<ovrtx_renderer_t> inst(new (std::nothrow) ovrtx_renderer_t());
        if (!inst) {
            set_err("provider_create_renderer: renderer allocation failed");
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        // Apply the log level BEFORE be_create: the EGL/GL context build emits
        // the device-discovery chatter this threshold gates (finding 45).
        if (!parsed.log_level.empty() &&
            be_set_log_level(parsed.log_level.c_str()) != 0) {
            set_err(std::string("provider_create_renderer: ") + be_last_error());
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        be_set_log_forwarder(deliver_gl_log_line, nullptr);
        // Official log_file_path semantics: applied when the first renderer
        // is created; the renderer-time value wins over the init-time cache.
        if (!open_log_file_sink(parsed.log_file_path, "provider_create_renderer"))
            return ovrtx_result_t{OVRTX_API_ERROR};
        inst->sync_mode = parsed.sync_mode;
        inst->be = be_create("ovrtx_ovgl");
        if (!inst->be) {
            set_err(std::string("provider_create_renderer: ") + be_last_error());
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        // Selection-outline configuration (init-time-only per official docs;
        // honored by the backend's edge-highlight overlay + pick passes).
        if (be_set_selection_config(inst->be, parsed.selection_outline_enabled ? 1 : 0,
                                    static_cast<int>(parsed.selection_outline_width),
                                    static_cast<int>(parsed.selection_fill_mode)) != 0) {
            (void)be_destroy(inst->be);
            inst->be = nullptr;
            set_err("provider_create_renderer: selection configuration failed");
            return ovrtx_result_t{OVRTX_API_ERROR};
        }
        if (!g_system_config_valid) {
            g_system_config = parsed;
            g_system_config_valid = true;
        }
        ++g_renderer_count;
        *out_renderer = inst.release();
        return ovrtx_result_t{OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t provider_destroy_renderer(ovrtx_renderer_t* renderer) {
    return guard_c_api("provider_destroy_renderer", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer) {
            set_err("provider_destroy_renderer: renderer is null");
            return {OVRTX_API_ERROR};
        }
        std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
        if (g_renderer_count == 0) {
            set_err("provider_destroy_renderer: renderer refcount underflow");
            return {OVRTX_API_ERROR};
        }
        if (renderer->attached) {
            set_err("provider_destroy_renderer: detach the borrowed ovstage before destroying the renderer");
            return {OVRTX_API_ERROR};
        }
        /* Do not retire status ownership, the renderer count, or the pinned
         * system configuration until every lower layer has actually gone
         * away. OVGL teardown can fail before deleting anything when its GL
         * context cannot be made current; retaining the full object graph
         * makes that failure retryable. */
        // Unreleased query results still hold refcounted prim-path lists in
        // the process-shared dictionary; drop those references before the
        // backend goes away.
        if (renderer->be) {
            path_dictionary_instance_t* dict = renderer_path_dictionary(renderer);
            if (dict) {
                for (const auto& query : renderer->queries)
                    for (const QueryResultStore::Group& g : query.second->groups)
                        if (g.prim_list != OVX_INVALID_PRIMPATH_LIST)
                            (void)path_dictionary_release_path_list_reference(dict, g.prim_list);
            }
            renderer->queries.clear();
        }
        if (renderer->be && be_destroy(renderer->be) != 0) {
            set_err(std::string("provider_destroy_renderer: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        renderer->be = nullptr;
        for (const auto& active : renderer->active_op_statuses) {
            const auto owner = g_active_status_owners.find(active.first);
            if (owner != g_active_status_owners.end() && owner->second == renderer)
                g_active_status_owners.erase(owner);
        }
        delete renderer;
        --g_renderer_count;
        clear_system_config_if_unused();
        return {OVRTX_API_SUCCESS};
    });
}

// ── Attach family (ovrtx 0.5) ────────────────────────────────────────────────

// The stage must be created by the released OVStage 0.4 library (its shared or
// static loader, including the ovstage Python wheel). A stage whose data-plane
// vtable is wrapped, interposed or owned by another module, or that comes from
// an earlier 0.4.0 runtime, is refused with "does not come from the released
// OVStage 0.4 runtime" before any call through it (stage/runtime_abi.cpp).
ovrtx_result_t ovrtx_attach_ovstage(ovrtx_renderer_t* renderer,
                                    ovstage_instance_t* stage) {
    return guard_c_api("ovrtx_attach_ovstage", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_attach_ovstage: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (!stage) {
            set_err("ovrtx_attach_ovstage: stage is invalid");
            return {OVRTX_API_ERROR};
        }
        if (renderer->attached) {
            set_err("ovrtx_attach_ovstage: renderer is already attached to an ovstage");
            return {OVRTX_API_ERROR};
        }
        std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
        if (!g_attachment_registry.claim(stage, renderer)) {
            set_err("ovrtx_attach_ovstage: stage is already attached to another ovrtx renderer");
            return {OVRTX_API_ERROR};
        }
        char err[512] = {0};
        if (be_attach_external_stage(renderer->be, stage, err, sizeof(err)) != 0) {
            (void)g_attachment_registry.release(stage, renderer);
            set_err(std::string("ovrtx_attach_ovstage: ") + err);
            return {OVRTX_API_ERROR};
        }
        renderer->attached = true;
        renderer->attached_stage = stage;
        return {OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_detach_ovstage(ovrtx_renderer_t* renderer) {
    return guard_c_api("ovrtx_detach_ovstage", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!renderer || !renderer->be) {
            set_err("ovrtx_detach_ovstage: null renderer");
            return {OVRTX_API_ERROR};
        }
        if (!renderer->attached) {
            set_err("ovrtx_detach_ovstage: renderer is not attached to an ovstage");
            return {OVRTX_API_ERROR};
        }
        std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
        if (!g_attachment_registry.owns(renderer->attached_stage, renderer)) {
            set_err("ovrtx_detach_ovstage: internal attachment ownership is inconsistent");
            return {OVRTX_API_ERROR};
        }
        if (be_detach_external_stage(renderer->be) != 0) {
            set_err(std::string("ovrtx_detach_ovstage: ") + be_last_error());
            return {OVRTX_API_ERROR};
        }
        if (!g_attachment_registry.release(renderer->attached_stage, renderer)) {
            set_err("ovrtx_detach_ovstage: failed to release attachment ownership");
            return {OVRTX_API_ERROR};
        }
        renderer->attached = false;
        renderer->attached_stage = nullptr;
        return {OVRTX_API_SUCCESS};
    });
}

ovrtx_enqueue_result_t ovrtx_update_from_stage(ovrtx_renderer_t* renderer,
                                               ovstage_ordinal_t stage_ordinal) {
    clear_err();
    if (!renderer || !renderer->be) {
        set_err("ovrtx_update_from_stage: null renderer");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (!renderer->attached) {
        set_err("ovrtx_update_from_stage: no stage is attached");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    char err[512]{};
    if (be_update_external_stage(renderer->be, stage_ordinal,
                                 err, sizeof(err)) != 0) {
        set_err(std::string("ovrtx_update_from_stage: ") + err);
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    // Borrow semantics remain intact: this only invalidates the cached pull.
    // The next step performs the read and mirror rebuild at the caller's
    // selected committed ordinal.
    return {OVRTX_API_SUCCESS, renderer->next_op()};
}

// ── Adapter extension: camera side-channel (repo-ext, not part of the ovrtx
// ABI). Legacy (detached) lane only: ovgl fails closed without a camera and
// the legacy lane has no Camera prim to resolve. While attached, the camera
// derives from the stage's Camera prim + render-product binding and this side
// channel is refused.
/* The ovgl renderer behind this bridge, as an opaque pointer, or NULL.
 *
 * The one use this exists for: attaching ovgl_render_driver
 * (ovgl/ovgl_render_driver.h) to the SAME renderer the bridge renders
 * through, so frame production runs on a C++ thread rather than the host's.
 * Borrowed, never owned -- the bridge still creates and destroys it, and a
 * driver MUST be stopped before provider_destroy_renderer.
 *
 * Deliberately typed void* rather than ovgl_renderer_t*: ovrtx's public
 * header is backend-agnostic and must not grow an ovgl type. Callers that
 * know they are on the ovgl backend cast it back. */
// ── Stage building ───────────────────────────────────────────────────────────

ovrtx_enqueue_result_t ovrtx_reset_stage(ovrtx_renderer_t* instance) {
    return guard_c_api("ovrtx_reset_stage",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
        clear_err();
        OVRTX_OVGL_WARN_DEPRECATED(
            "ovrtx_reset_stage",
            "Use ovstage_population_reset_usd followed by ovstage_population_apply_usd_changes.");
        if (!instance || !instance->be) {
            set_err("ovrtx_reset_stage: null renderer");
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        if (attached_reject(instance, "ovrtx_reset_stage"))
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        if (be_reset_stage(instance->be) != 0) {
            set_err(std::string("ovrtx_reset_stage: ") + be_last_error());
            return ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        // The stage is empty again: forget the write-time native types
        // (finding 44) so a stale record cannot type a future re-write.
        instance->native_types.clear();
        return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_enqueue_result_t ovrtx_reset(ovrtx_renderer_t* instance, double time) {
    clear_err();
    if (!instance) {
        set_err("ovrtx_reset: null renderer");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (!std::isfinite(time) || time < 0.0) {
        set_err("ovrtx_reset: simulation time must be finite and non-negative");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    ovrtx_ovgl_cadence::CompensatedClock reset_clock;
    const ovrtx_ovgl_cadence::ClockError clock_error =
        reset_clock.reset(time);
    if (clock_error != ovrtx_ovgl_cadence::ClockError::kNone) {
        set_err("ovrtx_reset: simulation time is outside the portable "
                "integer-nanosecond timeline");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    if (instance->be && be_reset_sensor_history(instance->be) != 0) {
        set_err("ovrtx_reset: failed to discard sensor history");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    instance->simulation_clock = reset_clock;
    return {OVRTX_API_SUCCESS, instance->next_op()};
}

// ── Attribute write (THE core) ───────────────────────────────────────────────



// ── Attribute read ───────────────────────────────────────────────────────────







ovrtx_result_t ovrtx_get_path_dictionary(ovrtx_renderer_t* instance,
                                         path_dictionary_instance_t* out) {
    clear_err();
    if (out) std::memset(out, 0, sizeof(*out));
    if (!instance || !instance->be || !out) {
        set_err("ovrtx_get_path_dictionary: null argument");
        return {OVRTX_API_ERROR};
    }
    // The backend's process-shared dictionary, exposed as the official
    // {vtable, context} bundle (both header copies are byte-identical).
    // Query name tokens, group prim lists, and pick-hit path ids all resolve
    // through it. Valid for the renderer's lifetime.
    path_dictionary_instance_t* dict = renderer_path_dictionary(instance);
    if (!dict) {
        set_err("ovrtx_get_path_dictionary: the renderer has no path dictionary");
        return {OVRTX_API_ERROR};
    }
    *out = *dict;
    return {OVRTX_API_SUCCESS};
}

ovrtx_result_t ovrtx_query_op_status(ovrtx_renderer_t* instance, ovrtx_op_id_t op_id,
                                     ovrtx_op_status_t* out) {
    return guard_c_api("ovrtx_query_op_status", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
        clear_err();
        if (!out) {
            set_err("ovrtx_query_op_status: invalid renderer, output, or operation id");
            return {OVRTX_API_ERROR};
        }
        std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
        /* Reject an outstanding result before validating the renderer or new
         * operation id. The pointer may belong to another renderer, and an
         * invalid-query memset would otherwise poison its required release. */
        if (g_active_status_owners.count(out) != 0) {
            set_err("ovrtx_query_op_status: output status has not been released");
            return {OVRTX_API_ERROR};
        }
        if (!instance || op_id == OVRTX_INVALID_OP_ID ||
            op_id.raw_id >= instance->op_counter) {
            if (out) std::memset(out, 0, sizeof(*out));
            set_err("ovrtx_query_op_status: invalid renderer, output, or operation id");
            return {OVRTX_API_ERROR};
        }
        std::memset(out, 0, sizeof(*out));
        g_active_status_owners.emplace(out, instance);
        try {
            instance->active_op_statuses.emplace(out, op_id);
        } catch (...) {
            g_active_status_owners.erase(out);
            throw;
        }
        out->op_id = op_id;
        out->state = OVRTX_EVENT_COMPLETED;
        out->progress = 1.0;
        out->counters = nullptr;
        out->counter_count = 0;
        return {OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_release_op_status(ovrtx_renderer_t* instance, ovrtx_op_status_t* status) {
    clear_err();
    if (!instance || !status) {
        set_err("ovrtx_release_op_status: invalid renderer or operation status");
        return {OVRTX_API_ERROR};
    }
    std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
    const auto owner = g_active_status_owners.find(status);
    const auto active = instance->active_op_statuses.find(status);
    if (active == instance->active_op_statuses.end() ||
        active->second != status->op_id ||
        owner == g_active_status_owners.end() || owner->second != instance) {
        set_err("ovrtx_release_op_status: operation status was not queried or was already released");
        return {OVRTX_API_ERROR};
    }
    instance->active_op_statuses.erase(active);
    g_active_status_owners.erase(owner);
    std::memset(status, 0, sizeof(*status));
    return {OVRTX_API_SUCCESS};
}

// ── Logging (0.4: process-global, tied to initialize/shutdown) ───────────────

ovrtx_result_t ovrtx_set_log_callback(ovx_log_severity_t severity,
                                      const ovx_string_t* channel_filter,
                                      ovx_log_callback_t callback,
                                      void* user_data) {
    return guard_c_api("ovrtx_set_log_callback", ovrtx_result_t{OVRTX_API_ERROR}, [&]() -> ovrtx_result_t {
    clear_err();
    const EnumStorage<ovx_log_severity_t> severity_value =
        enum_representation(&severity);
    if (severity_value < static_cast<EnumStorage<ovx_log_severity_t>>(
                             OVX_LOG_VERBOSE) ||
        severity_value > static_cast<EnumStorage<ovx_log_severity_t>>(
                             OVX_LOG_FATAL)) {
        set_err("ovrtx_set_log_callback: invalid log severity");
        return {OVRTX_API_ERROR};
    }
    if (channel_filter && !validate_string_repr(*channel_filter, "ovrtx_set_log_callback",
                                                "channel filter", true, true)) {
        return {OVRTX_API_ERROR};
    }
    // Validate + parse the RUST_LOG-style filter per the official grammar:
    // malformed entries error out and leave the previously installed state
    // unchanged (rules are collected locally and committed only on success).
    std::vector<std::pair<std::string, int>> rules;
    if (channel_filter && channel_filter->ptr && channel_filter->length) {
        const std::string filter = sv(*channel_filter);
        size_t pos = 0;
        while (pos <= filter.size()) {
            size_t comma = filter.find(',', pos);
            if (comma == std::string::npos) comma = filter.size();
            std::string entry = filter.substr(pos, comma - pos);
            // trim
            const size_t b = entry.find_first_not_of(" \t");
            const size_t e = entry.find_last_not_of(" \t");
            entry = (b == std::string::npos) ? std::string() : entry.substr(b, e - b + 1);
            if (!entry.empty()) {
                const size_t eq = entry.find('=');
                if (eq == std::string::npos || eq == 0) {
                    set_err("ovrtx_set_log_callback: malformed channel filter entry '" + entry + "'");
                    return {OVRTX_API_ERROR};
                }
                std::string level = entry.substr(eq + 1);
                const size_t lb = level.find_first_not_of(" \t");
                const size_t le = level.find_last_not_of(" \t");
                level = (lb == std::string::npos) ? std::string() : level.substr(lb, le - lb + 1);
                for (char& c : level) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                if (!valid_log_level(level)) {
                    set_err("ovrtx_set_log_callback: unknown level name '" + level + "'");
                    return {OVRTX_API_ERROR};
                }
                std::string chan = entry.substr(0, eq);
                const size_t ce = chan.find_last_not_of(" \t");
                chan = (ce == std::string::npos) ? std::string() : chan.substr(0, ce + 1);
                rules.emplace_back(std::move(chan), log_level_value(level));
            }
            pos = comma + 1;
            if (comma == filter.size()) break;
        }
    }
    std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
    if (g_init_refcount == 0 && g_renderer_count == 0) {
        set_err("ovrtx_set_log_callback: ovrtx system is not initialized");
        return {OVRTX_API_ERROR};
    }
    // Only one callback at a time; NULL disables delivery. gl_core log lines
    // reach the callback through the seam forwarder (extra E3), filtered by
    // the default severity threshold and the per-channel rules stored here.
    std::lock_guard<std::mutex> log_lock(g_log_mutex);
    g_log_callback = callback;
    g_log_user_data = user_data;
    g_log_default_threshold = static_cast<int>(severity_value);
    g_log_channel_rules = std::move(rules);
    return {OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_flush_log(ovrtx_timeout_t /*timeout*/) {
    clear_err();
    std::lock_guard<std::mutex> lock(g_lifecycle_mutex);
    if (g_init_refcount == 0 && g_renderer_count == 0) {
        set_err("ovrtx_flush_log: ovrtx system is not initialized");
        return {OVRTX_API_ERROR};
    }
    // No queued log-delivery work exists in this synchronous adapter.
    return {OVRTX_API_SUCCESS};
}

}  // extern "C"


namespace {
struct ConfigSnapshot {
  std::vector<ovrtx_config_entry_t> entries;
  std::vector<std::vector<uint8_t>> payloads;
  explicit ConfigSnapshot(const ovrtx_config_t *config) {
    if (!config || !config->entry_count)
      return;
    entries.assign(config->entries, config->entries + config->entry_count);
    payloads.resize(entries.size());
    for (size_t i = 0; i < entries.size(); ++i) {
      auto &entry = entries[i];
      if (entry.key_type == OVRTX_CONFIG_KEY_TYPE_STRING) {
        auto &value = entry.value.string_value;
        payloads[i].resize(value.length + 1);
        if (value.length)
          std::memcpy(payloads[i].data(), value.ptr, value.length);
        value.ptr = reinterpret_cast<const char *>(payloads[i].data());
      } else if (entry.key_type == OVRTX_CONFIG_KEY_TYPE_BLOB) {
        auto &value = entry.value.blob_value;
        payloads[i].resize(value.size);
        if (value.size)
          std::memcpy(payloads[i].data(), value.data, value.size);
        value.data = payloads[i].data();
      }
    }
  }
};
std::mutex configMutex;
std::map<const ovrtx_renderer_t *, std::unique_ptr<ConfigSnapshot>>
    rendererConfigs;
} // namespace
// The build names the backend's lite-tier ID (lite.vk, lite.wgpu, lite.mtl); builds that compile
// these sources without Lite's CMake report the tier alone.
#ifndef OVR_RENDERER_ID
#define OVR_RENDERER_ID "lite"
#endif
extern "C" const ovrtx_build_info_t *ovrtx_get_build_info() {
#define OVR_STRING_IMPL(value) #value
#define OVR_STRING(value) OVR_STRING_IMPL(value)
  static constexpr char identity[] = OVR_STRING(OVRTX_VERSION_MAJOR) "." OVR_STRING(
      OVRTX_VERSION_MINOR) "." OVR_STRING(OVRTX_VERSION_PATCH) "+" OVR_RENDERER_ID ".local";
#undef OVR_STRING
#undef OVR_STRING_IMPL
  // This development provider has no release build number or embedded Git ID.
  static const ovrtx_build_info_t info{sizeof(ovrtx_build_info_t),
                                       0,
                                       {identity, sizeof(identity) - 1},
                                       {},
                                       {},
                                       {}};
  return &info;
}
extern "C" ovrtx_result_t ovrtx_create_renderer(const ovrtx_config_t *config,
                                                ovrtx_renderer_t **out) {
  if (out)
    *out = nullptr;
  return guard_c_api(
      "ovrtx_create_renderer", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
        if (!out)
          throw std::invalid_argument("Null renderer output");
        PortableConfig parsed;
        if (!parse_portable_config(config, "ovrtx_create_renderer", &parsed))
          return ovrtx_result_t{OVRTX_API_ERROR};
        auto snapshot = std::make_unique<ConfigSnapshot>(config);
        auto result = provider_create_renderer(config, out);
        if (result.status != OVRTX_API_SUCCESS)
          return result;
        try {
          std::lock_guard lock(configMutex);
          rendererConfigs.emplace(*out, std::move(snapshot));
        } catch (...) {
          provider_destroy_renderer(*out);
          *out = nullptr;
          throw;
        }
        return result;
      });
}
extern "C" ovrtx_result_t ovrtx_get_config(const ovrtx_renderer_t *renderer,
                                           ovrtx_config_t *out) {
  if (out)
    *out = {};
  return guard_c_api(
      "ovrtx_get_config", ovrtx_result_t{OVRTX_API_ERROR}, [&]() {
        clear_err();
        if (!renderer || !out)
          throw std::invalid_argument("Null config readback argument");
        std::lock_guard lock(configMutex);
        auto found = rendererConfigs.find(renderer);
        if (found == rendererConfigs.end())
          throw std::invalid_argument("Unknown renderer");
        auto &entries = found->second->entries;
        *out = {entries.empty() ? nullptr : entries.data(), entries.size()};
        return ovrtx_result_t{OVRTX_API_SUCCESS};
      });
}
extern "C" ovrtx_result_t ovrtx_destroy_renderer(ovrtx_renderer_t *renderer) {
  return guard_c_api("ovrtx_destroy_renderer", ovrtx_result_t{OVRTX_API_ERROR},
                     [&]() {
                       auto result = provider_destroy_renderer(renderer);
                       if (result.status == OVRTX_API_SUCCESS) {
                         std::lock_guard lock(configMutex);
                         rendererConfigs.erase(renderer);
                       }
                       return result;
                     });
}
