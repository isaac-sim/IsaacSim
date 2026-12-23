// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene_sync.h"
#include "products.h"
#include "frame_layout.h"
#include "provider/source/rendering_population.h"

using namespace ovr::provider::stage;

extern "C" {
static int be_usd_open_common(be_ctx* be, const char* source, int is_file,
                              char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be || !be->stage) return 1;
    if (!source || !source[0]) return fail("USD source is empty");
    // "This resets the current stage to empty and then loads the given file
    // as the root sublayer" (ovrtx.h). Population's own replace only covers
    // population-mirrored prims, so legacy be_write_*-authored prims are
    // tombstoned through the existing reset machinery first.
    if (be_reset_stage(be) != 0)
        return fail(std::string("open: stage reset failed: ") + g_be_err);

    ovx_string_t sv = to_ovx_view(source);
    std::string perr;
    // Request stage units even for empty scenes, where depth and the grid
    // still need metersPerUnit and upAxis.
    const ovx_string_t stage_metadata[] = {
        to_ovx_view("metersPerUnit"),
        to_ovx_view("upAxis"),
    };
    auto desc = ovr::source::renderingPopulationDesc();
    desc.stage_metadata_paths = stage_metadata;
    desc.stage_metadata_path_count = sizeof(stage_metadata) / sizeof(stage_metadata[0]);
    const ovstage_population_enqueue_result_t er =
        is_file ? ovstage_population_open_usd_from_file_with_desc(
                      be->stage, sv, be->cur_ordinal, /*time=*/0.0, &desc, 1)
                : ovstage_population_open_usd_from_string_with_desc(
                      be->stage, sv, be->cur_ordinal, /*time=*/0.0, &desc, 1);
    const bool opened = pop_complete(
        be, er, is_file ? "open_usd_from_file" : "open_usd_from_string", &perr);
    // Population leaves the caller's ordinal open. Mark even a failed
    // operation dirty so a subsequent reset seals and accounts for any
    // partial writes before deleting them.
    be->stage_dirty = true;
    if (!opened) return fail(perr);
    be->populated = true;
    // Warm the prim/attr existence bookkeeping HERE, at open (a load cost),
    // instead of leaving it to be pulled lazily on the first write_attribute.
    // Membership acquisition retains names and connection dependencies without
    // copying geometry payloads. Complete it here so the first edit does not
    // unexpectedly pay the stage-wide discovery cost.
    if (!refresh_bookkeeping_if_dirty(be))
        return fail(std::string("open: bookkeeping warm failed: ") + g_be_err);
    return 0;
}

int be_usd_open_file(be_ctx* be, const char* path, char* err, size_t errlen) {
    return be_usd_open_common(be, path, /*is_file=*/1, err, errlen);
}

int be_usd_open_string(be_ctx* be, const char* usda, char* err, size_t errlen) {
    return be_usd_open_common(be, usda, /*is_file=*/0, err, errlen);
}

static int be_usd_add_ref_common(be_ctx* be, const char* source, const char* prefix,
                                 int is_file, unsigned long long* out_handle,
                                 char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (out_handle) *out_handle = 0;
    if (!be || !be->stage) return 1;
    if (!source || !source[0]) return fail("USD source is empty");
    if (!prefix || !prefix[0]) return fail("prefix path is empty");

    if (!be->populated) {
        // MEASURED official behavior (2026-07-17 probe): add-reference works
        // BEFORE any open (the official engine always holds a root stage).
        // The population engine requires an open first — bring up an empty
        // root layer to match.
        if (be_usd_open_common(be, "#usda 1.0\n", /*is_file=*/0, err, errlen) != 0)
            return 1;
    }

    ovstage_population_usd_reference_handle_t handle =
        OVSTAGE_POPULATION_INVALID_USD_REFERENCE_HANDLE;
    std::string perr;
    ovx_string_t src = to_ovx_view(source);
    ovx_string_t pfx = to_ovx_view(prefix);
    const ovstage_population_enqueue_result_t er =
        is_file ? ovstage_population_add_usd_reference_from_file(be->stage, src, pfx,
                                                                 &handle)
                : ovstage_population_add_usd_reference_from_string(be->stage, src, pfx,
                                                                   &handle);
    if (!pop_complete(be, er,
                      is_file ? "add_usd_reference_from_file"
                              : "add_usd_reference_from_string",
                      &perr))
        return fail(perr);
    // The add edits the USD source only; propagate the subtree into the
    // ovstage at a freshly-minted ordinal (the apply seals it — B2 floor
    // discipline), then advance past the seal.
    const bool applied = pop_complete(
        be, ovstage_population_apply_usd_changes(be->stage, be->cur_ordinal),
        "add_usd_reference apply", &perr);
    if (!applied) return fail(perr);
    be->stage_dirty = true;
    if (out_handle) *out_handle = handle.raw_id;
    return 0;
}

int be_usd_add_ref_file(be_ctx* be, const char* file, const char* prefix,
                        unsigned long long* out_handle, char* err, size_t errlen) {
    return be_usd_add_ref_common(be, file, prefix, /*is_file=*/1, out_handle, err, errlen);
}

int be_usd_add_ref_string(be_ctx* be, const char* usda, const char* prefix,
                          unsigned long long* out_handle, char* err, size_t errlen) {
    return be_usd_add_ref_common(be, usda, prefix, /*is_file=*/0, out_handle, err, errlen);
}

int be_usd_remove_ref(be_ctx* be, unsigned long long handle, char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be || !be->stage) return 1;
    std::string perr;
    if (!pop_complete(be,
                      ovstage_population_remove_usd_reference(
                          be->stage,
                          ovstage_population_usd_reference_handle_t{handle}),
                      "remove_usd_reference", &perr)) {
        // Official stale-handle shape (upstream NVBug 5953279 pin): a handle
        // invalidated by reset_stage reports "invalid or stale". Keep the
        // population engine's own detail after it.
        if (perr.find("unknown or already-removed") != std::string::npos)
            perr = "invalid or stale USD reference handle — " + perr;
        return fail(perr);
    }
    const bool applied = pop_complete(
        be, ovstage_population_apply_usd_changes(be->stage, be->cur_ordinal),
        "remove_usd_reference apply", &perr);
    if (!applied) return fail(perr);
    be->stage_dirty = true;
    return 0;
}

int be_usd_apply_time(be_ctx* be, double time_seconds, char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be || !be->stage) return 1;
    if (!be->populated) {
        // No USD is loaded: "update all time-sampled attributes" over an
        // empty stage is a success no-op — measured official behavior
        // (update_from_usd_time(0.0) succeeds before any open; CRenderApi's
        // detached loop calls this before every step).
        return 0;
    }
    // MEASURED contract (2026-07-17 official probe + the official python
    // wrapper doc "Stage time in **seconds** (not USD timecodes)"): despite
    // the C header's "USD time" wording, the official engine multiplies the
    // argument by the stage's timeCodesPerSecond — i.e. it IS seconds, the
    // exact semantic of ovstage_population_apply_usd_time. Pass through
    // unchanged: with tcps=10, update(10.0) sampled time code 100 on the
    // official engine. This direction is load-bearing; a /tcps inversion
    // would phase-shift every animation.
    std::string perr;
    const bool applied = pop_complete(
        be,
        ovstage_population_apply_usd_time(be->stage, be->cur_ordinal, time_seconds),
        "update_stage_from_usd_time", &perr);
    if (!applied) return fail(perr);
    be->stage_dirty = true;
    return 0;
}

int be_clone(be_ctx* be, const char* src, const char* const* targets, size_t n,
             char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be || !be->stage) return 1;
    if (!src || !src[0]) return fail("clone source path is empty");
    if (!targets || n == 0) return fail("clone target list is empty");
    // MEASURED official tolerance (2026-07-17 probe): cloning a MISSING
    // source and cloning onto an EXISTING target both succeed silently on
    // the official 0.4 engine (despite the header's must-exist/must-not-exist
    // wording). The underlying ovstage_clone enforces both strictly, so
    // preflight against the existence bookkeeping and no-op the tolerated
    // shapes instead of failing the op.
    if (!refresh_bookkeeping_if_dirty(be))
        return fail(std::string("clone: ") + g_be_err);
    auto subtree_exists = [&](const std::string& path) {
        if (be->prims.count(path)) return true;
        const std::string prefix = path + "/";
        for (const auto& p : be->prims)
            if (p.rfind(prefix, 0) == 0) return true;
        return false;
    };
    if (!subtree_exists(src)) return 0;  // silent no-op (measured official)
    std::vector<std::string> target_storage;
    target_storage.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        if (!targets[i] || !targets[i][0]) return fail("clone target path is empty");
        if (is_viewport_light_path(targets[i])) return fail("clone target is an owned OpenGL viewport light");
        if (subtree_exists(targets[i])) continue;  // silent skip (measured official)
        target_storage.emplace_back(targets[i]);
    }
    if (target_storage.empty()) return 0;
    std::vector<ovx_string_t> target_views(target_storage.size());
    for (size_t i = 0; i < target_storage.size(); ++i)
        target_views[i] = to_ovx(target_storage[i]);
    // The official ovstage_clone on the backend's own stage, at the
    // caller-owned accumulating ordinal (the clone-after-seal / fresh-ordinal
    // fixes are prerequisites and are in at HEAD).
    if (!inst_complete(be->stage,
                       ovstage_clone(be->stage, to_ovx_view(src), target_views.data(),
                                     target_views.size(), be->cur_ordinal),
                       "clone"))
        return fail(std::string("clone failed: ") + g_be_err);
    be->stage_dirty = true;
    return 0;
}


} // extern C
