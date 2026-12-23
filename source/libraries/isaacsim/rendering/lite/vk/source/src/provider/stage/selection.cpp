// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene_sync.h"
#include "products.h"
#include "frame_layout.h"

using namespace ovr::provider::stage;

extern "C" {
int be_set_selection_config(be_ctx* be, int outline_enabled, int outline_width,
                            int fill_mode) {
    if (!be) return 1;
    be->sel_dirty = true;
    be->sel_enabled = outline_enabled != 0;
    be->sel_width = outline_width < 0 ? 0 : (outline_width > 15 ? 15 : outline_width);
    be->sel_fill_mode = fill_mode < 0 ? 0 : (fill_mode > 3 ? 3 : fill_mode);
    return 0;
}

int be_set_selection_groups(be_ctx* be, const char* const* paths,
                            const uint8_t* group_ids, size_t n) {
    if (!be || (n > 0 && (!paths || !group_ids))) return 1;
    if (n > 0) be->sel_dirty = true;
    for (size_t i = 0; i < n; ++i) {
        if (!paths[i]) return 1;
        if (group_ids[i] == 0) be->sel_groups.erase(paths[i]);
        else be->sel_groups[paths[i]] = group_ids[i];
    }
    return 0;
}

int be_set_selection_style(be_ctx* be, uint8_t group_id,
                           const float outline_rgba[4], const float fill_rgba[4]) {
    if (!be || !outline_rgba || !fill_rgba) return 1;
    SelStyle s;
    for (int i = 0; i < 4; ++i) {
        s.outline[i] = outline_rgba[i];
        s.fill[i] = fill_rgba[i];
    }
    be->sel_dirty = true;
    be->sel_styles[group_id] = s;  // last writer wins
    return 0;
}

int be_set_pickable(be_ctx* be, const char* const* paths, const int* pickable,
                    size_t n) {
    if (!be || (n > 0 && (!paths || !pickable))) return 1;
    for (size_t i = 0; i < n; ++i) {
        if (!paths[i]) return 1;
        be->pickable_state[paths[i]] = pickable[i] != 0;
    }
    return 0;
}

int be_enqueue_pick(be_ctx* be, const char* product_path,
                    float left, float top, float right, float bottom) {
    if (!be || !product_path || !product_path[0]) return 1;
    PendingPickRect rect;
    rect.l = left;
    rect.t = top;
    rect.r = right;
    rect.b = bottom;
    be->pending_pick_rects[product_path] = rect;  // last query per product wins
    return 0;
}

int be_pick_result(be_ctx* be, size_t product_index, int* out_has_pick,
                   size_t* out_hit_count) {
    if (!be || product_index >= be->attached_products.size()) return 1;
    const be_ctx::AttachedProduct& p = be->attached_products[product_index];
    if (out_has_pick) *out_has_pick = p.has_pick ? 1 : 0;
    if (out_hit_count) *out_hit_count = p.pick_hits.size();
    return 0;
}

int be_pick_hit(be_ctx* be, size_t product_index, size_t hit_index,
                const char** out_path, double out_world_pos[3]) {
    if (!be || product_index >= be->attached_products.size()) return 1;
    const be_ctx::AttachedProduct& p = be->attached_products[product_index];
    if (hit_index >= p.pick_hits.size()) return 1;
    if (out_path) *out_path = p.pick_hits[hit_index].path.c_str();
    if (out_world_pos) {
        out_world_pos[0] = p.pick_hits[hit_index].pos[0];
        out_world_pos[1] = p.pick_hits[hit_index].pos[1];
        out_world_pos[2] = p.pick_hits[hit_index].pos[2];
    }
    return 0;
}

uint64_t ovr_product_selection_geometry_id(const be_ctx* be, size_t product, size_t hit) {
    if (!be || product >= be->attached_products.size()) return 0;
    const auto& hits = be->attached_products[product].pick_hits;
    return hit < hits.size() ? hits[hit].geometry_id : 0;
}
uint64_t ovr_immediate_selection_geometry_id(const be_ctx* be, size_t hit) {
    return be && hit < be->immediate_pick_hits.size() ? be->immediate_pick_hits[hit].geometry_id : 0;
}

int be_pick_rect(be_ctx* be, float left, float top, float right, float bottom,
                 const char** out_paths, double* out_world_pos, size_t* inout_hits) {
    if (!be || !inout_hits) return 1;
    const size_t capacity = *inout_hits;
    auto& hits = be->immediate_pick_hits;
    hits.clear();
    *inout_hits = 0;
    std::string error;
    if (!sample_pick_rect(be, left, top, right, bottom, &hits, &error)) {
        set_be_err(error);
        return 1;
    }
    if (!hits.empty()) {
        double meters = kUsdFallbackMetersPerUnit;
        if (be->ext) {
            meters = be->attached_meters_per_unit.value_or(kUsdFallbackMetersPerUnit);
        } else {
            std::vector<uint8_t> bytes;
            if (!read_attr_host(be, be->cur_ordinal - 1, "/",
                                "usd-metadata:metersPerUnit", bytes)) return 1;
            if (bytes.size() == sizeof(double)) {
                double authored;
                std::memcpy(&authored, bytes.data(), sizeof(authored));
                if (std::isfinite(authored) && authored > 0) meters = authored;
            }
        }
        for (auto& hit : hits)
            for (double& component : hit.pos) component *= meters;
    }
    // Hit-path storage must outlive the call: park it on the last-step
    // product storage's sibling (a dedicated stash cleared on the next pick).
    static thread_local std::vector<std::string> path_stash;
    path_stash.clear();
    const size_t n = std::min(capacity, hits.size());
    for (size_t i = 0; i < n; ++i) path_stash.push_back(hits[i].path);
    for (size_t i = 0; i < n; ++i) {
        if (out_paths) out_paths[i] = path_stash[i].c_str();
        if (out_world_pos) {
            out_world_pos[i * 3 + 0] = hits[i].pos[0];
            out_world_pos[i * 3 + 1] = hits[i].pos[1];
            out_world_pos[i * 3 + 2] = hits[i].pos[2];
        }
    }
    *inout_hits = n;
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Detached USD-ingestion lane (finding 43): the deprecated ovrtx USD family
 * implemented over the OFFICIAL async ovstage_population_* C ABI, driven
 * against the backend's own stage (zero new link deps: the population surface
 * is exported by the already-linked libovstage). Ordinal discipline: every
 * ingestion op writes at be->cur_ordinal (the caller-owned accumulating
 * frame); sealing stays where it is today (be_step's two-ordinal cadence,
 * be_read_array's / the lazy bookkeeping refresh's seal-on-read). No seal
 * happens inside the ingestion entry itself.
 * ═══════════════════════════════════════════════════════════════════════════ */


} // extern C
