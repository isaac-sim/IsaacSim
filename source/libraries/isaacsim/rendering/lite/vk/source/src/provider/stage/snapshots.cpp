// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene_sync.h"
#include "products.h"
#include "frame_layout.h"

using namespace ovr::provider::stage;

extern "C" {
int be_scene_snapshot(be_ctx* be, unsigned long long* out_snapshot,
                      char* err, size_t errlen) {
    auto fail = [&](const std::string& m) -> int {
        set_be_err(m);
        if (err && errlen) std::snprintf(err, errlen, "%s", m.c_str());
        return 1;
    };
    if (!be || !be->stage || !out_snapshot) return 1;
    *out_snapshot = 0;
    if (be->ext) {
        // Non-rendered settings retain their existing on-demand source
        // semantics, restricted to successfully published prim membership.
        int64_t floor = 0;
        PulledScene settings;
        if (be_external_write_floor(be, &floor) != 0 ||
            !pull_scene(be->ext, floor, &settings, nullptr, nullptr, false,
                        nullptr, nullptr, false, nonRasterSceneAttribute))
            return fail(std::string("snapshot source settings: ") + g_be_err);
        std::vector<SnapPrim> prims;
        prims.reserve(be->published_discovery.size());
        for (const auto& [path, published] : be->published_discovery) {
            auto prim = published;
            const auto extra = settings.find(path);
            if (extra != settings.end()) {
                for (const auto& [name, column] : extra->second) {
                    if (column.deleted) continue;
                    auto dtype = column.dtype;
                    if (!dtype.bits || !dtype.lanes) dtype = {kDLUInt, 8, 1};
                    prim.attrs.push_back({be->snapshot_name(name), dtype, column.is_array, be_sem_of(column.semantic)});
                }
                std::sort(prim.attrs.begin(), prim.attrs.end(),
                    [](const auto& a, const auto& b) { return a.name < b.name; });
            }
            prims.push_back(std::move(prim));
        }
        const auto handle = be->next_snapshot++;
        be->snapshots.emplace(handle, std::move(prims));
        *out_snapshot = handle;
        return 0;
    }
    // Standalone authored stages still seal their pending writes on discovery.
    ovstage_ordinal_t o = be->cur_ordinal;
    if (o == std::numeric_limits<ovstage_ordinal_t>::max())
        return fail("snapshot: ordinal space exhausted");
    if (!seal_ordinal(be, o)) return fail(std::string("snapshot: ") + g_be_err);
    be->cur_ordinal = o + 1;
    PulledScene scene;
    if (!pull_scene(be->stage, o, &scene))
        return fail(std::string("snapshot: ") + g_be_err);
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) return fail("snapshot: no path dictionary");

    std::vector<SnapPrim> prims;
    for (const auto& prim : scene) {
        // The reserved "__ovstage_*" namespace is engine bookkeeping (e.g.
        // /__ovstage_population_stage_info__) — never part of the official
        // query surface. The exact renderer-owned light roots are private
        // native rows too; direct OVStage reads still expose them to GL.
        if (prim.first.rfind("/__ovstage_", 0) == 0 ||
            is_viewport_light_path(prim.first)) continue;
        SnapPrim sp;
        sp.path = prim.first;
        bool any_live = false;
        for (const auto& col : prim.second) {
            if (col.second.deleted) continue;
            any_live = true;
            if (col.first == "usd-prim-type") {
                if (col.second.bytes.size() == sizeof(uint64_t))
                    (void)dict_token_string(dict, load_u64_at(col.second.bytes.data()),
                                            &sp.type);
                continue;
            }
            // Reserved metadata stays hidden from official discovery (the
            // query-read port precedent); worldMatrix is a derived column the
            // official surface never exposes as a readable attribute.
            if (col.first == "usd-schemas" ||
                col.first == kWorldMatrixAttribute ||
                col.first == "worldMatrix") continue;
            SnapAttr a;
            a.name = be->snapshot_name(col.first);
            a.dtype = col.second.dtype;
            if (a.dtype.bits == 0 || a.dtype.lanes == 0)
                a.dtype = DLDataType{kDLUInt, 8, 1};
            a.is_array = col.second.is_array;
            a.semantic = be_sem_of(col.second.semantic);
            sp.attrs.push_back(std::move(a));
        }
        if (!any_live) continue;
        prims.push_back(std::move(sp));
    }
    const unsigned long long handle = be->next_snapshot++;
    be->snapshots[handle] = std::move(prims);
    *out_snapshot = handle;
    return 0;
}

int be_snapshot_prim_count(be_ctx* be, unsigned long long snapshot, size_t* out_count) {
    if (!be || !out_count) return 1;
    auto it = be->snapshots.find(snapshot);
    if (it == be->snapshots.end()) return 1;
    *out_count = it->second.size();
    return 0;
}

int be_snapshot_prim(be_ctx* be, unsigned long long snapshot, size_t prim_index,
                     const char** out_path, const char** out_type) {
    if (!be) return 1;
    auto it = be->snapshots.find(snapshot);
    if (it == be->snapshots.end() || prim_index >= it->second.size()) return 1;
    if (out_path) *out_path = it->second[prim_index].path.c_str();
    if (out_type) *out_type = it->second[prim_index].type.c_str();
    return 0;
}

int be_snapshot_attr_count(be_ctx* be, unsigned long long snapshot, size_t prim_index,
                           size_t* out_count) {
    if (!be || !out_count) return 1;
    auto it = be->snapshots.find(snapshot);
    if (it == be->snapshots.end() || prim_index >= it->second.size()) return 1;
    *out_count = it->second[prim_index].attrs.size();
    return 0;
}

int be_snapshot_attr(be_ctx* be, unsigned long long snapshot, size_t prim_index,
                     size_t attr_index, const char** out_name,
                     uint8_t* out_dtype_code, uint8_t* out_dtype_bits,
                     uint16_t* out_dtype_lanes, int* out_is_array, int* out_semantic) {
    if (!be) return 1;
    auto it = be->snapshots.find(snapshot);
    if (it == be->snapshots.end() || prim_index >= it->second.size()) return 1;
    const SnapPrim& sp = it->second[prim_index];
    if (attr_index >= sp.attrs.size()) return 1;
    const SnapAttr& a = sp.attrs[attr_index];
    if (out_name) *out_name = a.name.data();
    if (out_dtype_code) *out_dtype_code = a.dtype.code;
    if (out_dtype_bits) *out_dtype_bits = a.dtype.bits;
    if (out_dtype_lanes) *out_dtype_lanes = a.dtype.lanes;
    if (out_is_array) *out_is_array = a.is_array ? 1 : 0;
    if (out_semantic) *out_semantic = a.semantic;
    return 0;
}

int be_snapshot_release(be_ctx* be, unsigned long long snapshot) {
    if (!be) return 1;
    return be->snapshots.erase(snapshot) ? 0 : 1;
}

int be_get_path_dictionary(be_ctx* be, void** out_instance) {
    if (!be || !be->stage || !out_instance) return 1;
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) {
        set_be_err("no path dictionary");
        return 1;
    }
    *out_instance = dict;
    return 0;
}


} // extern C
