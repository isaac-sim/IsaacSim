// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

using namespace ovr::provider::api;

extern "C" {
// ── Stage query (ovrtx_query_prims) ─────────────────────────────────────────
// Real read-only query over the backend's stage snapshot: detached, that is
// the ingested/authored stage; while attached it is the mirror (official 0.4
// keeps query_prims readable while attached — no borrow-mode rejection here).

extern "C++" {
namespace {

// Backing-column -> official attribute name (reverse of translate_attr).
std::string reported_attr_name(const std::string& raw) {
    if (raw == "localMatrix") return "omni:xform";
    if (raw == "resetXformStack") return "omni:resetXformStack";
    return raw;
}

// Seam semantic class -> official reported semantic.
ovrtx_attribute_semantic_t reported_semantic(int be_sem) {
    switch (be_sem) {
    case BE_SEM_TOKEN_ID: return OVRTX_SEMANTIC_TOKEN_ID;
    case BE_SEM_PATH_ID:
    case BE_SEM_CONNECTION_ID: return OVRTX_SEMANTIC_PATH_ID;
    default: return OVRTX_SEMANTIC_NONE;  // MATRIX + plain columns
    }
}

struct SnapshotAttrRec {
    std::string name;  // reported (ovrtx-facing) name
    ovrtx_attribute_type_t type{};
};

struct SnapshotPrimRec {
    std::string path;
    std::string type;
    std::vector<SnapshotAttrRec> attrs;  // sorted by name
};

bool validate_query_filters(const ovrtx_filter_t* filters, size_t count,
                            const char* which) {
    if (count > 0 && !filters) {
        set_err(std::string("ovrtx_query_prims: ") + which + " filters are null");
        return false;
    }
    for (size_t i = 0; i < count; ++i) {
        if (filters[i].kind != OVRTX_FILTER_PRIM_TYPE &&
            filters[i].kind != OVRTX_FILTER_HAS_ATTRIBUTE) {
            set_err(std::string("ovrtx_query_prims: invalid ") + which + " filter kind");
            return false;
        }
        if (!ovr::source::namesString(filters[i].name)) {
            set_err("ovrtx_query_prims: token filter names are not supported by the ovgl backend");
            return false;
        }
        if (!validate_string_repr(filters[i].name.string, "ovrtx_query_prims",
                                  "filter name", false, true)) {
            return false;
        }
    }
    return true;
}

bool filter_matches(const SnapshotPrimRec& prim, const ovrtx_filter_t& f) {
    const std::string name = sv(f.name.string);
    if (f.kind == OVRTX_FILTER_PRIM_TYPE) return prim.type == name;
    for (const SnapshotAttrRec& a : prim.attrs)
        if (a.name == name) return true;
    return false;
}

}  // namespace
}  // extern "C++"

ovrtx_enqueue_result_t ovrtx_query_prims(ovrtx_renderer_t* instance,
                                         const ovrtx_query_desc_t* q,
                                         ovrtx_query_handle_t* out) {
    if (out) *out = {};
    return guard_c_api("ovrtx_query_prims",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    const ovrtx_enqueue_result_t bad{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_query_prims",
        "Stage queries should now be performed on an ovstage instance via ovstage_query.");
    if (!instance || !instance->be || !q || !out) {
        set_err("ovrtx_query_prims: null argument");
        return bad;
    }
    if (!validate_query_filters(q->require_all, q->require_all_count, "require_all") ||
        !validate_query_filters(q->require_any, q->require_any_count, "require_any") ||
        !validate_query_filters(q->exclude, q->exclude_count, "exclude")) {
        return bad;
    }
    const ovrtx_attribute_filter_t& af = q->attribute_filter;
    if (af.mode != OVRTX_ATTRIBUTE_FILTER_NONE &&
        af.mode != OVRTX_ATTRIBUTE_FILTER_ALL &&
        af.mode != OVRTX_ATTRIBUTE_FILTER_SPECIFIC) {
        set_err("ovrtx_query_prims: invalid attribute filter mode");
        return bad;
    }
    std::vector<std::string> specific_names;
    if (af.mode == OVRTX_ATTRIBUTE_FILTER_SPECIFIC) {
        if (af.attribute_name_count > 0 && !af.attribute_names) {
            set_err("ovrtx_query_prims: attribute names are null");
            return bad;
        }
        for (size_t i = 0; i < af.attribute_name_count; ++i) {
            if (!ovr::source::namesString(af.attribute_names[i])) {
                set_err("ovrtx_query_prims: token attribute names are not supported by the ovgl backend");
                return bad;
            }
            if (!validate_string_repr(af.attribute_names[i].string, "ovrtx_query_prims",
                                      "attribute name", false, true)) {
                return bad;
            }
            specific_names.push_back(sv(af.attribute_names[i].string));
        }
    }
    path_dictionary_instance_t* dict = renderer_path_dictionary(instance);
    if (!dict || !dict->vtable) {
        set_err("ovrtx_query_prims: the renderer has no path dictionary");
        return bad;
    }

    // Snapshot the stage (seals pending writes; enumerates live columns).
    char err[512] = {0};
    unsigned long long snap = 0;
    if (be_scene_snapshot(instance->be, &snap, err, sizeof(err)) != 0) {
        set_err(std::string("ovrtx_query_prims: ") + err);
        return bad;
    }
    std::vector<SnapshotPrimRec> prims;
    bool snapshot_ok = true;
    size_t prim_count = 0;
    snapshot_ok = be_snapshot_prim_count(instance->be, snap, &prim_count) == 0;
    for (size_t pi = 0; snapshot_ok && pi < prim_count; ++pi) {
        const char* path = nullptr;
        const char* type = nullptr;
        size_t attr_count = 0;
        if (be_snapshot_prim(instance->be, snap, pi, &path, &type) != 0 || !path ||
            be_snapshot_attr_count(instance->be, snap, pi, &attr_count) != 0) {
            snapshot_ok = false;
            break;
        }
        SnapshotPrimRec rec;
        rec.path = path;
        rec.type = type ? type : "";
        rec.attrs.reserve(attr_count);
        for (size_t ai = 0; ai < attr_count; ++ai) {
            const char* name = nullptr;
            uint8_t code = 0, bits = 0;
            uint16_t lanes = 0;
            int is_array = 0, be_sem = BE_SEM_NONE;
            if (be_snapshot_attr(instance->be, snap, pi, ai, &name, &code, &bits,
                                 &lanes, &is_array, &be_sem) != 0 || !name) {
                snapshot_ok = false;
                break;
            }
            SnapshotAttrRec a;
            a.name = reported_attr_name(name);
            if (be_sem == BE_SEM_ASSET) {
                // ASSET columns surface as scalar (token_id, resolved) u64
                // pairs (the asset read/write lane's shape).
                a.type.dtype.code = kDLUInt;
                a.type.dtype.bits = 64;
                a.type.dtype.lanes = 2;
                a.type.is_array = false;
                a.type.semantic = OVRTX_SEMANTIC_NONE;
            } else {
                a.type.dtype.code = code;
                a.type.dtype.bits = bits;
                a.type.dtype.lanes = lanes;
                a.type.is_array = is_array != 0;
                a.type.semantic = reported_semantic(be_sem);
            }
            rec.attrs.push_back(std::move(a));
        }
        std::sort(rec.attrs.begin(), rec.attrs.end(),
                  [](const SnapshotAttrRec& a, const SnapshotAttrRec& b) {
                      return a.name < b.name;
                  });
        prims.push_back(std::move(rec));
    }
    (void)be_snapshot_release(instance->be, snap);
    if (!snapshot_ok) {
        set_err("ovrtx_query_prims: snapshot enumeration failed");
        return bad;
    }

    // Filter (AND over require_all; OR over require_any; NOT over exclude),
    // then group prims by their full attribute schema — the official contract
    // guarantees every prim in a group carries the same attribute set.
    auto store = std::make_unique<QueryResultStore>();
    std::map<std::string, size_t> group_by_signature;
    std::map<size_t, std::vector<const SnapshotPrimRec*>> group_prims;
    for (const SnapshotPrimRec& prim : prims) {
        bool ok = true;
        for (size_t i = 0; ok && i < q->require_all_count; ++i)
            ok = filter_matches(prim, q->require_all[i]);
        if (ok && q->require_any_count > 0) {
            ok = false;
            for (size_t i = 0; !ok && i < q->require_any_count; ++i)
                ok = filter_matches(prim, q->require_any[i]);
        }
        for (size_t i = 0; ok && i < q->exclude_count; ++i)
            ok = !filter_matches(prim, q->exclude[i]);
        if (!ok) continue;
        std::string signature = prim.type;
        for (const SnapshotAttrRec& a : prim.attrs) {
            signature.push_back('\0');
            signature += a.name;
            char type_bytes[48];
            std::snprintf(type_bytes, sizeof(type_bytes), "|%u.%u.%u.%d.%d",
                          a.type.dtype.code, a.type.dtype.bits, a.type.dtype.lanes,
                          a.type.is_array ? 1 : 0, static_cast<int>(a.type.semantic));
            signature += type_bytes;
        }
        auto ins = group_by_signature.emplace(signature, store->groups.size());
        if (ins.second) store->groups.emplace_back();
        group_prims[ins.first->second].push_back(&prim);
    }

    for (auto& entry : group_prims) {
        QueryResultStore::Group& group = store->groups[entry.first];
        const std::vector<const SnapshotPrimRec*>& members = entry.second;
        for (const SnapshotPrimRec* prim : members) group.paths.push_back(prim->path);
        store->total_prims += members.size();
        // The reported descriptor set per the attribute filter mode.
        std::vector<SnapshotAttrRec> reported;
        if (af.mode == OVRTX_ATTRIBUTE_FILTER_ALL) {
            reported = members.front()->attrs;
        } else if (af.mode == OVRTX_ATTRIBUTE_FILTER_SPECIFIC) {
            for (const std::string& want : specific_names)
                for (const SnapshotAttrRec& a : members.front()->attrs)
                    if (a.name == want) reported.push_back(a);
        }
        for (const SnapshotAttrRec& a : reported) {
            ovx_string_t name_view = ovx_of(a.name);
            ovx_token_t token = OVX_INVALID_TOKEN;
            if (path_dictionary_create_tokens_from_strings(dict, &name_view, 1, &token)
                        .status != OVX_API_SUCCESS || token == OVX_INVALID_TOKEN) {
                set_err("ovrtx_query_prims: failed to intern an attribute name token");
                return bad;
            }
            ovrtx_attribute_desc_t desc;
            desc.name = token;
            desc.type = a.type;
            group.attrs.push_back(desc);
        }
        // The group prim list, interned as a refcounted path list the caller
        // can resolve (and plug into binding descriptors) through the
        // renderer's path dictionary.
        std::vector<ovx_string_t> path_views;
        path_views.reserve(group.paths.size());
        for (const std::string& p : group.paths) path_views.push_back(ovx_of(p));
        ovx_primpath_list_t plist = OVX_INVALID_PRIMPATH_LIST;
        if (path_dictionary_create_path_list_from_strings(
                    dict, path_views.data(), path_views.size(), &plist).status !=
                OVX_API_SUCCESS || plist == OVX_INVALID_PRIMPATH_LIST) {
            set_err("ovrtx_query_prims: failed to intern the group prim list");
            return bad;
        }
        group.prim_list = plist;
    }

    const ovrtx_query_handle_t handle{instance->next_query_handle++};
    instance->queries[handle] = std::move(store);
    *out = handle;
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_result_t ovrtx_fetch_query_results(ovrtx_renderer_t* instance, ovrtx_query_handle_t h,
                                         ovrtx_timeout_t /*t*/, ovrtx_query_result_t* out) {
    if (out) std::memset(out, 0, sizeof(*out));
    return guard_c_api("ovrtx_fetch_query_results", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_fetch_query_results",
        "Fetch query results on an ovstage instance via ovstage_fetch_query_result.");
    if (!instance || !out) {
        set_err("ovrtx_fetch_query_results: null argument");
        return {OVRTX_API_ERROR};
    }
    auto it = instance->queries.find(h);
    if (it == instance->queries.end()) {
        set_err("ovrtx_fetch_query_results: invalid query handle");
        return {OVRTX_API_ERROR};
    }
    QueryResultStore* store = it->second.get();
    store->group_structs.clear();
    store->group_structs.reserve(store->groups.size());
    for (const QueryResultStore::Group& g : store->groups) {
        ovrtx_query_prim_group_t gs{};
        gs.prim_count = g.paths.size();
        gs.prim_list_handle = g.prim_list;
        gs.attributes = g.attrs.empty() ? nullptr : g.attrs.data();
        gs.attribute_count = g.attrs.size();
        store->group_structs.push_back(gs);
    }
    out->groups = store->group_structs.empty() ? nullptr : store->group_structs.data();
    out->group_count = store->group_structs.size();
    out->total_prim_count = store->total_prims;
    return ovrtx_result_t{OVRTX_API_SUCCESS};
    });
}

ovrtx_result_t ovrtx_release_query_results(ovrtx_renderer_t* instance, ovrtx_query_handle_t h) {
    return guard_c_api("ovrtx_release_query_results", ovrtx_result_t{OVRTX_API_ERROR},
                       [&]() -> ovrtx_result_t {
    clear_err();
    OVRTX_OVGL_WARN_DEPRECATED(
        "ovrtx_release_query_results",
        "Release query results on an ovstage instance via ovstage_release_query_result and "
        "ovstage_release_query.");
    if (!instance) {
        set_err("ovrtx_release_query_results: null renderer");
        return {OVRTX_API_ERROR};
    }
    auto it = instance->queries.find(h);
    if (it == instance->queries.end()) {
        set_err("ovrtx_release_query_results: invalid query handle");
        return {OVRTX_API_ERROR};
    }
    path_dictionary_instance_t* dict = renderer_path_dictionary(instance);
    for (const QueryResultStore::Group& g : it->second->groups) {
        if (dict && g.prim_list != OVX_INVALID_PRIMPATH_LIST)
            (void)path_dictionary_release_path_list_reference(dict, g.prim_list);
    }
    instance->queries.erase(it);
    return {OVRTX_API_SUCCESS};
    });
}


} // extern C
