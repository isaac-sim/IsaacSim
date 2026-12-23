// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

using namespace ovr::provider::api;

extern "C" {
// ── NDC pick + selection/pickable state (0.4) ────────────────────────────────

ovrtx_enqueue_result_t ovrtx_enqueue_pick_query(ovrtx_renderer_t* instance,
                                                const ovrtx_pick_query_desc_t* desc) {
    return guard_c_api("ovrtx_enqueue_pick_query",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    const ovrtx_enqueue_result_t bad{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    if (!instance || !desc) {
        set_err("ovrtx_enqueue_pick_query: null argument");
        return bad;
    }
    if (!validate_string_repr(desc->render_product_path, "ovrtx_enqueue_pick_query",
                              "render product path", false, true)) {
        return bad;
    }
    const float l = desc->left_ndc, t = desc->top_ndc, r = desc->right_ndc, b = desc->bottom_ndc;
    if (!std::isfinite(l) || !std::isfinite(t) || !std::isfinite(r) || !std::isfinite(b)) {
        set_err("ovrtx_enqueue_pick_query: pick rectangle must be finite");
        return bad;
    }
    if (l < 0.0f || t < 0.0f || r > 1.0f || b > 1.0f || r <= l || b <= t) {
        set_err("ovrtx_enqueue_pick_query: pick rectangle must satisfy 0 <= left < right <= 1 "
                "and 0 <= top < bottom <= 1");
        return bad;
    }
    if ((desc->flags & ~(OVRTX_PICK_FLAG_GIZMO | OVRTX_PICK_FLAG_INCLUDE_TRACKED_INFO)) != 0) {
        set_err("ovrtx_enqueue_pick_query: invalid pick flags");
        return bad;
    }
    // Last query per RenderProduct wins; consumed by the next step that
    // renders it. Results are REAL hits from the GPU visibility query (sampled with
    // the product's camera current at render time).
    PendingPick pick;
    pick.left = l; pick.top = t; pick.right = r; pick.bottom = b;
    pick.flags = desc->flags;
    const std::string product = sv(desc->render_product_path);
    instance->pending_picks[product] = pick;
    if (instance->be && be_enqueue_pick(instance->be, product.c_str(), l, t, r, b) != 0) {
        instance->pending_picks.erase(product);
        set_err(std::string("ovrtx_enqueue_pick_query: ") + be_last_error());
        return bad;
    }
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_enqueue_result_t ovrtx_set_selection_outline_group(ovrtx_renderer_t* instance,
                                                         const ovx_primpath_t* prim_path_ids,
                                                         size_t path_count,
                                                         const uint8_t* group_ids) {
    return guard_c_api("ovrtx_set_selection_outline_group",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    if (!instance || (path_count > 0 && (!prim_path_ids || !group_ids))) {
        set_err("ovrtx_set_selection_outline_group: null argument");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    // Path ids come from this renderer's path dictionary
    // (ovrtx_get_path_dictionary / pick-hit results); resolve and delegate to
    // the string body so both variants share one state path.
    std::vector<std::string> paths(path_count);
    std::vector<ovx_string_t> views(path_count);
    for (size_t i = 0; i < path_count; ++i) {
        if (!path_id_to_string(instance, prim_path_ids[i].raw_id, &paths[i])) {
            set_err("ovrtx_set_selection_outline_group: prim path id is not from this "
                    "renderer's path dictionary");
            return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        views[i] = ovx_of(paths[i]);
    }
    return ovrtx_set_selection_outline_group_strings(
        instance, views.empty() ? nullptr : views.data(), path_count, group_ids);
    });
}

ovrtx_enqueue_result_t ovrtx_set_selection_outline_group_strings(ovrtx_renderer_t* instance,
                                                                 const ovx_string_t* prim_paths,
                                                                 size_t path_count,
                                                                 const uint8_t* group_ids) {
    return guard_c_api("ovrtx_set_selection_outline_group_strings",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    if (!instance || (path_count > 0 && (!prim_paths || !group_ids))) {
        set_err("ovrtx_set_selection_outline_group_strings: null argument");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    for (size_t i = 0; i < path_count; ++i) {
        if (!validate_string_repr(prim_paths[i], "ovrtx_set_selection_outline_group_strings",
                                  "prim path", false, true)) {
            return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
    }
    // Renderer-only state, honored by the backend's edge-highlight overlay
    // when OVRTX_CONFIG_SELECTION_OUTLINE_ENABLED is set (official contract
    // for a disabled pass: groups are tracked but no outline is rendered).
    std::vector<std::string> path_storage;
    std::vector<const char*> path_views;
    path_storage.reserve(path_count);
    path_views.reserve(path_count);
    for (size_t i = 0; i < path_count; ++i) {
        const std::string path = sv(prim_paths[i]);
        if (group_ids[i] == 0) instance->selection_groups_by_path.erase(path);
        else instance->selection_groups_by_path[path] = group_ids[i];
        path_storage.push_back(path);
    }
    for (const std::string& p : path_storage) path_views.push_back(p.c_str());
    if (instance->be && path_count > 0 &&
        be_set_selection_groups(instance->be, path_views.data(), group_ids,
                                path_count) != 0) {
        set_err("ovrtx_set_selection_outline_group_strings: selection state update failed");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_enqueue_result_t ovrtx_set_pickable(ovrtx_renderer_t* instance,
                                          const ovx_primpath_t* prim_path_ids,
                                          size_t path_count,
                                          const bool* pickable) {
    return guard_c_api("ovrtx_set_pickable",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    if (!instance || (path_count > 0 && (!prim_path_ids || !pickable))) {
        set_err("ovrtx_set_pickable: null argument");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    std::vector<std::string> paths(path_count);
    std::vector<ovx_string_t> views(path_count);
    for (size_t i = 0; i < path_count; ++i) {
        if (!path_id_to_string(instance, prim_path_ids[i].raw_id, &paths[i])) {
            set_err("ovrtx_set_pickable: prim path id is not from this renderer's "
                    "path dictionary");
            return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
        views[i] = ovx_of(paths[i]);
    }
    return ovrtx_set_pickable_strings(instance, views.empty() ? nullptr : views.data(),
                                      path_count, pickable);
    });
}

ovrtx_enqueue_result_t ovrtx_set_pickable_strings(ovrtx_renderer_t* instance,
                                                  const ovx_string_t* prim_paths,
                                                  size_t path_count,
                                                  const bool* pickable) {
    return guard_c_api("ovrtx_set_pickable_strings",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    if (!instance || (path_count > 0 && (!prim_paths || !pickable))) {
        set_err("ovrtx_set_pickable_strings: null argument");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    for (size_t i = 0; i < path_count; ++i) {
        if (!validate_string_repr(prim_paths[i], "ovrtx_set_pickable_strings", "prim path",
                                  false, true)) {
            return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
    }
    std::vector<std::string> path_storage;
    std::vector<const char*> path_views;
    std::vector<int> pickable_ints;
    path_storage.reserve(path_count);
    for (size_t i = 0; i < path_count; ++i) {
        instance->pickable_by_path[sv(prim_paths[i])] = pickable[i];
        path_storage.push_back(sv(prim_paths[i]));
        pickable_ints.push_back(pickable[i] ? 1 : 0);
    }
    for (const std::string& p : path_storage) path_views.push_back(p.c_str());
    if (instance->be && path_count > 0 &&
        be_set_pickable(instance->be, path_views.data(), pickable_ints.data(),
                        path_count) != 0) {
        set_err("ovrtx_set_pickable_strings: pickable state update failed");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}

ovrtx_enqueue_result_t ovrtx_set_selection_group_styles(ovrtx_renderer_t* instance,
                                                        const uint8_t* group_ids,
                                                        const ovrtx_selection_group_style_t* styles,
                                                        size_t count) {
    return guard_c_api("ovrtx_set_selection_group_styles",
                       ovrtx_enqueue_result_t{OVRTX_API_ERROR, OVRTX_INVALID_HANDLE},
                       [&]() -> ovrtx_enqueue_result_t {
    clear_err();
    if (!instance || (count > 0 && (!group_ids || !styles))) {
        set_err("ovrtx_set_selection_group_styles: null argument");
        return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
    }
    for (size_t i = 0; i < count; ++i) {
        instance->selection_group_styles[group_ids[i]] = styles[i];  // last writer wins
        if (instance->be &&
            be_set_selection_style(instance->be, group_ids[i], styles[i].outline_color,
                                   styles[i].fill_color) != 0) {
            set_err("ovrtx_set_selection_group_styles: style update failed");
            return {OVRTX_API_ERROR, OVRTX_INVALID_HANDLE};
        }
    }
    return ovrtx_enqueue_result_t{OVRTX_API_SUCCESS, instance->next_op()};
    });
}


} // extern C
