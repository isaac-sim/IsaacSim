// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Public OVStage census acquisition; namespace interpretation is SDK-independent.
#pragma once
#include "native_instance_paths.h"
#include "native_instance_bulk.h"
#include "public_stage_paths.h"
#include "core/wall_profile.h"
#include <ovstage/ovstage_instancing.h>

namespace ovr::source {
class NativeInstances : public NativeInstancePaths {
    static bool consume_paths(path_dictionary_instance_t* dict,
                              ovx_primpath_list_t list,
                              std::vector<std::string>& paths) {
        if (!dict || list == OVX_INVALID_PRIMPATH_LIST) return false;
        size_t count = 0;
        const bool counted = path_dictionary_get_num_paths_from_path_list(
            dict, list, &count).status == OVX_API_SUCCESS;
        paths = ovr::source::resolve_path_list(dict, list);
        const bool released = path_dictionary_release_path_list_reference(
            dict, list).status == OVX_API_SUCCESS;
        return counted && released && paths.size() == count;
    }

public:
    bool refresh(ovstage_instance_t* stage) {
        ovr::detail::WallProfile wall("instance-census-bulk", 0);
        clear();
        std::vector<NativePrototype> next;
        if (read_native_instance_graph(stage, next)) {
            replace(std::move(next));
            wall.mark("acquire-and-index");
            return true;
        }
        // Unsupported transport/graph input must never publish a partial
        // mapping. The SDK helper remains the compatibility authority.
        wall.mark("helper-fallback");
        return refresh_helpers(stage);
    }

    // Explicit control for SDK-equivalence tests and compatibility fallback.
    bool refresh_helpers(ovstage_instance_t* stage) {
        ovr::detail::WallProfile wall("instance-census", 0);
        clear();
        if (!stage || !stage->data_plane.vtable) return false;
        auto* dict = ovstage_get_path_dictionary(stage);
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        if (ovstage_instancing_get_prototype_roots(stage, &list) != OVSTAGE_OK)
            return false;
        wall.mark("prototype-read");
        std::vector<std::string> roots;
        if (!consume_paths(dict, list, roots)) return false;
        wall.mark("prototype-decode");

#ifdef OVSTAGE_INSTANCING_BATCH_EXTENSION_NAME
        const ovstage_instancing_batch_extension_v1_t* batch = nullptr;
        if (stage->data_plane.vtable->query_extension) {
            const void* extension = nullptr;
            const auto status = ovstage_query_extension(
                stage, OVSTAGE_INSTANCING_BATCH_EXTENSION_NAME, &extension);
            if (status == OVSTAGE_OK) {
                batch = static_cast<const ovstage_instancing_batch_extension_v1_t*>(extension);
                if (!batch || batch->struct_size < sizeof(*batch) ||
                    batch->version != OVSTAGE_INSTANCING_BATCH_EXTENSION_VERSION ||
                    !batch->get_instance_roots_batch) return false;
            } else if (status != OVSTAGE_ERROR_NOT_FOUND && status != OVSTAGE_ERROR_NOT_SUPPORTED) {
                return false;
            }
        }
#endif

        wall.mark("extension");
        std::vector<ovx_string_t> names;
        names.reserve(roots.size());
        for (const auto& root : roots) {
            if (root.empty() || root == "/") return false;
            names.push_back({root.data(), root.size()});
        }
        std::vector<ovx_primpath_t> handles(roots.size(), OVX_INVALID_PRIMPATH);
        if (!roots.empty() && path_dictionary_create_paths_from_strings(
                dict, names.data(), names.size(), handles.data()).status != OVX_API_SUCCESS)
            return false;

        wall.mark("prototype-intern");
        std::vector<ovx_primpath_list_t> lists(roots.size(), OVX_INVALID_PRIMPATH_LIST);
        struct Cleanup {
            path_dictionary_instance_t* dict;
            std::vector<ovx_primpath_list_t>& lists;
            ~Cleanup() {
                for (auto list : lists)
                    if (list != OVX_INVALID_PRIMPATH_LIST)
                        path_dictionary_release_path_list_reference(dict, list);
            }
        } cleanup{dict, lists};
        bool batched = false;
#ifdef OVSTAGE_INSTANCING_BATCH_EXTENSION_NAME
        batched = batch != nullptr;
#endif
        if (wall.enabled())
            std::fprintf(stderr, "OVR instance-census roots=%zu mode=%s begin=instance-read\n",
                         roots.size(), batched ? "batch" : "per-root");
#ifdef OVSTAGE_INSTANCING_BATCH_EXTENSION_NAME
        if (batch) {
            // A failed or malformed advertised batch is an error, never a silent
            // fallback. Old providers without the table retain the per-root path.
            if (batch->get_instance_roots_batch(stage, handles.data(), handles.size(), lists.data()) != OVSTAGE_OK)
                return false;
        } else
#endif
        {
            double totalMs = 0, maximumMs = 0;
            size_t slowCalls = 0, maximumIndex = 0;
            for (size_t i = 0; i < handles.size(); ++i) {
                const auto started = wall.enabled() ? std::chrono::steady_clock::now()
                                                   : std::chrono::steady_clock::time_point{};
                const auto status = ovstage_instancing_get_instance_roots(stage, handles[i], &lists[i]);
                if (wall.enabled()) {
                    const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now()-started).count();
                    totalMs += ms;
                    if (ms > maximumMs) { maximumMs = ms; maximumIndex = i; }
                    slowCalls += ms >= 10;
                    if ((i+1)%256 == 0 || i+1 == handles.size() || status != OVSTAGE_OK)
                        std::fprintf(stderr,
                            "OVR instance-census completed=%zu/%zu api-ms=%.3f max-ms=%.3f max-root=%s calls-over-10ms=%zu status=%d\n",
                            i+1, handles.size(), totalMs, maximumMs, roots[maximumIndex].c_str(), slowCalls, int(status));
                }
                if (status != OVSTAGE_OK)
                    return false;
            }
        }
        wall.mark("instance-read");
        std::vector<NativePrototype> next;
        next.reserve(roots.size());
        for (size_t i = 0; i < roots.size(); ++i) {
            NativePrototype prototype{roots[i], {}};
            const bool consumed = consume_paths(dict, lists[i], prototype.instances);
            lists[i] = OVX_INVALID_PRIMPATH_LIST;
            if (!consumed) return false;
            for (const auto& path : prototype.instances)
                if (path.empty() || path == "/") return false;
            next.push_back(std::move(prototype));
        }
        replace(std::move(next));
        wall.mark("instance-decode");
        return true;
    }

};
} // namespace ovr::source
