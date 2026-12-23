// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "native_instance_graph.h"
#include "native_instance_rows.h"
#include "public_stage_paths.h"
#include <ovstage/ovstage_instancing.h>
#include <cstring>

namespace ovr::source::instance_bulk_detail {
struct ReadScope {
    ovstage_instance_t* stage;
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    ovstage_read_handle_t read = OVSTAGE_INVALID_READ_HANDLE;
    bool close() {
        bool ok = true;
        if (read != OVSTAGE_INVALID_READ_HANDLE) {
            ok = release_read(stage, read) == OVSTAGE_OK;
            read = OVSTAGE_INVALID_READ_HANDLE;
        }
        if (query != OVSTAGE_INVALID_QUERY_HANDLE) {
            ok = release_query(stage, query) == OVSTAGE_OK && ok;
            query = OVSTAGE_INVALID_QUERY_HANDLE;
        }
        return ok;
    }
    ~ReadScope() { close(); }
};
struct GroupScope {
    ovstage_instance_t* stage;
    ovstage_read_group_t group{};
    bool live = false;
    bool close() {
        if (!live) return true;
        live = false;
        return release_read_group(stage, &group) == OVSTAGE_OK;
    }
    ~GroupScope() { close(); }
};
} // namespace ovr::source::instance_bulk_detail

namespace ovr::source {
// Bulk acquisition of populated prototype relationships. Callers retain the
// SDK helper as a fallback for unsupported transport or graph inputs. Reads
// are latest-committed, like the helper; no topology cache is inferred here.
inline bool read_native_instance_graph(ovstage_instance_t* stage,
                                       std::vector<NativePrototype>& output) {
    using namespace instance_bulk_detail;
    if (!stage || !stage->data_plane.vtable) return false;
    auto* dict = ovstage_get_path_dictionary(stage);
    if (!dict) return false;
    ovx_primpath_list_t rootList = OVX_INVALID_PRIMPATH_LIST;
    if (ovstage_instancing_get_prototype_roots(stage, &rootList) != OVSTAGE_OK) return false;
    struct RootScope {
        path_dictionary_instance_t* dict; ovx_primpath_list_t list;
        bool close() {
            if (list == OVX_INVALID_PRIMPATH_LIST) return true;
            const auto owned = list;
            list = OVX_INVALID_PRIMPATH_LIST;
            return path_dictionary_release_path_list_reference(dict, owned).status == OVX_API_SUCCESS;
        }
        ~RootScope() { close(); }
    } rootScope{dict, rootList};
    size_t count = 0;
    if (path_dictionary_get_num_paths_from_path_list(dict, rootList, &count).status != OVX_API_SUCCESS) return false;
    auto roots = resolve_path_list(dict, rootList);
    if (roots.size() != count || !rootScope.close()) return false;
    std::vector<NativePrototype> graph;
    std::unordered_map<ovx_primpath_t,size_t> rootIndices;
    std::vector<ovx_string_t> names;
    for (const auto& root : roots) names.push_back({root.data(),root.size()});
    std::vector<ovx_primpath_t> handles(roots.size());
    if (count && path_dictionary_create_paths_from_strings(dict, names.data(),count,handles.data()).status != OVX_API_SUCCESS) return false;
    for (size_t i = 0; i < count; ++i) {
        if (!rootIndices.emplace(handles[i], i).second) return false;
        graph.push_back({std::move(roots[i]),{}});
    }
    if (!count) { output.clear(); return true; }
    const ovx_string_t name{"_protoPath",10};
    ovx_token_t token = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dict,&name,1,&token).status != OVX_API_SUCCESS) return false;
    ovstage_predicate_t predicate{};
    predicate.attribute.string = name;
    predicate.op = OVSTAGE_FILTER_OP_HAS;
    ovstage_filter_t filter{}; filter.predicates = &predicate; filter.count = 1;
    ReadScope scope{stage};
    if (complete_operation(stage,ovstage_query(stage,&filter,&token,1,&scope.query)) != OVSTAGE_OK) return false;
    const ovstage_ordinal_range_t range{0,std::numeric_limits<ovstage_ordinal_t>::max(),false};
    if (complete_operation(stage,ovstage_read_attributes(stage,scope.query,&token,1,range,&scope.read)) != OVSTAGE_OK)
        return false;
    std::vector<ovx_primpath_t> sourceIds;
    std::vector<size_t> targets;
    for (;;) {
        GroupScope owned{stage};
        auto& group = owned.group;
        const auto status = fetch_read_group(stage,scope.read,OVSTAGE_TIMEOUT_INFINITE,&group);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION) break;
        if (status != OVSTAGE_OK) return false;
        owned.live = true;
        if (group.column_count != 1) return false;
        const ReadColumn column = read_column(group, 0);
        const NativeInstanceRows rows(column);
        if (column.attribute != token || !rows.valid()) return false;
        size_t pathCount = 0;
        if (path_dictionary_get_num_paths_from_path_list(dict,group.prims.list,&pathCount).status != OVX_API_SUCCESS) return false;
        std::vector<ovx_primpath_t> paths(pathCount);
        for (size_t offset = 0; offset < pathCount;) {
            size_t got = 0;
            if (dict->vtable->get_paths_from_path_list(dict->context,group.prims.list,offset,pathCount-offset,
                    paths.data()+offset,&got).status != OVX_API_SUCCESS || !got || got > pathCount-offset) return false;
            offset += got;
        }
        for (size_t i = 0; i < group.prims.count; ++i) {
            size_t prim = 0;
            ovx_primpath_t target = OVX_INVALID_PRIMPATH;
            if (!rows.at(i, paths.size(), prim, target)) return false;
            const auto found = rootIndices.find(target);
            if (found == rootIndices.end()) continue;
            sourceIds.push_back(paths[prim]); targets.push_back(found->second);
        }
        if (!owned.close()) return false;
    }
    if (!scope.close()) return false;
    auto paths = resolve_paths(dict,sourceIds.data(),sourceIds.size());
    if (paths.size() != sourceIds.size()) return false;
    for (size_t i = 0; i < paths.size(); ++i) graph[targets[i]].instances.push_back(std::move(paths[i]));
    return resolve_native_instance_graph(graph,output);
}
} // namespace ovr::source
