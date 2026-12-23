// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "attribute_reader.h"
#include "scene_attributes.h"
#include "scene_acquisition.h"
#include "stage_api.h"
#include "core/wall_profile.h"

namespace ovr::source {
namespace {
bool read_paths(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                const std::vector<std::string>& paths, PulledScene* out,
                const std::set<std::string>* requested, bool raster_only = true,
                const SourcePathIds* source_ids = nullptr) {
    out->clear();
    if (!stage) return false;
    if (requested && requested->empty()) return true;
    if (paths.empty()) return true;
    ovr::detail::WallProfile wall("path-acquisition", ordinal);
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) return false;
    struct Resources {
        ovstage_instance_t* stage;
        path_dictionary_instance_t* dictionary;
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        PullQuery query;
        ovstage_query_result_t result{};
        bool has_result = false;
        bool releaseResult() {
            if (!has_result) return true;
            has_result = false;
            return ovstage_release_query_result(stage, &result) == OVSTAGE_OK;
        }
        bool close() {
            bool okay = releaseResult();
            if (!clear_pull_query(&query, "path snapshot query release")) okay = false;
            if (list != OVX_INVALID_PRIMPATH_LIST) {
                if (path_dictionary_release_path_list_reference(dictionary, list).status != OVX_API_SUCCESS)
                    okay = false;
                list = OVX_INVALID_PRIMPATH_LIST;
            }
            return okay;
        }
        ~Resources() { (void)close(); }
    } owned{stage, dictionary};
    std::vector<ovx_primpath_t> ids;
    if (source_ids) {
        if (source_ids->owner != stage) {
            set_be_err("Path acquisition source-ID owner mismatch");
            return false;
        }
        ids.reserve(paths.size());
        for (const auto& path : paths) {
            const auto found = source_ids->paths.find(path);
            if (found == source_ids->paths.end()) { ids.clear(); break; }
            ids.push_back(found->second);
        }
    }
    if (!ids.empty()) {
        if (path_dictionary_create_path_list_from_paths(dictionary, ids.data(), ids.size(),
                &owned.list).status != OVX_API_SUCCESS) return false;
    } else {
        // A new/absent path may not have emitted any initial rows. Preserve
        // the ordinary public string lookup, including absence coverage.
        std::vector<ovx_string_t> names;
        names.reserve(paths.size());
        for (const auto& path : paths) names.push_back({path.data(), path.size()});
        if (path_dictionary_create_path_list_from_strings(dictionary, names.data(),
                names.size(), &owned.list).status != OVX_API_SUCCESS) return false;
    }
    wall.mark("path-list");
    owned.query.owner = stage;
    if (ovstage_query_from_path_list(stage, owned.list, &owned.query.query) != OVSTAGE_OK ||
        owned.query.query == OVSTAGE_INVALID_QUERY_HANDLE) return false;
    wall.mark("query");
    std::set<std::string> attributes;
    if (requested) {
        attributes = *requested;
        owned.query.prim_count = paths.size();
    } else {
        if (ovstage_fetch_query_result(stage, owned.query.query, OVSTAGE_TIMEOUT_INFINITE,
                                      &owned.result) != OVSTAGE_OK) return false;
        owned.has_result = true;
        owned.query.prim_count = owned.result.total_prim_count;
        for (size_t i = 0; i < owned.result.attribute_count; ++i) {
            std::string name;
            if (!dict_token_string(dictionary, owned.result.attributes[i], &name)) return false;
            if (!raster_only || rasterSceneAttribute(name)) attributes.insert(std::move(name));
        }
        if (!owned.releaseResult()) return false;
    }
    wall.mark("attributes");
    // Material graph completion is unnecessary for product/camera metadata.
    const KnownReadPaths known{stage, ids, paths};
    bool okay = pull_scene(stage, ordinal, out, nullptr, &attributes, true,
                      &owned.query, nullptr, !requested, nullptr, false,
                      false, nullptr, {}, ReadPayload::Values, nullptr,
                      ids.empty() ? nullptr : &known);
    wall.mark("read");
    if (!owned.close()) okay = false;
    wall.mark("release");
    if (!okay) out->clear();
    return okay;
}
} // namespace

bool pull_paths(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                const std::vector<std::string>& paths, PulledScene* out) {
    return read_paths(stage, ordinal, paths, out, nullptr);
}

std::optional<AcquiredSceneBatch> acquireSceneBatch(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::vector<std::string>& paths, const std::set<std::string>& attributes,
        const SourcePathIds* source_ids) {
    AcquiredSceneBatch result{{}, AcquisitionCoverage(stage, ordinal)};
    if (!read_paths(stage, ordinal, paths, &result.values, &attributes, true, source_ids)) return std::nullopt;
    result.coverage.includeBatch({paths.begin(), paths.end()},
                                 {attributes.begin(), attributes.end()});
    return result;
}

std::optional<AcquiredSceneBatch> acquireSceneBatches(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::vector<SceneReadRequest>& requests, const SourcePathIds* source_ids) {
    if (!stage) return std::nullopt;
    // Intern request combinations instead of allocating a membership vector
    // per prim. Paths borrow request storage for this synchronous operation.
    // A transition adds one request to an existing combination; duplicate paths
    // within that request leave the combination unchanged.
    struct Layout {
        size_t last_request;
        std::set<std::string> attributes;
    };
    std::vector<Layout> layouts{{requests.size(), {}}};
    std::map<std::pair<size_t, size_t>, size_t> transitions;
    std::unordered_map<std::string_view, size_t> memberships;
    for (size_t i = 0; i < requests.size(); ++i) {
        if (requests[i].attributes.empty()) continue;
        for (const auto& path : requests[i].paths) {
            auto& index = memberships[path];
            if (layouts[index].last_request == i) continue;
            const auto key = std::make_pair(index, i);
            auto [transition, inserted] = transitions.try_emplace(key, layouts.size());
            if (inserted) {
                auto attributes = layouts[index].attributes;
                attributes.insert(requests[i].attributes.begin(), requests[i].attributes.end());
                layouts.push_back({i, std::move(attributes)});
            }
            index = transition->second;
        }
    }
    std::map<std::set<std::string>, std::vector<std::string>> groups;
    std::vector<std::vector<std::string>*> destinations(layouts.size());
    for (const auto& [path, index] : memberships) {
        auto*& destination = destinations[index];
        if (!destination) destination = &groups[layouts[index].attributes];
        destination->emplace_back(path);
    }
    AcquiredSceneBatch result{{}, AcquisitionCoverage(stage, ordinal)};
    for (const auto& [attributes, paths] : groups) {
        PulledScene values;
        if (!read_paths(stage, ordinal, paths, &values, &attributes, true, source_ids)) return std::nullopt;
        // Each prim belongs to exactly one unioned request group. Transfer
        // its node directly; no repeated column merge or payload copy.
        result.values.merge(values);
        result.coverage.includeBatch({paths.begin(), paths.end()},
                                     {attributes.begin(), attributes.end()});
    }
    return result;
}

std::optional<AcquiredSceneBatch> acquireAttributeDomain(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal, const std::string& attribute) {
    if (!stage || attribute.empty()) return std::nullopt;
    AcquiredSceneBatch result{{}, AcquisitionCoverage(stage, ordinal)};
    struct QueryOwner {
        PullQuery query;
        ~QueryOwner() { (void)clear_pull_query(&query, "attribute domain release"); }
    } owner;
    owner.query.owner = stage;
    ovstage_predicate_t predicate{};
    predicate.attribute.string = {attribute.data(), attribute.size()};
    predicate.op = OVSTAGE_FILTER_OP_HAS;
    ovstage_filter_t filter{&predicate, 1};
    const auto request = ovstage_query(stage, &filter, nullptr, 0, &owner.query.query);
    if (!inst_complete(stage, request, "attribute domain query") ||
        owner.query.query == OVSTAGE_INVALID_QUERY_HANDLE) return std::nullopt;
    ovstage_query_result_t membership{};
    if (ovstage_fetch_query_result(stage, owner.query.query, OVSTAGE_TIMEOUT_INFINITE,
                                   &membership) != OVSTAGE_OK) return std::nullopt;
    owner.query.prim_count = membership.total_prim_count;
    if (ovstage_release_query_result(stage, &membership) != OVSTAGE_OK) return std::nullopt;
    std::set<std::string> names{attribute};
    const bool read = pull_scene(stage, ordinal, &result.values, nullptr, &names, true,
                                &owner.query, nullptr, false, nullptr, false);
    const bool released = clear_pull_query(&owner.query, "attribute domain release");
    if (!read || !released) return std::nullopt;
    result.coverage.includeAllPrims({attribute});
    return result;
}

std::optional<AcquiredSceneBatch> acquirePrimNamespaces(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::vector<std::string>& paths) {
    AcquiredSceneBatch result{{}, AcquisitionCoverage(stage, ordinal)};
    if (!read_paths(stage, ordinal, paths, &result.values, nullptr, false)) return std::nullopt;
    result.coverage.includeCompletePrims({paths.begin(), paths.end()});
    return result;
}
namespace {
std::optional<AcquiredSceneBatch> acquireGlobalSceneInputs(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal, bool structure,
        SourcePathIds* source_ids) {
    if (source_ids) *source_ids = {};
    if (!stage) return std::nullopt;
    AcquiredSceneBatch result{{}, AcquisitionCoverage(stage, ordinal)};
    std::set<std::string> required(transformStateAttributes.begin(), transformStateAttributes.end());
    required.insert("xformOpOrder");
    if (structure) required.insert(sceneStructureAttributes.begin(), sceneStructureAttributes.end());
    auto discovered = required;
    DeferredTransformRead deferred;
    if (!pull_scene(stage, ordinal, &result.values, nullptr, &discovered, false,
                    nullptr, nullptr, false, structure ? structureAndTransformAttribute : transformSceneAttribute,
                    false, true, source_ids, {}, ReadPayload::Values, &deferred)) return std::nullopt;
    required.erase("xformOpOrder");
    result.coverage.includeAllPrims({required.begin(), required.end()});
    result.coverage.includeAllPrimsExcept({"xformOpOrder"}, {"xformOp:"},
                                        std::move(deferred.skipped_prims));
    return result;
}

} // namespace
std::optional<AcquiredSceneBatch> acquireTransformAttributes(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal) {
    return acquireGlobalSceneInputs(stage, ordinal, false, nullptr);
}
std::optional<AcquiredSceneBatch> acquireStructureAndTransforms(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal, SourcePathIds* source_ids) {
    return acquireGlobalSceneInputs(stage, ordinal, true, source_ids);
}

} // namespace ovr::source
