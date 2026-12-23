// SPDX-License-Identifier: Apache-2.0
#include "context.h"
#include "material_acquisition.h"
#include "material_binding_memo.h"

namespace ovr::provider::collection {
std::optional<AcquiredMaterialBindings> acquire_bound_material_graph(
        const ovr::source::SceneReadContext& context, const std::vector<std::string>& paths,
        const std::unordered_map<std::string, std::string>& subset_fallback) {
    MaterialBindingMemo memo;
    std::unordered_map<std::string, std::string> bindings;
    std::unordered_set<std::string> distinct;
    std::vector<std::string> roots;
    for (const auto& path : paths) {
        if (path.empty()) throw std::invalid_argument("Empty material binding acquisition path");
        if (bindings.count(path)) continue;
        auto material = bound_material_path(context, path, subset_fallback, memo);
        if (!material.empty() && distinct.insert(material).second) roots.push_back(material);
        bindings.emplace(path, std::move(material));
    }
    auto graph = acquire_material_graph(context.sourceStage(), context.readOrdinal(), roots,
                                       context.nativeInstances());
    if (!graph) return std::nullopt;
    return AcquiredMaterialBindings{std::move(*graph), std::move(bindings)};
}

std::optional<ovr::source::AcquiredSceneBatch> acquire_material_graph(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::vector<std::string>& roots, const ovr::source::NativeInstances* instances) {
    using namespace ovr::source;
    if (!stage) return std::nullopt;
    const NativeInstances empty_instances;
    const auto& mapping = instances ? *instances : empty_instances;
    AcquiredSceneBatch result{{}, AcquisitionCoverage(stage, ordinal)};
    std::unordered_set<std::string> visited;
    std::vector<std::string> pending;
    const auto enqueue = [&](const std::string& path) {
        if (!path.empty() && visited.insert(path).second) pending.push_back(path);
    };
    for (const auto& path : roots) enqueue(path);
    while (!pending.empty()) {
        auto frontier = std::move(pending);
        pending.clear();
        std::vector<std::string> requested;
        std::unordered_set<std::string> unique;
        for (const auto& path : frontier) {
            for (const auto& source : {path, mapping.backing_path(path)}) {
                if (!result.coverage.coversCompletePrim(source) && unique.insert(source).second)
                    requested.push_back(source);
            }
        }
        auto batch = acquirePrimNamespaces(stage, ordinal, requested);
        if (!batch) return std::nullopt;
        // Requested namespaces are disjoint from previously acquired ones.
        // Transfer map nodes without copying columns or their payloads.
        result.values.merge(batch->values);
        result.coverage.includeCompletePrims({requested.begin(), requested.end()});
        const auto context = SceneReadContext(stage, ordinal, result.values, nullptr, &mapping)
                                 .withAcquisitionCoverage(result.coverage);
        for (const auto& path : frontier) {
            std::unordered_set<std::string> properties;
            for (const auto& source : {path, mapping.backing_path(path)}) {
                const auto found = result.values.find(source);
                if (found == result.values.end()) continue;
                for (const auto& [name, column] : found->second) {
                    if (column.deleted || (!name.starts_with("inputs:") && !name.starts_with("outputs:")))
                        continue;
                    properties.insert(name.ends_with(".connect") ? name.substr(0, name.size()-8) : name);
                }
            }
            for (const auto& property : properties) {
                const auto target = texture_input_connection(context, path, property);
                if (!target.empty()) enqueue(connection_prim_path(target));
            }
        }
    }
    return result;
}
}
