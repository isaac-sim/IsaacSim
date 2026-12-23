// SPDX-License-Identifier: Apache-2.0
#include "context.h"
#include "scene_structure.h"
#include "provider/source/numeric_snapshot_read.h"
#include "provider/source/path_name_reader.h"

namespace ovr::provider::collection {
std::optional<SceneSchemaCensus> collect_scene_schema_census(const ovr::source::SceneReadContext& context,
        const ovr::source::NumericSnapshotRead* acquired) {
    if (context.numericSnapshot()) {
        if (acquired && acquired != context.numericSnapshot()) return std::nullopt;
        acquired = context.numericSnapshot();
    }
    const bool supplied = acquired != nullptr;
    if (acquired && ((context.hasSnapshot() && !context.numericSnapshot()) ||
        !acquired->matches(context.sourceStage(), context.readOrdinal()))) return std::nullopt;
    // A live census reads the type column once without resolving every prim
    // name. Snapshot callers retain their already acquired type index.
    std::unordered_map<ovx_token_t, std::vector<ovx_primpath_t>> numeric_types;
    bool numeric_complete = false;
    if (!context.hasSnapshot() || context.numericSnapshot()) {
        std::optional<ovr::source::NumericSnapshotRead> owned;
        if (!acquired) {
            owned = ovr::source::NumericSnapshotRead::acquireAttributes(
                context.sourceStage(), context.readOrdinal(), {"usd-prim-type"});
            if (!owned) return std::nullopt;
            acquired = &*owned;
        }
        const auto type_attribute = ovr::source::scene_read_detail::intern_attr(
            context.sourceStage(), "usd-prim-type");
        if (!acquired->coversAttribute(type_attribute)) return std::nullopt;
        numeric_complete = true;
        for (const auto& [id, columns] : acquired->records()) {
            for (const auto& [attribute, value] : columns) {
                if (attribute != type_attribute || value.deleted) continue;
                if (value.is_array || value.dtype.code != kDLUInt || value.dtype.bits != 64 ||
                    value.dtype.lanes != 1 || value.bytes().size() != sizeof(ovx_token_t)) {
                    numeric_complete = false;
                    break;
                }
                ovx_token_t type{};
                std::memcpy(&type, value.bytes().data(), sizeof(type));
                numeric_types[type].push_back(id);
            }
            if (!numeric_complete) { numeric_types.clear(); break; }
        }
    }
    if (supplied && !numeric_complete) return std::nullopt;
    ovr::source::PathNameReader names(ovstage_get_path_dictionary(context.sourceStage()));
    SceneSchemaCensus result;
    result.identities.owner = context.sourceStage();
    const auto collect = [&](const char* schema, SchemaPrims& output,
                             std::unordered_set<std::string>& seen) {
        if (!numeric_complete) return collect_schema(context, schema, output, seen);
        const auto token = ovr::source::scene_read_detail::intern_attr(context.sourceStage(), schema);
        if (token == OVX_INVALID_TOKEN) return false;
        std::vector<std::string> paths;
        if (const auto found = numeric_types.find(token); found != numeric_types.end()) {
            paths.reserve(found->second.size());
            for (const auto id : found->second) {
                const auto* indexed = supplied && acquired->complete() ? acquired->primName(id) : nullptr;
                auto path = indexed ? *indexed : names.resolve(id);
                if (path.empty()) return false;
                result.identities.paths.emplace(path, id);
                paths.push_back(std::move(path));
            }
        }
        // Preserve namespace-order preferences for subset and shader selection.
        std::sort(paths.begin(), paths.end());
        for (auto& path : native_instances_for(context).expand(paths))
            if (seen.insert(path).second) output.emplace_back(std::move(path), schema);
        return true;
    };
    std::unordered_set<std::string> seen;
    if (!collect("GeomSubset", result.subsets, seen)) return std::nullopt;
    SchemaPrims shaders;
    seen.clear();
    if (!collect("Shader", shaders, seen)) return std::nullopt;
    for (const auto& [path, schema] : shaders) {
        const auto slash = path.rfind('/');
        if (slash == std::string::npos || slash == 0) continue;
        auto [entry, inserted] = result.child_shaders.try_emplace(path.substr(0, slash), path);
        // Preserve the existing preference, but only among actual Shader prims.
        if (!inserted && path.substr(slash + 1) == "Shader") entry->second = path;
    }
    seen.clear();
    for (const char* schema : {"Mesh", "Cube", "Sphere", "Cylinder", "Cone", "Capsule", "Plane"})
        if (!collect(schema, result.geometry, seen)) return std::nullopt;
    seen.clear();
    if (!collect("ParticleField3DGaussianSplat", result.gaussians, seen))
        return std::nullopt;
    return result;
}

SceneSubsetPartitions collect_scene_subsets(const ovr::source::SceneReadContext& context,
                                            const SchemaPrims& subsets) {
    SceneSubsetPartitions result;
    for (const auto& [path, schema] : subsets) {
        const auto bound = read_str_attr(context, path, "material:binding");
        if (bound.empty() || bound.front() != '/') continue;
        const auto slash = path.rfind('/');
        if (slash == std::string::npos || slash == 0) continue;
        const auto mesh = path.substr(0, slash);
        result.fallback_bindings.emplace(mesh, bound); // First subset wins.
        const auto element = read_str_attr(context, path, "elementType");
        if (!element.empty() && element != "face") continue;
        std::vector<uint8_t> bytes;
        if (!read_attr_host(context, path, "indices", bytes) || bytes.empty()) continue;
        MeshSubsetPartition partition{path, {}};
        partition.faces.resize(bytes.size() / sizeof(int));
        if (!partition.faces.empty())
            std::memcpy(partition.faces.data(), bytes.data(), partition.faces.size() * sizeof(int));
        result.meshes[mesh].push_back(std::move(partition));
    }
    return result;
}

std::optional<AcquiredSceneStructure> acquire_scene_structure(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const ovr::source::NativeInstances& instances, ovr::source::SourcePathIds* source_ids) {
    using namespace ovr::source;
    if (source_ids) *source_ids = {};
    SourcePathIds identities;
    auto inputs = acquireStructureAndTransforms(stage, ordinal, source_ids ? &identities : nullptr);
    if (!inputs) return std::nullopt;
    auto data = std::move(*inputs);
    auto schemas = collect_scene_schema_census(SceneReadContext(stage, ordinal, data.values, nullptr, &instances)
        .withAcquisitionCoverage(data.coverage).indexedSnapshot());
    if (!schemas) return std::nullopt;
    std::unordered_set<std::string> distinct;
    for (const auto& [path, schema] : schemas->subsets) {
        distinct.insert(path);
        distinct.insert(instances.backing_path(path));
    }
    auto partitions = acquireSceneBatch(stage, ordinal, {distinct.begin(), distinct.end()},
                                       {"indices", "elementType"});
    if (!partitions) return std::nullopt;
    data.merge(std::move(*partitions));
    auto subsets = collect_scene_subsets(SceneReadContext(stage, ordinal, data.values, nullptr, &instances)
        .withAcquisitionCoverage(data.coverage), schemas->subsets);
    if (source_ids) *source_ids = std::move(identities);
    return AcquiredSceneStructure{std::move(data), std::move(*schemas), std::move(subsets)};
}
}
