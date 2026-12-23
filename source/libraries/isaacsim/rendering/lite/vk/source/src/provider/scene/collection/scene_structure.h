// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_acquisition.h"
#include "provider/source/attribute_reader.h"
#include <unordered_map>
namespace ovr::source { class SceneReadContext; class NativeInstances; class NumericSnapshotRead; }
namespace ovr::provider::collection {
using SchemaPrims = std::vector<std::pair<std::string, std::string>>;
struct SceneSchemaCensus {
    ovr::source::SourcePathIds identities;
    SchemaPrims geometry, gaussians, subsets;
    std::unordered_map<std::string, std::string> child_shaders;
};
struct MeshSubsetPartition {
    std::string subset_path;
    std::vector<int> faces;
};
struct SceneSubsetPartitions {
    std::unordered_map<std::string, std::string> fallback_bindings;
    std::unordered_map<std::string, std::vector<MeshSubsetPartition>> meshes;
};
std::optional<SceneSchemaCensus> collect_scene_schema_census(const ovr::source::SceneReadContext&,
    const ovr::source::NumericSnapshotRead* acquired = nullptr);
SceneSubsetPartitions collect_scene_subsets(const ovr::source::SceneReadContext&, const SchemaPrims&);
struct AcquiredSceneStructure {
    ovr::source::AcquiredSceneBatch data;
    SceneSchemaCensus schemas;
    SceneSubsetPartitions subsets;
};
// Read type membership, bindings, inclusion policy and transform inputs together;
// then acquire partition data only on discovered subsets and their prototypes.
// No geometry arrays or material expressions. The caller synchronizes the
// stage and supplies its current native-instance census for the entire call.
std::optional<AcquiredSceneStructure> acquire_scene_structure(
    ovstage_instance_t*, ovstage_ordinal_t, const ovr::source::NativeInstances&,
    ovr::source::SourcePathIds* = nullptr);
}
