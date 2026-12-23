// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_structure.h"

namespace ovr::provider::collection {
// Decisions already made while acquiring one synchronized scene. Assembly
// consumes these containers instead of repeating discovery and binding reads.
// Never reuse after a source change or a build attempt; no SDK memory is borrowed.
struct SceneAssemblyPlan {
    ovstage_instance_t* owner = nullptr;
    ovstage_ordinal_t ordinal = 0;
    bool minimal = false;
    SceneSchemaCensus schemas;
    SceneSubsetPartitions subsets;
    std::unordered_map<std::string, std::string> material_by_prim;
    std::unordered_map<std::string, std::string> shader_by_material;
};
}
