// SPDX-License-Identifier: Apache-2.0
#include "context.h"
#include "deformation_acquisition.h"

namespace ovr::provider::collection {
namespace {
using Paths = std::unordered_set<std::string>;
void include_ancestors(const std::string& path, Paths& paths) {
    for (std::string current = path; !current.empty() && current != "/";) {
        if (!paths.insert(current).second) break;
        const auto slash = current.rfind('/');
        if (slash == std::string::npos || slash == 0) break;
        current.resize(slash);
    }
}
using TargetCache = std::unordered_map<std::string, std::string>;
std::string inherited_target(const ovr::source::SceneReadContext& context,
                             const std::string& path, const char* relationship,
                             TargetCache& cache) {
    std::vector<std::string> visited;
    std::string target;
    for (std::string current = path; !current.empty() && current != "/";) {
        if (const auto found = cache.find(current); found != cache.end()) {
            target = found->second;
            break;
        }
        // Cache shared ancestors, not negative entries for every mesh leaf.
        if (current != path) visited.push_back(current);
        target = read_str_attr_unmapped(context, current, relationship);
        if (!target.empty()) {
            if (const auto dot = target.rfind('.'); dot != std::string::npos) target.resize(dot);
            if (target.empty() || target.front() != '/') target.clear();
            break;
        }
        const auto slash = current.rfind('/');
        if (slash == std::string::npos || slash == 0) break;
        current.resize(slash);
    }
    for (auto& ancestor : visited) cache.emplace(std::move(ancestor), target);
    return target;
}
}
std::optional<ovr::source::AcquiredSceneBatch> acquire_deformation_inputs(
        const ovr::source::SceneReadContext& structural, const std::vector<std::string>& meshes) {
    using namespace ovr::source;
    AcquiredSceneBatch result{{}, AcquisitionCoverage(structural.sourceStage(), structural.readOrdinal())};
    if (!structural.mayHaveAttribute("skel:skeleton")) return result;
    Paths influences, skeletons, skeleton_ancestors;
    TargetCache skeleton_targets, animation_targets;
    for (const auto& mesh : meshes) {
        auto target = inherited_target(structural, mesh, "skel:skeleton", skeleton_targets);
        if (target.empty()) continue;
        include_ancestors(mesh, influences);
        include_ancestors(target, skeleton_ancestors);
        skeletons.insert(std::move(target));
    }
    const auto acquire = [&](const Paths& paths, const std::set<std::string>& attributes) {
        Paths backing = paths;
        if (const auto* instances = structural.nativeInstances())
            for (const auto& path : paths) backing.insert(instances->backing_path(path));
        return acquireSceneBatch(structural.sourceStage(), structural.readOrdinal(),
                                 {backing.begin(), backing.end()}, attributes);
    };
    auto mesh_data = acquire(influences, {"primvars:skel:jointIndices", "primvars:skel:jointWeights",
                                         "primvars:skel:geomBindTransform", "skel:joints"});
    if (!mesh_data) return std::nullopt;
    result.merge(std::move(*mesh_data));
    auto poses = acquire(skeletons, {"joints", "bindTransforms", "restTransforms"});
    if (!poses) return std::nullopt;
    result.merge(std::move(*poses));
    auto bindings = acquire(skeleton_ancestors, {"skel:animationSource"});
    if (!bindings) return std::nullopt;
    result.merge(std::move(*bindings));
    const auto context = SceneReadContext(structural.sourceStage(), structural.readOrdinal(),
        result.values, nullptr, structural.nativeInstances()).withAcquisitionCoverage(result.coverage);
    Paths animations;
    for (const auto& skeleton : skeletons) {
        auto target = inherited_target(context, skeleton, "skel:animationSource", animation_targets);
        if (!target.empty()) animations.insert(std::move(target));
    }
    auto animation_data = acquire(animations, {"joints", "translations", "rotations", "scales"});
    if (!animation_data) return std::nullopt;
    result.merge(std::move(*animation_data));
    return result;
}
}
