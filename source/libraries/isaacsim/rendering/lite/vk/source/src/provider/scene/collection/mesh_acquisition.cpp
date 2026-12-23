// SPDX-License-Identifier: Apache-2.0
#include "material_acquisition.h"
#include "core/wall_profile.h"
#include "material_coordinates.h"
#include "mesh_geometry.h"
#include "material_terminals.h"
#include "provider/source/native_instances.h"
#include <unordered_map>
#include <unordered_set>

namespace ovr::provider::collection {
namespace {
// Input mesh and shader strings outlive this synchronous planner. Borrow their
// names while selecting coordinates; only the returned request paths are owned.
class MeshUvPlanner {
    struct Selection { const std::string* path; std::string uv; };
    const ovr::source::SceneReadContext& context_;
    bool minimal_;
    std::unordered_map<std::string_view, std::string> shader_uvs_;
    std::unordered_map<std::string_view, Selection> mesh_uvs_;
public:
    MeshUvPlanner(const ovr::source::SceneReadContext& context, bool minimal, size_t meshes)
        : context_(context), minimal_(minimal) { mesh_uvs_.reserve(meshes); }
    std::string& mesh(const std::string& path) {
        if (path.empty()) throw std::invalid_argument("Empty mesh acquisition path");
        return mesh_uvs_.try_emplace(path, Selection{&path, {}}).first->second.uv;
    }
    void shader(std::string& selected, const std::string& shader, const std::string& path) {
        auto [found, inserted] = shader_uvs_.try_emplace(shader);
        if (inserted) found->second = material_coordinates(context_, shader, minimal_).primvar;
        merge_uv_primvar(selected, found->second, path);
    }
    std::vector<ovr::source::SceneReadRequest> finish() {
        // Merge duplicate mesh assignments before grouping; incompatible subset
        // coordinate streams must fail rather than silently select one of them.
        std::map<std::string, std::unordered_set<std::string>> groups;
        for (const auto& [name, selection] : mesh_uvs_) {
            auto& paths = groups[selection.uv];
            paths.insert(*selection.path);
            if (const auto* instances = context_.nativeInstances())
                paths.insert(instances->backing_path(*selection.path));
        }
        std::vector<ovr::source::SceneReadRequest> requests;
        requests.reserve(groups.size());
        for (auto& [selected, paths] : groups) {
            ovr::source::SceneReadRequest request{{}, mesh_uv_attributes(selected)};
            request.paths.reserve(paths.size());
            while (!paths.empty()) {
                auto node = paths.extract(paths.begin());
                request.paths.push_back(std::move(node.value()));
            }
            requests.push_back(std::move(request));
        }
        return requests;
    }
};
}

std::vector<ovr::source::SceneReadRequest> plan_mesh_uvs(
        const ovr::source::SceneReadContext& context,
        const std::vector<MeshMaterialAssignment>& assignments, bool minimal) {
    MeshUvPlanner planner(context, minimal, assignments.size());
    for (const auto& assignment : assignments) {
        auto& selected = planner.mesh(assignment.path);
        for (const auto& shader : assignment.shaders)
            planner.shader(selected, shader, assignment.path);
    }
    return planner.finish();
}

std::optional<ovr::source::AcquiredSceneBatch> acquire_mesh_uvs(
        const ovr::source::SceneReadContext& context,
        const std::vector<MeshMaterialAssignment>& assignments, bool minimal) {
    return ovr::source::acquireSceneBatches(context.sourceStage(), context.readOrdinal(),
                                           plan_mesh_uvs(context, assignments, minimal));
}

std::optional<PlannedMeshSurfaces> plan_mesh_surfaces(
        const ovr::source::SceneReadContext& structural,
        const std::vector<MeshSurfaceRequest>& meshes,
        const std::unordered_map<std::string, std::string>& child_shaders,
        bool minimal, const std::unordered_map<std::string, std::string>& subset_fallback) {
    using namespace ovr::source;
    ovr::detail::WallProfile wall("material-plan", structural.readOrdinal());
    std::vector<std::string> binding_paths;
    for (const auto& mesh : meshes) {
        if (mesh.path.empty()) throw std::invalid_argument("Empty mesh surface path");
        binding_paths.push_back(mesh.path);
        binding_paths.insert(binding_paths.end(), mesh.subsets.begin(), mesh.subsets.end());
    }
    wall.mark("binding-paths");
    auto bound = acquire_bound_material_graph(structural, binding_paths, subset_fallback);
    if (!bound) return std::nullopt;
    wall.mark("bindings-and-graph");
    auto& data = bound->graph;
    const auto context = [&] {
        return SceneReadContext(structural.sourceStage(), structural.readOrdinal(), data.values,
                                nullptr, structural.nativeInstances())
            .withAcquisitionCoverage(data.coverage);
    };
    std::unordered_map<std::string, std::string> shaders;
    std::vector<std::string> missing_terminals;
    const auto material_context = context();
    for (const auto& [path, material] : bound->material_by_prim) {
        if (material.empty() || shaders.count(material)) continue;
        auto shader = material_shader_path(material_context, material, child_shaders);
        // A census fallback may not be connected to the Material. Acquire its
        // complete graph explicitly before interpreting any texture inputs.
        if (!shader.empty() && !data.coverage.coversCompletePrim(shader))
            missing_terminals.push_back(shader);
        shaders.emplace(material, std::move(shader));
    }
    wall.mark("terminal-selection");
    if (!missing_terminals.empty()) {
        auto fallback = acquire_material_graph(structural.sourceStage(), structural.readOrdinal(),
                                               missing_terminals, structural.nativeInstances());
        if (!fallback) return std::nullopt;
        data.merge(std::move(*fallback));
    }
    wall.mark("fallback-graph");
    const auto coordinate_context = context();
    MeshUvPlanner planner(coordinate_context, minimal, meshes.size());
    for (const auto& mesh : meshes) {
        auto& selected = planner.mesh(mesh.path);
        const auto append = [&](const std::string& path) {
            const auto& material = bound->material_by_prim.at(path);
            if (material.empty()) return;
            const auto& shader = shaders.at(material);
            if (!shader.empty()) planner.shader(selected, shader, mesh.path);
        };
        append(mesh.path);
        for (const auto& subset : mesh.subsets) append(subset);
    }
    auto requests = planner.finish();
    wall.mark("coordinate-plan");
    return PlannedMeshSurfaces{{std::move(data), std::move(bound->material_by_prim), std::move(shaders)},
                               std::move(requests)};
}

std::optional<AcquiredMeshSurfaces> acquire_mesh_surfaces(
        const ovr::source::SceneReadContext& structural,
        const std::vector<MeshSurfaceRequest>& meshes,
        const std::unordered_map<std::string, std::string>& child_shaders,
        bool minimal, const std::unordered_map<std::string, std::string>& subset_fallback) {
    auto plan = plan_mesh_surfaces(structural, meshes, child_shaders, minimal, subset_fallback);
    if (!plan) return std::nullopt;
    auto uv = ovr::source::acquireSceneBatches(structural.sourceStage(), structural.readOrdinal(), plan->requests);
    if (!uv) return std::nullopt;
    plan->surfaces.data.merge(std::move(*uv));
    return std::move(plan->surfaces);
}


std::optional<ovr::source::AcquiredSceneBatch> acquire_mesh_geometry(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::vector<std::string>& meshes, const ovr::source::NativeInstances& instances) {
    using namespace ovr::source;
    std::unordered_set<std::string> requested;
    for (const auto& path : meshes) {
        if (path.empty()) throw std::invalid_argument("Empty geometry acquisition path");
        requested.insert(path);
        requested.insert(instances.backing_path(path));
    }
    auto data = acquireSceneBatch(stage, ordinal, {requested.begin(), requested.end()},
                                  {meshCoreAttributes.begin(), meshCoreAttributes.end()});
    if (!data) return std::nullopt;
    const auto context = SceneReadContext(stage, ordinal, data->values, nullptr, &instances)
        .withAcquisitionCoverage(data->coverage).indexedSnapshot();
    auto fallback = acquire_mesh_fallback_normals(context, meshes, instances);
    if (!fallback) return std::nullopt;
    data->merge(std::move(*fallback));
    return data;
}

std::optional<ovr::source::AcquiredSceneBatch> acquire_mesh_fallback_normals(
        const ovr::source::SceneReadContext& context, const std::vector<std::string>& meshes,
        const ovr::source::NativeInstances& instances, const ovr::source::SourcePathIds* source_ids) {
    ovr::detail::WallProfile wall("normal-dependencies", context.readOrdinal());
    std::unordered_set<std::string> requested;
    for (const auto& path : meshes) {
        const auto mesh = context.bindInstancePath(path, instances.backing_path(path));
        AttributeValue points, normals;
        if (!points.read(mesh, path, meshPoints) || points.empty()) continue;
        if (normals.read(mesh, path, meshNormals) && !normals.empty()) continue;
        requested.insert(path);
        requested.insert(instances.backing_path(path));
    }
    wall.mark("select");
    auto result = ovr::source::acquireSceneBatch(context.sourceStage(), context.readOrdinal(),
        {requested.begin(), requested.end()}, {meshFallbackNormals}, source_ids);
    wall.mark("read");
    return result;
}

}
