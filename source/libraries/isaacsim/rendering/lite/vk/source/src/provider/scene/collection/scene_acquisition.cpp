// SPDX-License-Identifier: Apache-2.0
#include "scene_acquisition.h"
#include "core/wall_profile.h"
#include "scene_structure.h"
#include "deformation_acquisition.h"
#include "material_acquisition.h"
#include "mesh_geometry.h"
#include "display_properties.h"
#include "schema_census.h"
#include "provider/source/native_instances.h"

namespace ovr::provider::collection {
std::optional<ovr::source::AcquiredSceneBatch> acquire_scene_inputs(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const ovr::source::NativeInstances& instances, bool minimal, ovr::source::SourcePathIds* source_ids, SceneAssemblyPlan* prepared) {
    using namespace ovr::source;
    ovr::detail::WallProfile wall("scene-acquisition", ordinal);
    if (source_ids) *source_ids = {};
    if (prepared) *prepared = {};
    SourcePathIds identities;
    auto structure = acquire_scene_structure(stage, ordinal, instances, &identities);
    if (!structure) return std::nullopt;
    wall.mark("structure-transforms");
    std::vector<MeshSurfaceRequest> surfaces;
    std::vector<std::string> meshes, display_paths;
    std::unordered_set<std::string> namespaces{"/"};
    const auto include_namespace = [&](const std::string& path) {
        namespaces.insert(path);
        namespaces.insert(instances.backing_path(path));
    };
    for (const auto& [path, schema] : structure->schemas.geometry) {
        MeshSurfaceRequest request{path, {}};
        if (const auto subsets = structure->subsets.meshes.find(path); subsets != structure->subsets.meshes.end())
            for (const auto& partition : subsets->second) {
                request.subsets.push_back(partition.subset_path);
                display_paths.push_back(partition.subset_path);
            }
        surfaces.push_back(std::move(request));
        display_paths.push_back(path);
        if (schema == "Mesh") meshes.push_back(path);
        else include_namespace(path);
    }
    const auto structural = SceneReadContext(stage, ordinal, structure->data.values, nullptr, &instances)
        .withAcquisitionCoverage(structure->data.coverage).indexedSnapshot();
    auto material_plan = plan_mesh_surfaces(structural, surfaces, structure->schemas.child_shaders,
                                              minimal, structure->subsets.fallback_bindings);
    if (!material_plan) return std::nullopt;
    wall.mark("material-uv-plan");
    SchemaPrims specialized;
    std::unordered_set<std::string> seen;
    for (const char* schema : {"PointInstancer", "RectLight", "DistantLight",
                              "SphereLight", "DiskLight", "CylinderLight", "DomeLight"})
        if (!collect_schema(structural, schema, specialized, seen)) return std::nullopt;
    for (const auto& [path, schema] : specialized) include_namespace(path);
    for (const auto& [path, schema] : structure->schemas.gaussians) include_namespace(path);
    wall.mark("specialized-census");
    auto deformation = acquire_deformation_inputs(structural, meshes);
    if (!deformation) return std::nullopt;
    wall.mark("deformation");
    auto requests = std::move(material_plan->requests);
    std::unordered_set<std::string> mesh_paths;
    for (const auto& path : meshes) {
        mesh_paths.insert(path);
        mesh_paths.insert(instances.backing_path(path));
    }
    requests.push_back({{mesh_paths.begin(), mesh_paths.end()},
                       {meshCoreAttributes.begin(), meshCoreAttributes.end()}});
    auto display_requests = plan_display_properties(display_paths, instances);
    for (auto& request : display_requests) requests.push_back(std::move(request));
    wall.mark("payload-plan");
    auto payloads = acquireSceneBatches(stage, ordinal, requests, &identities);
    if (!payloads) return std::nullopt;
    wall.mark("geometry-display-uv");
    const auto payload_context = SceneReadContext(stage, ordinal, payloads->values, nullptr, &instances)
        .withAcquisitionCoverage(payloads->coverage).indexedSnapshot();
    auto normals = acquire_mesh_fallback_normals(payload_context, meshes, instances, &identities);
    if (!normals) return std::nullopt;
    payloads->merge(std::move(*normals));
    wall.mark("fallback-normals");
    auto other = acquirePrimNamespaces(stage, ordinal, {namespaces.begin(), namespaces.end()});
    if (!other) return std::nullopt;
    wall.mark("specialized-values");
    auto result = std::move(structure->data);
    result.merge(std::move(material_plan->surfaces.data));
    result.merge(std::move(*payloads));
    result.merge(std::move(*deformation));
    result.merge(std::move(*other));
    wall.mark("merge");
    if (source_ids) *source_ids = std::move(identities);
    if (prepared) {
        *prepared = {stage, ordinal, minimal, std::move(structure->schemas),
            std::move(structure->subsets), std::move(material_plan->surfaces.material_by_prim),
            std::move(material_plan->surfaces.shader_by_material)};
    }
    return result;
}
}
