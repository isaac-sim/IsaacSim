// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/scene_acquisition.h"
#include <unordered_map>

namespace ovr::source { class NativeInstances; class SceneReadContext; }
namespace ovr::provider::collection {
// Acquire complete material namespaces in graph frontiers with an explicit
// native-instance mapping; the caller owns source synchronization.
// A null mapping means no instances, never the previous collector global state.
// Cycles are acquired once, then left to the material interpreter to diagnose.
// Failure publishes neither partial values nor coverage.
std::optional<ovr::source::AcquiredSceneBatch> acquire_material_graph(
    ovstage_instance_t*, ovstage_ordinal_t, const std::vector<std::string>& roots,
    const ovr::source::NativeInstances* instances = nullptr);
struct AcquiredMaterialBindings {
    ovr::source::AcquiredSceneBatch graph;
    std::unordered_map<std::string, std::string> material_by_prim;
};
// The input context covers bindings on mesh/subset paths and their ancestors.
// Prototype-aware inheritance is memoized once; graph reads cover only the
// distinct bound materials. Subset fallback remains an explicit caller input.
std::optional<AcquiredMaterialBindings> acquire_bound_material_graph(
    const ovr::source::SceneReadContext&, const std::vector<std::string>& paths,
    const std::unordered_map<std::string, std::string>& subset_fallback = {});

struct MeshMaterialAssignment {
    std::string path;
    // Surface and face-subset shaders all contribute to this mesh's UV stream.
    std::vector<std::string> shaders;
};
// Interpret each distinct shader once, reject incompatible UV streams, and
// acquire grouped logical/prototype coordinate columns. The context owns the
// material graph's source/ordinal and borrows its current instance census.
std::optional<ovr::source::AcquiredSceneBatch> acquire_mesh_uvs(
    const ovr::source::SceneReadContext&, const std::vector<MeshMaterialAssignment>&,
    bool minimal);
struct MeshSurfaceRequest {
    std::string path;
    std::vector<std::string> subsets;
};
struct AcquiredMeshSurfaces {
    ovr::source::AcquiredSceneBatch data;
    std::unordered_map<std::string, std::string> material_by_prim;
    std::unordered_map<std::string, std::string> shader_by_material;
};
// Material discovery completes before geometry payload reads. The request
// plan can be coalesced with geometry/display requirements at the same ordinal.
struct PlannedMeshSurfaces {
    AcquiredMeshSurfaces surfaces;
    std::vector<ovr::source::SceneReadRequest> requests;
};
std::optional<PlannedMeshSurfaces> plan_mesh_surfaces(
    const ovr::source::SceneReadContext&, const std::vector<MeshSurfaceRequest>&,
    const std::unordered_map<std::string, std::string>& child_shaders, bool minimal,
    const std::unordered_map<std::string, std::string>& subset_fallback = {});
// Resolve surface/subset bindings, acquire connected materials, select terminals,
// then acquire only their UV dependencies. child_shaders comes from the actual
// Shader schema census (the same fallback used by ordinary collection).
// Input covers inherited bindings; output covers material namespaces and mesh
// UVs only. Caller owns synchronization throughout; failures publish no result.
std::optional<AcquiredMeshSurfaces> acquire_mesh_surfaces(
    const ovr::source::SceneReadContext&, const std::vector<MeshSurfaceRequest>&,
    const std::unordered_map<std::string, std::string>& child_shaders,
    bool minimal,
    const std::unordered_map<std::string, std::string>& subset_fallback = {});

}
