// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "attribute_value.h"
#include "provider/source/scene_acquisition.h"
#include <array>
namespace ovr::source { class NativeInstances; }
namespace ovr::provider::collection {
inline constexpr const char* meshPoints = "points";
inline constexpr const char* meshFaceCounts = "faceVertexCounts";
inline constexpr const char* meshFaceIndices = "faceVertexIndices";
inline constexpr const char* meshNormals = "normals";
inline constexpr const char* meshFallbackNormals = "primvars:normals";
inline constexpr std::array meshCoreAttributes{meshPoints, meshFaceCounts, meshFaceIndices, meshNormals};
// Same borrowed inputs used by production assembly and staged acquisition.
// Keep the source snapshot and this holder alive through mesh decoding.
struct MeshGeometryInputs {
    AttributeValue points, counts, indices, normals;
    bool read(const ovr::source::SceneReadContext& context, const std::string& path) {
        if (!points.read(context, path, meshPoints) || points.empty()) return false;
        counts.read(context, path, meshFaceCounts);
        indices.read(context, path, meshFaceIndices);
        if (!normals.read(context, path, meshNormals) || normals.empty())
            normals.read(context, path, meshFallbackNormals);
        return true;
    }
};
std::optional<ovr::source::AcquiredSceneBatch> acquire_mesh_fallback_normals(
    const ovr::source::SceneReadContext&, const std::vector<std::string>&,
    const ovr::source::NativeInstances&, const ovr::source::SourcePathIds* = nullptr);
// Logical mesh opinions and prototype storage are both acquired. Only meshes
// lacking primary normals acquire primvars:normals; no UV or unrelated primvar
// payloads are included. Caller supplies the synchronized native census.
std::optional<ovr::source::AcquiredSceneBatch> acquire_mesh_geometry(
    ovstage_instance_t*, ovstage_ordinal_t, const std::vector<std::string>&,
    const ovr::source::NativeInstances&);
}
