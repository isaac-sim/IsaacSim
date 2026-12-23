// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "material_properties.h"
#include <array>
#include <optional>
#include <set>

namespace ovr::provider::collection {

// Shared by geometry consumption and acquisition planning; preserve exporter
// alias precedence when no material explicitly names a coordinate set.
// Marks a UV set requested by an MDL texture space (material_coordinates):
// optional on each mesh, read as primvars:stN or primvars:st_N.
inline constexpr const char* mdlUvSetPrefix = "mdl-uv-set:";
inline constexpr const char* defaultMeshUvNames[] = {
    "primvars:st", "primvars:st_0", "primvars:st0", "primvars:UVMap", "primvars:uv"};

// One mesh's surface and subset shaders share one coordinate stream. Resolve
// their profile-specific requirements before acquiring any UV payload. Callers
// group meshes with the same resulting attribute set into one source request.
std::set<std::string> mesh_uv_attributes(const std::string& selected);
std::set<std::string> mesh_uv_attributes(const ovr::source::SceneReadContext&,
                                       const std::vector<std::string>& shaders, bool minimal);

using TextureAffine = std::array<std::array<float, 3>, 2>;
struct TextureCoordinates {
    std::string image, output, primvar;
    // Authored USD coordinates; the publisher converts image/vertex V orientation.
    std::optional<TextureAffine> affine;
};
struct MaterialCoordinates {
    std::string primvar;
    std::array<TextureCoordinates, 7> textures;
    bool transformed() const;
};
// Resolve once per used shader and sealed scene build. Numeric transforms are
// material data; different UV sets still require multiple geometry streams.
MaterialCoordinates material_coordinates(const ovr::source::SceneReadContext& context,
                                         const std::string& shader, bool minimal);
// Legacy collectors cannot publish lookup transforms; keep explicit rejection.
std::string material_uv_primvar(const ovr::source::SceneReadContext& context,
                                const std::string& shader, bool minimal);

// Merge requirements for draws sharing one geometry UV stream (including
// face subsets). Never silently replace an already selected authored UV set.
void merge_uv_primvar(std::string& selected, const std::string& required,
                      const std::string& owner);

} // namespace ovr::provider::collection
