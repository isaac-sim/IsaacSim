// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics/DeformableBody.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{

namespace array = isaacsim::common::array;

namespace
{

/** @brief Nodal-state attributes, whose names differ between surface and volume bodies. */
struct NodalAttributes
{
    std::string_view positions;
    std::string_view velocities;
    std::string_view restPositions;
    std::string_view elementIndices;
};

constexpr NodalAttributes g_kSurfaceAttributes{ "sim-positions", "sim-velocities", "rest-positions",
                                                "surface-deformable-body:sim-element-indices" };
constexpr NodalAttributes g_kVolumeAttributes{ "sim-nodal-positions", "sim-nodal-velocities", "rest-nodal-positions",
                                               "volume-deformable-body:sim-element-indices" };

constexpr std::string_view g_kDeformableBodyApi = "OmniPhysicsDeformableBodyAPI";
constexpr std::string_view g_kAutoDeformableBodyApi = "PhysxAutoDeformableBodyAPI";
constexpr std::string_view g_kCollisionApi = "PhysicsCollisionAPI";
constexpr std::string_view g_kResetXformStack = "!resetXformStack!";

/** @brief USD names that depend on the kind of deformable body. */
struct KindNames
{
    std::string_view label; ///< Kind name used in error messages.
    std::string_view meshType; ///< Type of the simulation mesh.
    std::string_view simulationApi; ///< API schema of the simulation mesh.
};

constexpr KindNames g_kSurfaceNames{ "surface", "Mesh", "OmniPhysicsSurfaceDeformableSimAPI" };
constexpr KindNames g_kVolumeNames{ "volume", "TetMesh", "OmniPhysicsVolumeDeformableSimAPI" };

const NodalAttributes& getNodalAttributes(bool surface)
{
    return surface ? g_kSurfaceAttributes : g_kVolumeAttributes;
}

const KindNames& getKindNames(bool surface)
{
    return surface ? g_kSurfaceNames : g_kVolumeNames;
}

/** @brief How a wrapped prim is set up as a deformable body. */
enum class Setup
{
    eNone, ///< The prim already is a deformable body of the requested kind.
    eMesh, ///< The prim is its own simulation mesh.
    eHierarchy, ///< The prim becomes the root of an auto-deformable hierarchy.
};

/** @brief Setup of one wrapped prim, decided before any prim is modified. */
struct SetupPlan
{
    std::string path;
    Setup setup = Setup::eNone;
    std::string cookingSourcePath; ///< Cooking source mesh of an auto-deformable hierarchy.
    std::vector<std::string> visualPaths; ///< Point-based prims that follow an auto-deformable hierarchy.
};

/** @brief Count the entries of an array-valued attribute of a single prim. */
size_t countEntries(const Prim& prim, const std::string& attribute)
{
    const array::Array values = std::get<array::Array>(prim.getAttributeValues(attribute)).at(0);
    return values.ndim() == 0 ? 0 : static_cast<size_t>(values.shape()[0]);
}

/** @brief Count the elements of a mesh: tetrahedra of a @c TetMesh, faces of any other mesh. */
size_t countElements(const Prim& mesh)
{
    return countEntries(mesh, mesh.isA("TetMesh").item<bool>() ? "tetVertexIndices" : "faceVertexCounts");
}

/** @brief Find the first descendant of @p root (breadth-first) with the given API schema and type. */
std::optional<std::string> findDescendant(const std::shared_ptr<interfaces::IContext>& context,
                                          const std::string& root,
                                          std::string_view schemaApi,
                                          std::string_view schemaType)
{
    return isaacsim::client::utils::getFirstMatchingChildPrim(
        context, root,
        [&](const std::string& path)
        {
            const Prim prim(context, path, /*resolvePaths=*/false);
            return prim.hasApi(std::string(schemaApi)).item<bool>() && prim.isA(std::string(schemaType)).item<bool>();
        });
}

/** @brief Whether a prim is a rigid or deformable body, which cannot be nested in another body. */
bool isBody(const std::shared_ptr<interfaces::IContext>& context, const std::string& path)
{
    const Prim prim(context, path, /*resolvePaths=*/false);
    return prim.hasApi("PhysicsRigidBodyAPI").item<bool>() || prim.hasApi(std::string(g_kDeformableBodyApi)).item<bool>();
}

/** @brief Whether a prim discards the transforms of its ancestors. */
bool resetsXformStack(const Prim& prim)
{
    if (!prim.isA("Xformable").item<bool>())
    {
        return false;
    }
    const auto values = prim.getAttributeValues("xformOpOrder");
    const auto* operations = std::get_if<std::vector<std::vector<std::string>>>(&values);
    if (operations == nullptr || operations->empty())
    {
        return false;
    }
    const std::vector<std::string>& order = operations->front();
    return std::find(order.begin(), order.end(), g_kResetXformStack) != order.end();
}

/**
 * @brief List the point-based prims of a hierarchy, which follow the deformation of its simulation mesh.
 * @details Subtrees whose root discards the ancestor transforms do not move with the hierarchy, so they are skipped.
 */
std::vector<std::string> listPointBasedPrims(const std::shared_ptr<interfaces::IContext>& context, const std::string& root)
{
    std::vector<std::string> result;
    std::vector<std::string> pending{ root };
    while (!pending.empty())
    {
        const std::string path = std::move(pending.back());
        pending.pop_back();
        const Prim prim(context, path, /*resolvePaths=*/false);
        if (path != root && resetsXformStack(prim))
        {
            continue;
        }
        if (prim.isA("PointBased").item<bool>())
        {
            result.push_back(path);
        }
        const std::vector<std::string> children = prim.getChildren().at(0);
        pending.insert(pending.end(), children.rbegin(), children.rend());
    }
    return result;
}

/**
 * @brief Compute the boundary triangles of a tetrahedral mesh, as @c UsdGeomTetMesh::ComputeSurfaceFaces does.
 * @param[in] tetrahedra Vertex indices of the tetrahedra, four per tetrahedron.
 * @param[in] leftHanded Whether the mesh orientation is left-handed, which reverses the face winding.
 * @return Vertex indices of the faces that belong to a single tetrahedron, three per face, wound outward.
 */
std::vector<int32_t> computeSurfaceFaces(const std::vector<int32_t>& tetrahedra, bool leftHanded)
{
    // Corners of the four faces of a tetrahedron (v0, v1, v2, v3), wound outward for a right-handed mesh.
    constexpr std::array<std::array<size_t, 3>, 4> faceCorners{ { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } } };
    std::vector<std::array<int32_t, 3>> faces;
    faces.reserve(tetrahedra.size());
    std::map<std::array<int32_t, 3>, size_t> occurrences;
    for (size_t offset = 0; offset + 4 <= tetrahedra.size(); offset += 4)
    {
        for (const auto& corners : faceCorners)
        {
            std::array<int32_t, 3> face{ tetrahedra[offset + corners[0]], tetrahedra[offset + corners[1]],
                                         tetrahedra[offset + corners[2]] };
            if (leftHanded)
            {
                std::swap(face[1], face[2]);
            }
            faces.push_back(face);
            std::sort(face.begin(), face.end());
            ++occurrences[face];
        }
    }
    // A face shared by two tetrahedra is interior.
    std::vector<int32_t> surface;
    for (const auto& face : faces)
    {
        std::array<int32_t, 3> key = face;
        std::sort(key.begin(), key.end());
        if (occurrences.at(key) == 1)
        {
            surface.insert(surface.end(), face.begin(), face.end());
        }
    }
    return surface;
}

/** @brief Apply the default bind pose to a mesh of an auto-deformable hierarchy, optionally recording its points. */
void applyBindPose(const Prim& prim, bool recordPoints)
{
    prim.applyApi("OmniPhysicsDeformablePoseAPI", "default");
    prim.createAttribute("deformablePose:default:omniphysics:purposes", "token[]");
    prim.setAttributeValues(
        "deformablePose:default:omniphysics:purposes", std::vector<std::vector<std::string>>{ { "bindPose" } });
    if (recordPoints)
    {
        const array::Array points = std::get<array::Array>(prim.getAttributeValues("points"));
        prim.createAttribute("deformablePose:default:omniphysics:points", "point3f[]");
        prim.setAttributeValues("deformablePose:default:omniphysics:points", points);
    }
}

/** @brief Author the deformable schemas on a @c Mesh (surface) or @c TetMesh (volume) simulation mesh. */
void setUpSimulationMesh(const Prim& mesh, const KindNames& names, bool surface)
{
    const array::Array points = std::get<array::Array>(mesh.getAttributeValues("points"));
    array::Array elements =
        std::get<array::Array>(mesh.getAttributeValues(surface ? "faceVertexIndices" : "tetVertexIndices"));
    elements = elements.reshape({ 1, -1, surface ? 3 : 4 }).toDtype(array::Dtype::Int32());
    mesh.applyApi(std::string(g_kDeformableBodyApi));
    mesh.applyApi(std::string(names.simulationApi));
    mesh.setAttributeValues("omniphysics:restShapePoints", points);
    mesh.setAttributeValues(surface ? "omniphysics:restTriVtxIndices" : "omniphysics:restTetVtxIndices", elements);
    mesh.applyApi(std::string(g_kCollisionApi));
    if (!surface)
    {
        // Element collision filters require the surface of the tetrahedral mesh.
        const auto orientation = std::get<std::vector<std::string>>(mesh.getAttributeValues("orientation"));
        const bool leftHanded = !orientation.empty() && orientation.front() == "leftHanded";
        const std::vector<int32_t> faces =
            computeSurfaceFaces(elements.flatten().get<std::vector<int32_t>>(), leftHanded);
        mesh.setAttributeValues("surfaceFaceVertexIndices", array::Array(faces).reshape({ 1, -1, 3 }));
    }
}

} // namespace

DeformableBody::DeformableBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, Kind kind)
    : isaacsim::client::prims::Xform(std::move(context), paths, std::nullopt), m_kind(kind)
{
}

array::Array DeformableBody::_areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                        const interfaces::Paths& paths,
                                        Kind kind)
{
    const KindNames& names = getKindNames(kind == Kind::eSurface);
    const Prim prims(context, paths);
    std::vector<bool> result;
    result.reserve(prims.paths().size());
    for (const std::string& path : prims.paths())
    {
        const Prim prim(context, path, /*resolvePaths=*/false);
        const bool isMesh = prim.isA(std::string(names.meshType)).item<bool>() &&
                            prim.hasApi(std::string(names.simulationApi)).item<bool>();
        const bool isHierarchy = prim.hasApi(std::string(g_kAutoDeformableBodyApi)).item<bool>() &&
                                 findDescendant(context, path, names.simulationApi, names.meshType);
        result.push_back(prim.hasApi(std::string(g_kDeformableBodyApi)).item<bool>() && (isMesh || isHierarchy));
    }
    return array::Array(result).reshape({ -1, 1 });
}

void DeformableBody::_applyDeformableSchemas() const
{
    const bool surface = m_kind == Kind::eSurface;
    const KindNames& names = getKindNames(surface);
    const KindNames& otherNames = getKindNames(!surface);

    // Validate every prim before modifying any, so that an invalid prim leaves the stage unchanged.
    std::vector<std::string> sortedPaths = m_paths;
    std::sort(sortedPaths.begin(), sortedPaths.end());
    const auto duplicate = std::adjacent_find(sortedPaths.begin(), sortedPaths.end());
    if (duplicate != sortedPaths.end())
    {
        throw std::invalid_argument("The prim at path " + *duplicate + " is wrapped more than once");
    }
    std::vector<SetupPlan> plans;
    plans.reserve(m_paths.size());
    for (const std::string& path : m_paths)
    {
        const Prim prim(m_context, path, /*resolvePaths=*/false);
        SetupPlan plan;
        plan.path = path;
        if (prim.hasApi("PhysicsRigidBodyAPI").item<bool>())
        {
            throw std::invalid_argument("The prim at path " + path +
                                        " has the Rigid Body API, which conflicts with the Deformable Body API");
        }
        const bool deformable = prim.hasApi(std::string(g_kDeformableBodyApi)).item<bool>();
        if (prim.isA(std::string(otherNames.meshType)).item<bool>())
        {
            throw std::invalid_argument("The prim at path " + path + " is a " + std::string(otherNames.meshType) +
                                        ", which cannot be a " + std::string(names.label) + " deformable body");
        }
        if (prim.isA(std::string(names.meshType)).item<bool>())
        {
            if (deformable)
            {
                if (!prim.hasApi(std::string(names.simulationApi)).item<bool>())
                {
                    throw std::runtime_error("The prim at path " + path + " has the Deformable Body API, but not the " +
                                             std::string(names.simulationApi) + " schema");
                }
                plans.push_back(std::move(plan));
                continue;
            }
            if (surface)
            {
                const array::Array counts =
                    std::get<array::Array>(prim.getAttributeValues("faceVertexCounts")).at(0).flatten();
                if (counts.size() == 0)
                {
                    throw std::invalid_argument("The Mesh prim at path " + path + " has no faces");
                }
                if (array::any(counts != 3).item<bool>())
                {
                    throw std::invalid_argument(
                        "The Mesh prim at path " + path +
                        " has non-triangular faces. Nest it under an Xform and set up the Xform instead");
                }
                if (countEntries(prim, "faceVertexIndices") != 3 * counts.size())
                {
                    throw std::invalid_argument("The Mesh prim at path " + path +
                                                " has a face vertex index count that does not match its faces");
                }
            }
            else if (countEntries(prim, "tetVertexIndices") == 0)
            {
                throw std::invalid_argument("The TetMesh prim at path " + path + " has no tetrahedra");
            }
            plan.setup = Setup::eMesh;
        }
        else if (prim.isA("Imageable").item<bool>() && !prim.isA("Gprim").item<bool>())
        {
            if (deformable)
            {
                if (!prim.hasApi(std::string(g_kAutoDeformableBodyApi)).item<bool>())
                {
                    throw std::runtime_error("The prim at path " + path +
                                             " has the Deformable Body API, but is not an auto-deformable hierarchy");
                }
                if (!findDescendant(m_context, path, names.simulationApi, names.meshType))
                {
                    throw std::runtime_error(
                        "The prim at path " + path + " has the Deformable Body API, but no descendant " +
                        std::string(names.meshType) + " with the " + std::string(names.simulationApi) + " schema");
                }
                plans.push_back(std::move(plan));
                continue;
            }
            // The cooking source is the first mesh that follows the hierarchy.
            plan.visualPaths = listPointBasedPrims(m_context, path);
            const auto cookingSource =
                std::find_if(plan.visualPaths.begin(), plan.visualPaths.end(),
                             [this](const std::string& visualPath)
                             { return Prim(m_context, visualPath, /*resolvePaths=*/false).isA("Mesh").item<bool>(); });
            if (cookingSource == plan.visualPaths.end())
            {
                throw std::runtime_error("The prim at path " + path +
                                         " has no descendant Mesh to generate the deformable body meshes from");
            }
            std::vector<std::string> generatedPaths{ path + "/simulation_mesh" };
            if (!surface)
            {
                generatedPaths.push_back(path + "/collision_mesh");
            }
            const auto existingPaths = std::get<0>(Prim::resolvePaths(m_context, generatedPaths));
            if (!existingPaths.empty())
            {
                throw std::runtime_error("Cannot generate the deformable body meshes of the prim at path " + path +
                                         ": the prim at path " + existingPaths.front() + " already exists");
            }
            plan.setup = Setup::eHierarchy;
            plan.cookingSourcePath = *cookingSource;
        }
        else
        {
            throw std::invalid_argument("The prim at path " + path + " is neither a " + std::string(names.meshType) +
                                        " nor an Imageable that is not a Gprim, such as an Xform");
        }
        // Bodies cannot be nested: neither an ancestor nor a descendant may be a rigid or deformable body.
        const auto isOtherBody = [this](const std::string& other) { return isBody(m_context, other); };
        const std::optional<std::string> conflict =
            isaacsim::client::utils::getFirstMatchingParentPrim(m_context, path, isOtherBody);
        const std::optional<std::string> nested =
            conflict ? conflict : isaacsim::client::utils::getFirstMatchingChildPrim(m_context, path, isOtherBody);
        if (nested)
        {
            throw std::invalid_argument("The prim at path " + path + " cannot be a deformable body: the prim at path " +
                                        *nested + " is a rigid or deformable body");
        }
        plans.push_back(std::move(plan));
    }

    for (const SetupPlan& plan : plans)
    {
        const Prim prim(m_context, plan.path, /*resolvePaths=*/false);
        if (plan.setup == Setup::eMesh)
        {
            setUpSimulationMesh(prim, names, surface);
        }
        else if (plan.setup == Setup::eHierarchy)
        {
            prim.applyApi(std::string(g_kAutoDeformableBodyApi));
            prim.setRelationshipTargets("physxDeformableBody:cookingSourceMesh", { { plan.cookingSourcePath } });
            if (!surface)
            {
                prim.applyApi("PhysxAutoDeformableHexahedralMeshAPI");
            }
            const std::string simulationPath = plan.path + "/simulation_mesh";
            const std::string collisionPath = surface ? simulationPath : plan.path + "/collision_mesh";
            _definePrims(m_context, simulationPath, std::string(names.meshType));
            const Prim simulationMesh(m_context, simulationPath, /*resolvePaths=*/false);
            simulationMesh.applyApi(std::string(names.simulationApi));
            if (!surface)
            {
                _definePrims(m_context, collisionPath, "TetMesh");
            }
            const Prim collisionMesh(m_context, collisionPath, /*resolvePaths=*/false);
            collisionMesh.applyApi(std::string(g_kCollisionApi));
            // The visual geometry was collected before the simulation and collision meshes were defined.
            for (const std::string& visualPath : plan.visualPaths)
            {
                applyBindPose(Prim(m_context, visualPath, /*resolvePaths=*/false), /*recordPoints=*/true);
            }
            applyBindPose(simulationMesh, /*recordPoints=*/false);
            if (!surface)
            {
                applyBindPose(collisionMesh, /*recordPoints=*/false);
            }
            // The Deformable Body API is applied last, once the hierarchy is complete.
            prim.applyApi(std::string(g_kDeformableBodyApi));
        }
    }
}

std::vector<DeformableBody::MeshLayout> DeformableBody::_readMeshLayouts(const std::optional<array::Array>& indices,
                                                                         bool countSizes) const
{
    const bool surface = m_kind == Kind::eSurface;
    const KindNames& names = getKindNames(surface);
    std::vector<MeshLayout> layouts;
    for (const std::string& path : _resolveIndexedPaths(indices))
    {
        MeshLayout layout;
        if (Prim(m_context, path, /*resolvePaths=*/false).isA(std::string(names.meshType)).item<bool>())
        {
            layout.simulationPath = path;
            layout.collisionPath = path;
        }
        else
        {
            const std::optional<std::string> simulationPath =
                findDescendant(m_context, path, names.simulationApi, names.meshType);
            if (!simulationPath)
            {
                throw std::runtime_error("Unable to find the simulation mesh of the " + std::string(names.label) +
                                         " deformable body at path " + path);
            }
            layout.simulationPath = *simulationPath;
            layout.collisionPath = *simulationPath;
            if (!surface)
            {
                const std::optional<std::string> collisionPath =
                    findDescendant(m_context, path, g_kCollisionApi, "TetMesh");
                if (!collisionPath)
                {
                    throw std::runtime_error(
                        "Unable to find the collision mesh of the volume deformable body at path " + path);
                }
                layout.collisionPath = *collisionPath;
            }
        }
        if (countSizes)
        {
            const Prim simulationMesh(m_context, layout.simulationPath, /*resolvePaths=*/false);
            const Prim collisionMesh(m_context, layout.collisionPath, /*resolvePaths=*/false);
            layout.simulationNodes = countEntries(simulationMesh, "points");
            layout.collisionNodes = countEntries(collisionMesh, "points");
            if (layout.simulationNodes == 0 || layout.collisionNodes == 0)
            {
                throw std::runtime_error("The meshes of the deformable body at path " + path +
                                         " have no points: the physics engine generates the meshes of an "
                                         "auto-deformable hierarchy when it cooks it");
            }
            layout.simulationElements = countElements(simulationMesh);
            layout.collisionElements = countElements(collisionMesh);
        }
        layouts.push_back(std::move(layout));
    }
    return layouts;
}

std::vector<std::string> DeformableBody::getSimulationMeshPaths(const std::optional<array::Array>& indices) const
{
    std::vector<std::string> result;
    for (MeshLayout& layout : _readMeshLayouts(indices, /*countSizes=*/false))
    {
        result.push_back(std::move(layout.simulationPath));
    }
    return result;
}

std::vector<std::string> DeformableBody::getCollisionMeshPaths(const std::optional<array::Array>& indices) const
{
    std::vector<std::string> result;
    for (MeshLayout& layout : _readMeshLayouts(indices, /*countSizes=*/false))
    {
        result.push_back(std::move(layout.collisionPath));
    }
    return result;
}

size_t DeformableBody::numNodesPerElement() const
{
    return m_kind == Kind::eSurface ? 3 : 4;
}

std::pair<size_t, size_t> DeformableBody::numNodesPerBody() const
{
    std::pair<size_t, size_t> result{ 0, 0 };
    for (const MeshLayout& layout : _readMeshLayouts(std::nullopt, /*countSizes=*/true))
    {
        result.first = std::max(result.first, layout.simulationNodes);
        result.second = std::max(result.second, layout.collisionNodes);
    }
    return result;
}

std::pair<size_t, size_t> DeformableBody::numElementsPerBody() const
{
    std::pair<size_t, size_t> result{ 0, 0 };
    for (const MeshLayout& layout : _readMeshLayouts(std::nullopt, /*countSizes=*/true))
    {
        result.first = std::max(result.first, layout.simulationElements);
        result.second = std::max(result.second, layout.collisionElements);
    }
    return result;
}

array::Array DeformableBody::getElementIndices(const std::optional<array::Array>& indices) const
{
    const NodalAttributes& attributes = getNodalAttributes(m_kind == Kind::eSurface);
    return std::get<array::Array>(this->getAttributeValues(std::string(attributes.elementIndices), indices));
}

array::Array DeformableBody::getNodalPositions(const std::optional<array::Array>& indices) const
{
    const NodalAttributes& attributes = getNodalAttributes(m_kind == Kind::eSurface);
    return std::get<array::Array>(this->getAttributeValues(std::string(attributes.positions), indices));
}

void DeformableBody::setNodalPositions(const array::Array& positions, const std::optional<array::Array>& indices) const
{
    const NodalAttributes& attributes = getNodalAttributes(m_kind == Kind::eSurface);
    setAttributeValues(std::string(attributes.positions), positions, indices);
}

array::Array DeformableBody::getRestNodalPositions(const std::optional<array::Array>& indices) const
{
    const NodalAttributes& attributes = getNodalAttributes(m_kind == Kind::eSurface);
    return std::get<array::Array>(this->getAttributeValues(std::string(attributes.restPositions), indices));
}

array::Array DeformableBody::getNodalVelocities(const std::optional<array::Array>& indices) const
{
    const NodalAttributes& attributes = getNodalAttributes(m_kind == Kind::eSurface);
    return std::get<array::Array>(this->getAttributeValues(std::string(attributes.velocities), indices));
}

void DeformableBody::setNodalVelocities(const array::Array& velocities, const std::optional<array::Array>& indices) const
{
    const NodalAttributes& attributes = getNodalAttributes(m_kind == Kind::eSurface);
    setAttributeValues(std::string(attributes.velocities), velocities, indices);
}

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
