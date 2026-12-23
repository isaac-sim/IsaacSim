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

#include "ArticulationAttributes.hpp"

#include "UsdOperations.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/usd/openusd/Schemas.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim::context::usd::details
{
namespace
{
using Strings = std::vector<std::string>;
constexpr float g_kDegreesToRadians = 0.01745329252f;
constexpr float g_kRadiansToDegrees = 57.29577951308f;
constexpr std::string_view g_kPrefix = "articulation:";

struct Topology
{
    std::string root;
    Strings dofs;
    Strings joints;
    Strings links;
    Strings jointTypes;
    Strings dofTypes;
    /// First joint whose degrees of freedom the provider does not model, or empty.
    std::string unsupportedJoint;
};

// Traverse in USD breadth-first namespace order, including the wrapper itself.
// TODO: scope the search by walking the `physics:body0`/`physics:body1` joint relationships instead of the namespace.
// TODO: attend to the physics:excludeFromArticulation attribute.
// TODO: identify mimic joints.
// TODO: report the unlocked axes of spherical and generic (D6) joints as DOFs.
Topology topology(const UsdOperations& ops, int64_t id, const std::string& path, bool rootOnly)
{
    Topology result;
    Strings subtree{ path };
    for (size_t index = 0; index < subtree.size(); ++index)
    {
        const auto& prim = subtree[index];
        if (result.root.empty() && ops.hasApi(id, prim, "PhysicsArticulationRootAPI", std::nullopt))
        {
            result.root = prim;
            if (rootOnly)
            {
                return result;
            }
        }
        if (!rootOnly && ops.hasApi(id, prim, "PhysicsRigidBodyAPI", std::nullopt))
        {
            result.links.push_back(prim);
        }
        if (!rootOnly && ops.isA(id, prim, "PhysicsJoint"))
        {
            const std::string type = ops.getTypeName(id, prim);
            static const std::map<std::string, std::string> s_kJointTypes{ { "PhysicsFixedJoint", "fixed" },
                                                                           { "PhysicsPrismaticJoint", "prismatic" },
                                                                           { "PhysicsRevoluteJoint", "revolute" },
                                                                           { "PhysicsSphericalJoint", "spherical" } };
            const auto found = s_kJointTypes.find(type);
            const std::string jointType = found == s_kJointTypes.end() ? "invalid" : found->second;
            result.joints.push_back(prim);
            result.jointTypes.push_back(jointType);
            if (jointType == "prismatic" || jointType == "revolute")
            {
                result.dofs.push_back(prim);
                result.dofTypes.emplace_back(jointType == "prismatic" ? "translation" : "rotation");
            }
            else if ((jointType == "spherical" || type == "PhysicsJoint") && result.unsupportedJoint.empty())
            {
                // An engine gives these joints one DOF per free axis, which the stage does not resolve yet.
                result.unsupportedJoint = prim;
            }
        }
        const auto children = ops.getChildren(id, prim);
        subtree.insert(subtree.end(), children.begin(), children.end());
    }
    if (result.root.empty())
    {
        throw interfaces::StatusError(interfaces::details::makeAbsent(
            path, interfaces::details::Absence::eAttribute, "No articulation root found for path: " + path));
    }
    return result;
}

std::vector<Topology> topologyRows(const UsdOperations& ops, int64_t id, const Strings& paths, bool rootsOnly = false)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.usd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "UsdContext.articulationTopology");

    std::vector<Topology> rows;
    rows.reserve(paths.size());
    std::unordered_map<std::string_view, size_t> priorRows;
    for (const auto& path : paths)
    {
        if (paths.size() > 1)
        {
            const auto [prior, inserted] = priorRows.try_emplace(path, rows.size());
            if (!inserted)
            {
                auto repeated = rows[prior->second];
                rows.push_back(std::move(repeated));
                continue;
            }
        }
        // Multiple distinct roots must also validate their joint and link counts.
        auto row = topology(ops, id, path, rootsOnly && paths.size() == 1);
        if (!rows.empty() &&
            (row.dofs.size() != rows.front().dofs.size() || row.joints.size() != rows.front().joints.size() ||
             row.links.size() != rows.front().links.size()))
        {
            throw std::invalid_argument("Non-homogeneous articulation counts at '" + path + "'");
        }
        rows.push_back(std::move(row));
    }
    return rows;
}

struct Component
{
    const char* attribute;
    float angularScale = 1.0f; // USD to context units.
};

// How a property's value follows from its USD attributes.
enum class Resolution
{
    eStored, ///< The component attribute holds the value.
    eArmature, ///< A positive per-axis armature, else newton:armature, else zero.
    eVelocityLimit, ///< The first finite per-axis, newton:velocityLimit or legacy limit, else unlimited.
};

struct Property
{
    const char* schema;
    std::vector<Component> components;
    bool onLinks = false;
    Resolution resolution = Resolution::eStored;
};

// Lower-precedence sources that the PhysX and Newton parsers read when the per-axis attribute holds no opinion.
constexpr const char* g_kNewtonArmature = "newton:armature";
constexpr const char* g_kNewtonVelocityLimit = "newton:velocityLimit";
constexpr const char* g_kLegacyVelocityLimit = "physxJoint:maxJointVelocity";

const std::map<std::string_view, Property> g_kProperties{
    { "dof-limits",
      { "", { { "physics:lowerLimit", g_kDegreesToRadians }, { "physics:upperLimit", g_kDegreesToRadians } } } },
    { "dof-friction-properties",
      { "PhysxJointAxisAPI:*",
        { { "physxJointAxis:*:staticFrictionEffort" },
          { "physxJointAxis:*:dynamicFrictionEffort" },
          { "physxJointAxis:*:viscousFrictionCoefficient", g_kRadiansToDegrees } } } },
    { "dof-drive-model-properties",
      { "PhysxDrivePerformanceEnvelopeAPI:*",
        { { "physxDrivePerformanceEnvelope:*:speedEffortGradient", g_kDegreesToRadians },
          { "physxDrivePerformanceEnvelope:*:maxActuatorVelocity", g_kDegreesToRadians },
          { "physxDrivePerformanceEnvelope:*:velocityDependentResistance", g_kRadiansToDegrees } } } },
    { "dof-armatures", { "PhysxJointAxisAPI:*", { { "physxJointAxis:*:armature" } }, false, Resolution::eArmature } },
    { "drive-types", { "PhysicsDriveAPI:*", { { "drive:*:physics:type" } } } },
    { "dof-max-velocities",
      { "PhysxJointAxisAPI:*",
        { { "physxJointAxis:*:maxJointVelocity", g_kDegreesToRadians } },
        false,
        Resolution::eVelocityLimit } },
    { "dof-max-forces", { "PhysicsDriveAPI:*", { { "drive:*:physics:maxForce" } } } },
    { "dof-stiffnesses", { "PhysicsDriveAPI:*", { { "drive:*:physics:stiffness", g_kRadiansToDegrees } } } },
    { "dof-dampings", { "PhysicsDriveAPI:*", { { "drive:*:physics:damping", g_kRadiansToDegrees } } } },
    { "dof-position-targets", { "PhysicsDriveAPI:*", { { "drive:*:physics:targetPosition", g_kDegreesToRadians } } } },
    { "dof-velocity-targets", { "PhysicsDriveAPI:*", { { "drive:*:physics:targetVelocity", g_kDegreesToRadians } } } },
    { "masses", { "PhysicsMassAPI", { { "physics:mass" } }, true } },
    { "inv-masses", { "PhysicsMassAPI", { { "physics:mass" } }, true } },
    { "disable-gravities", { "PhysxRigidBodyAPI", { { "physxRigidBody:disableGravity" } }, true } }
};

std::string instanceName(std::string name, const std::string& axis)
{
    const auto pos = name.find('*');
    if (pos != std::string::npos)
    {
        name.replace(pos, 1, axis);
    }
    return name;
}

std::vector<int64_t> valueShape(const std::vector<Topology>& rows, const Property& property)
{
    std::vector<int64_t> shape{ static_cast<int64_t>(rows.size()),
                                static_cast<int64_t>(rows.empty()     ? 0 :
                                                     property.onLinks ? rows.front().links.size() :
                                                                        rows.front().dofs.size()) };
    if (property.components.size() > 1)
    {
        shape.push_back(static_cast<int64_t>(property.components.size()));
    }
    return shape;
}

bool takeSuffix(std::string_view& field, std::string_view suffix)
{
    if (field.size() < suffix.size() || field.substr(field.size() - suffix.size()) != suffix)
    {
        return false;
    }
    field.remove_suffix(suffix.size());
    return true;
}

bool metadataField(std::string_view field)
{
    return field == "prim-paths" || field == "dof-paths" || field == "joint-paths" || field == "link-paths" ||
           field == "dof-names" || field == "joint-names" || field == "link-names" || field == "dof-types" ||
           field == "joint-types" || field == "num-dofs" || field == "num-joints" || field == "num-links";
}

// Whether a field has one entry per DOF. A property is per DOF unless it describes links.
bool isDofField(std::string_view field, const Property* property)
{
    return property ? !property->onLinks : field == "num-dofs" || field.substr(0, 4) == "dof-";
}

void requireModelledDofs(const std::vector<Topology>& rows, std::string_view name)
{
    for (const auto& row : rows)
    {
        if (!row.unsupportedJoint.empty())
        {
            throw interfaces::StatusError(interfaces::Status{
                interfaces::StatusCode::eNotSupported,
                "Cannot read or write '" + std::string(name) + "': the stage does not resolve the DOFs of joint '" +
                    row.unsupportedJoint + "'; read it from the physics engine while it simulates",
                {} });
        }
    }
}

interfaces::Values readMetadata(const std::vector<Topology>& rows, std::string_view field)
{
    if (field == "prim-paths")
    {
        Strings paths;
        for (const auto& row : rows)
        {
            paths.push_back(row.root);
        }
        return paths;
    }
    const bool joints = field.find("joint") != std::string_view::npos;
    const bool links = field.find("link") != std::string_view::npos;
    if (field.substr(0, 4) == "num-")
    {
        const auto& first = rows.front();
        const auto count = links ? first.links.size() : joints ? first.joints.size() : first.dofs.size();
        return array::Array(std::vector<int64_t>(rows.size(), static_cast<int64_t>(count)));
    }
    interfaces::Values::NestedStringList values;
    values.reserve(rows.size());
    for (const auto& row : rows)
    {
        const Strings& elements = links ? row.links : joints ? row.joints : row.dofs;
        if (field == "joint-types" || field == "dof-types")
        {
            values.push_back(joints ? row.jointTypes : row.dofTypes);
        }
        else if (field.find("-names") != std::string_view::npos)
        {
            auto& names = values.emplace_back();
            for (const auto& element : elements)
            {
                names.push_back(element.substr(element.rfind('/') + 1));
            }
        }
        else
        {
            values.push_back(elements);
        }
    }
    return values;
}

// Members sharing a USD attribute can be read or written in one backend call. Keep each scalar's
// offset and unit scale so that mixed angular/linear joints retain their articulation order.
struct Cells
{
    Strings paths;
    std::vector<size_t> offsets;
    std::vector<float> scales;
    std::string schema;
};

std::map<std::string, Cells> groupCells(const std::vector<Topology>& rows,
                                        const Property& property,
                                        const std::vector<int64_t>* columns = nullptr)
{
    std::map<std::string, Cells> groups;
    size_t offset = 0;
    for (const auto& row : rows)
    {
        const auto& elements = property.onLinks ? row.links : row.dofs;
        for (size_t j = 0; j < (columns ? columns->size() : elements.size()); ++j)
        {
            const size_t i = columns ? static_cast<size_t>((*columns)[j]) : j;
            const bool angular = !property.onLinks && row.dofTypes[i] == "rotation";
            const std::string axis = angular ? "angular" : "linear";
            for (const auto& component : property.components)
            {
                auto& cells = groups[instanceName(component.attribute, axis)];
                cells.schema = instanceName(property.schema, axis);
                cells.paths.push_back(elements[i]);
                cells.offsets.push_back(offset++);
                cells.scales.push_back(angular ? component.angularScale : 1.f);
            }
        }
    }
    return groups;
}

float driveCode(const std::string& token)
{
    return token == "force" ? 1.f : token == "acceleration" ? 2.f : 0.f;
}

// Resolve a schema's default without applying the API to the user's joint or link.
float schemaFallback(const std::string& type, const Strings& schemas, const std::string& attribute)
{
    for (const auto& def : isaacsim::usd::openusd::getSchemaAttributes(type, schemas))
    {
        if (def.name == attribute && def.fallback)
        {
            if (const auto* value = std::get_if<array::Array>(&*def.fallback))
            {
                return value->item<float>();
            }
            return driveCode(std::get<std::string>(*def.fallback));
        }
    }
    throw std::invalid_argument("No schema value for '" + attribute + "' on '" + type + "'");
}

std::vector<float> numericRows(const interfaces::Values::Storage& storage)
{
    if (const auto* tokens = std::get_if<Strings>(&storage))
    {
        std::vector<float> values;
        values.reserve(tokens->size());
        for (const auto& token : *tokens)
        {
            values.push_back(driveCode(token));
        }
        return values;
    }
    if (const auto* token = std::get_if<std::string>(&storage))
    {
        return { driveCode(*token) };
    }
    if (const auto* numeric = std::get_if<array::Array>(&storage))
    {
        return numeric->flatten().get<std::vector<float>>();
    }
    throw std::invalid_argument("Expected one scalar per articulation member");
}

void readCells(const UsdOperations& ops,
               int64_t id,
               const std::string& attribute,
               const Cells& cells,
               std::string_view field,
               std::vector<float>& output,
               interfaces::IData* data,
               std::optional<interfaces::Timestamp> time)
{
    Strings stored;
    std::vector<size_t> indices;
    std::map<std::pair<std::string, Strings>, float> defaults;
    auto store = [&](size_t i, float value)
    {
        output[cells.offsets[i]] =
            field == "inv-masses" ? interfaces::details::inverseMass(value) : value * cells.scales[i];
    };
    if (data)
    {
        const auto result = data->read(interfaces::Query(cells.paths), attribute, time);
        if (result)
        {
            const auto values = numericRows(result.getValue().getStorage());
            for (size_t i = 0; i < cells.paths.size(); ++i)
            {
                store(i, values.at(i));
            }
            return;
        }
        if (time || interfaces::details::getAbsence(result.getError()) != interfaces::details::Absence::eAttribute)
        {
            throw interfaces::StatusError(result.getError());
        }
    }
    for (size_t i = 0; i < cells.paths.size(); ++i)
    {
        const auto& path = cells.paths[i];
        if (data)
        {
            auto result = data->read(interfaces::Query(Strings{ path }), attribute, time);
            if (result)
            {
                store(i, numericRows(result.getValue().getStorage()).at(0));
                continue;
            }
            if (interfaces::details::getAbsence(result.getError()) != interfaces::details::Absence::eAttribute)
            {
                throw interfaces::StatusError(std::move(result.getError()));
            }
        }
        else if (ops.hasPrimAttributeValue(id, path, attribute))
        {
            stored.push_back(path);
            indices.push_back(i);
            continue;
        }
        auto schemas = ops.getAppliedSchemas(id, path);
        const bool applied = std::find(schemas.begin(), schemas.end(), cells.schema) != schemas.end();
        if (field == "dof-friction-properties" || (!applied && field == "dof-drive-model-properties"))
        {
            continue;
        }
        if (!data && &ops == &getOperations(Backend::eOvStage))
        {
            // Standalone OVStage exposes its stored columns. Local and remote contexts can supply schema defaults.
            throw interfaces::StatusError(
                interfaces::details::makeAbsent(path, interfaces::details::Absence::eAttribute,
                                                "Attribute not found: '" + attribute + "' at '" + path + "'"));
        }
        if (!applied && !cells.schema.empty())
        {
            schemas.push_back(cells.schema);
        }
        auto key = std::make_pair(ops.getTypeName(id, path), std::move(schemas));
        auto [found, inserted] = defaults.try_emplace(key, 0.f);
        if (inserted)
        {
            found->second = schemaFallback(key.first, key.second, attribute);
        }
        store(i, found->second);
    }
    if (stored.empty())
    {
        return;
    }
    const auto values = ops.getPrimAttributeValues(id, stored, attribute);
    if (const auto* tokens = std::get_if<Strings>(&values))
    {
        for (size_t i = 0; i < indices.size(); ++i)
        {
            store(indices[i], driveCode(tokens->at(i)));
        }
        return;
    }
    const auto numeric = std::get<array::Array>(values).flatten().get<std::vector<float>>();
    for (size_t i = 0; i < indices.size(); ++i)
    {
        store(indices[i], numeric.at(i));
    }
}

// Each member's value of an attribute, or no value where the member neither authors nor publishes it.
std::vector<std::optional<float>> readPresent(const UsdOperations& ops,
                                              int64_t id,
                                              const std::string& attribute,
                                              const Strings& paths,
                                              interfaces::IData* data,
                                              std::optional<interfaces::Timestamp> time)
{
    std::vector<std::optional<float>> values(paths.size());
    if (data)
    {
        const auto all = data->read(interfaces::Query(paths), attribute, time);
        if (all)
        {
            const auto rows = numericRows(all.getValue().getStorage());
            for (size_t i = 0; i < paths.size(); ++i)
            {
                values[i] = rows.at(i);
            }
            return values;
        }
        if (interfaces::details::getAbsence(all.getError()) != interfaces::details::Absence::eAttribute)
        {
            throw interfaces::StatusError(all.getError());
        }
        for (size_t i = 0; i < paths.size(); ++i)
        {
            auto one = data->read(interfaces::Query(Strings{ paths[i] }), attribute, time);
            if (one)
            {
                values[i] = numericRows(one.getValue().getStorage()).at(0);
            }
            else if (interfaces::details::getAbsence(one.getError()) != interfaces::details::Absence::eAttribute)
            {
                throw interfaces::StatusError(std::move(one.getError()));
            }
        }
        return values;
    }
    Strings present;
    std::vector<size_t> rows;
    for (size_t i = 0; i < paths.size(); ++i)
    {
        if (ops.hasPrimAttributeValue(id, paths[i], attribute))
        {
            present.push_back(paths[i]);
            rows.push_back(i);
        }
    }
    if (!present.empty())
    {
        const auto stored = std::visit([](const auto& value) { return interfaces::Values(value); },
                                       ops.getPrimAttributeValues(id, present, attribute));
        const auto numeric = numericRows(stored.getStorage());
        for (size_t i = 0; i < rows.size(); ++i)
        {
            values[rows[i]] = numeric.at(i);
        }
    }
    return values;
}

// Whether a velocity limit is an opinion. ovphysx treats infinity and FLT_MAX as no limit.
bool isLimited(const std::optional<float>& value)
{
    return value && std::isfinite(*value) && *value < std::numeric_limits<float>::max();
}

// Whether a per-axis value displaces the lower-precedence sources. ovphysx uses only a positive armature.
bool isEffective(Resolution resolution, const std::optional<float>& value)
{
    return resolution == Resolution::eArmature ? value && *value > 0.f : isLimited(value);
}

struct ResolvedSources
{
    std::vector<std::optional<float>> axis;
    std::vector<std::optional<float>> newton;
    std::vector<std::optional<float>> legacy;
};

ResolvedSources readSources(const UsdOperations& ops,
                            int64_t id,
                            const std::string& attribute,
                            const Strings& paths,
                            Resolution resolution,
                            interfaces::IData* data,
                            std::optional<interfaces::Timestamp> time)
{
    const bool armature = resolution == Resolution::eArmature;
    ResolvedSources sources{ readPresent(ops, id, attribute, paths, data, time),
                             readPresent(
                                 ops, id, armature ? g_kNewtonArmature : g_kNewtonVelocityLimit, paths, data, time),
                             {} };
    sources.legacy = armature ? std::vector<std::optional<float>>(paths.size()) :
                                readPresent(ops, id, g_kLegacyVelocityLimit, paths, data, time);
    return sources;
}

// The value that the physics parsers resolve for one member, in USD units.
float resolveSources(Resolution resolution, const ResolvedSources& sources, size_t i)
{
    if (resolution == Resolution::eArmature)
    {
        return isEffective(resolution, sources.axis[i]) ? *sources.axis[i] : sources.newton[i].value_or(0.f);
    }
    for (const auto* source : { &sources.axis[i], &sources.newton[i], &sources.legacy[i] })
    {
        if (isLimited(*source))
        {
            return **source;
        }
    }
    return std::numeric_limits<float>::infinity();
}

// Read the value that the physics parsers resolve from the per-axis, Newton and legacy attributes.
void readResolvedCells(const UsdOperations& ops,
                       int64_t id,
                       const std::string& attribute,
                       const Cells& cells,
                       Resolution resolution,
                       std::vector<float>& output,
                       interfaces::IData* data,
                       std::optional<interfaces::Timestamp> time)
{
    const auto sources = readSources(ops, id, attribute, cells.paths, resolution, data, time);
    for (size_t i = 0; i < cells.paths.size(); ++i)
    {
        output[cells.offsets[i]] = resolveSources(resolution, sources, i) * cells.scales[i];
    }
}

void prepareAttribute(const UsdOperations& ops,
                      int64_t id,
                      const std::string& path,
                      const std::string& attribute,
                      const std::string& schema,
                      const std::string& valueType)
{
    if (!schema.empty())
    {
        const auto colon = schema.find(':');
        auto instance = colon == std::string::npos ? std::nullopt : std::optional<std::string>(schema.substr(colon + 1));
        const std::string type = schema.substr(0, colon);
        if (!ops.hasApi(id, path, type, instance) && !ops.applyApi(id, path, type, instance))
        {
            throw std::invalid_argument("Cannot apply '" + schema + "' at '" + path + "'");
        }
    }
    if (!ops.hasPrimAttributeValue(id, path, attribute) && !ops.createPrimAttribute(id, path, attribute, valueType))
    {
        throw std::invalid_argument("Cannot author '" + attribute + "' at '" + path + "'");
    }
}

// Author or queue one attribute's values for the given members.
void emitCells(const UsdOperations& ops,
               int64_t id,
               const std::string& attribute,
               const std::string& valueType,
               Strings paths,
               const AttributeValues& output,
               std::vector<interfaces::AttributeWrite>* queued)
{
    if (queued)
    {
        auto forwarded = std::visit([](const auto& value) { return interfaces::Values(value); }, output);
        forwarded.setTypeName(valueType);
        queued->push_back({ interfaces::Query(std::move(paths)), attribute, std::move(forwarded) });
        return;
    }
    const auto written = ops.setPrimAttributeValues(id, paths, attribute, output);
    if (written.size() != paths.size() || std::find(written.begin(), written.end(), false) != written.end())
    {
        throw std::runtime_error("Failed to write articulation property '" + attribute + "'");
    }
}

void writeCells(const UsdOperations& ops,
                int64_t id,
                const std::string& attribute,
                const Cells& cells,
                std::string_view field,
                const std::vector<float>& source,
                bool masked,
                std::vector<interfaces::AttributeWrite>* queued)
{
    Strings paths;
    Strings tokens;
    std::vector<float> values;
    const std::string valueType = field == "drive-types" ? "token" : field == "disable-gravities" ? "bool" : "float";
    for (size_t i = 0; i < cells.paths.size(); ++i)
    {
        const size_t offset = cells.offsets[i] * (masked ? 2 : 1);
        if (masked && source[offset + 1] == 0)
        {
            continue;
        }
        if (!queued)
        {
            prepareAttribute(ops, id, cells.paths[i], attribute, cells.schema, valueType);
        }
        paths.push_back(cells.paths[i]);
        const float value = source[offset] / cells.scales[i];
        if (valueType == "token")
        {
            tokens.push_back(value == 1.f ? "force" : value == 2.f ? "acceleration" : "none");
        }
        else
        {
            values.push_back(value);
        }
    }
    if (paths.empty())
    {
        return;
    }
    const AttributeValues output =
        valueType == "token" ?
            AttributeValues(std::move(tokens)) :
            AttributeValues(array::Array(std::move(values))
                                .toDtype(valueType == "bool" ? array::Dtype::Bool() : array::Dtype::Float32()));
    emitCells(ops, id, attribute, valueType, std::move(paths), output, queued);
}

// One attribute's pending values, merged across the axis groups of a resolved property.
struct ResolvedTarget
{
    std::string schema;
    Strings paths;
    std::vector<float> values;
};

// Collect the writes that make the physics parsers resolve the requested value. Newton's joint attribute carries it,
// and a per-axis opinion that takes precedence over it receives the same value. A legacy limit masks only an unlimited
// Newton value, so it is rewritten only when the request is unlimited.
void collectResolvedCells(const UsdOperations& ops,
                          int64_t id,
                          const std::string& attribute,
                          const Cells& cells,
                          Resolution resolution,
                          const std::vector<float>& source,
                          bool masked,
                          std::map<std::string, ResolvedTarget>& targets)
{
    const auto current = readSources(ops, id, attribute, cells.paths, resolution, nullptr, std::nullopt);
    auto& newton = targets[resolution == Resolution::eArmature ? g_kNewtonArmature : g_kNewtonVelocityLimit];
    newton.schema = "NewtonJointAPI";
    for (size_t i = 0; i < cells.paths.size(); ++i)
    {
        const size_t offset = cells.offsets[i] * (masked ? 2 : 1);
        if (masked && source[offset + 1] == 0)
        {
            continue;
        }
        const float value = source[offset] / cells.scales[i];
        const auto add = [&](ResolvedTarget& target)
        {
            target.paths.push_back(cells.paths[i]);
            target.values.push_back(value);
        };
        add(newton);
        if (isEffective(resolution, current.axis[i]))
        {
            auto& axis = targets[attribute];
            axis.schema = cells.schema;
            add(axis);
        }
        if (isLimited(current.legacy[i]) && !isLimited(value))
        {
            add(targets[g_kLegacyVelocityLimit]);
        }
    }
}

void writeResolvedTargets(const UsdOperations& ops,
                          int64_t id,
                          std::map<std::string, ResolvedTarget>& targets,
                          std::vector<interfaces::AttributeWrite>* queued)
{
    for (auto& [attribute, target] : targets)
    {
        if (target.paths.empty())
        {
            continue;
        }
        if (!queued)
        {
            for (const auto& path : target.paths)
            {
                prepareAttribute(ops, id, path, attribute, target.schema, "float");
            }
        }
        emitCells(ops, id, attribute, "float", std::move(target.paths),
                  AttributeValues(array::Array(std::move(target.values)).toDtype(array::Dtype::Float32())), queued);
    }
}
} // namespace

bool isArticulationProperty(std::string_view name)
{
    return name.substr(0, g_kPrefix.size()) == g_kPrefix && g_kProperties.count(name.substr(g_kPrefix.size()));
}

bool isConvertedArticulationWrite(std::string_view name)
{
    auto field = name;
    takeSuffix(field, ":masked");
    return isArticulationProperty(field) && field != "articulation:inv-masses";
}

bool isArticulationAttribute(std::string_view name)
{
    if (name.substr(0, g_kPrefix.size()) != g_kPrefix)
    {
        return false;
    }
    name.remove_prefix(g_kPrefix.size());
    if (metadataField(name))
    {
        return true;
    }
    if (!takeSuffix(name, ":shape"))
    {
        takeSuffix(name, ":masked");
    }
    return g_kProperties.count(name) > 0;
}

interfaces::Values readArticulationAttribute(const UsdOperations& operations,
                                             int64_t stageId,
                                             const Strings& paths,
                                             std::string_view name,
                                             interfaces::IData* data,
                                             std::optional<interfaces::Timestamp> time,
                                             const std::vector<int64_t>* columns)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.usd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "UsdContext.readArticulationAttribute");
    auto field = name.substr(g_kPrefix.size());
    if (takeSuffix(field, ":masked"))
    {
        throw std::logic_error("Masked articulation fields are write-only");
    }
    const auto rows = topologyRows(operations, stageId, paths, field == "prim-paths");
    if (metadataField(field))
    {
        if (isDofField(field, nullptr))
        {
            requireModelledDofs(rows, name);
        }
        return readMetadata(rows, field);
    }
    const bool shape = takeSuffix(field, ":shape");
    const auto& property = g_kProperties.at(field);
    if (isDofField(field, &property))
    {
        requireModelledDofs(rows, name);
    }
    auto dims = valueShape(rows, property);
    if (shape)
    {
        const std::vector<int64_t> perRow(dims.begin() + 1, dims.end());
        return array::Array(perRow)
            .reshape(array::Shape({ int64_t{ 1 }, static_cast<int64_t>(perRow.size()) }))
            .broadcastTo(array::Shape({ dims.front(), static_cast<int64_t>(perRow.size()) }), true);
    }
    std::optional<std::vector<int64_t>> normalized;
    if (columns && !rows.empty())
    {
        auto selected = interfaces::details::resolveColumns(*columns, dims[1]);
        if (!selected)
        {
            throw interfaces::StatusError(std::move(selected.getError()));
        }
        normalized = std::move(selected.getValue());
    }
    if (columns)
    {
        dims[1] = static_cast<int64_t>(columns->size());
    }
    std::vector<float> values(array::Shape(dims).size(), 0.f);
    for (const auto& [attribute, cells] : groupCells(rows, property, normalized ? &*normalized : nullptr))
    {
        if (property.resolution == Resolution::eStored)
        {
            readCells(operations, stageId, attribute, cells, field, values, data, time);
        }
        else
        {
            readResolvedCells(operations, stageId, attribute, cells, property.resolution, values, data, time);
        }
    }
    const auto dtype = field == "drive-types"       ? array::Dtype::UInt8() :
                       field == "disable-gravities" ? array::Dtype::Bool() :
                                                      array::Dtype::Float32();
    return array::Array(std::move(values)).reshape(array::Shape(dims)).toDtype(dtype);
}

void writeArticulationAttribute(const UsdOperations& operations,
                                int64_t stageId,
                                const Strings& paths,
                                std::string_view name,
                                const interfaces::Values& values,
                                std::vector<interfaces::AttributeWrite>* queued)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.usd");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "UsdContext.writeArticulationAttribute");
    auto field = name.substr(g_kPrefix.size());
    const bool masked = takeSuffix(field, ":masked");
    const auto spec = g_kProperties.find(field);
    if (spec == g_kProperties.end() || field == "inv-masses")
    {
        throw std::invalid_argument("Read-only articulation attribute '" + std::string(name) + "'");
    }
    const auto& prop = spec->second;
    const auto rows = topologyRows(operations, stageId, paths);
    if (isDofField(field, &prop))
    {
        requireModelledDofs(rows, name);
    }
    auto dims = valueShape(rows, prop);
    if (masked)
    {
        dims.push_back(2);
    }
    const auto* data = std::get_if<array::Array>(&values.getStorage());
    if (!data)
    {
        throw std::invalid_argument("Articulation properties require numeric values");
    }
    const array::Shape target(dims);
    if (masked && data->shape() != target)
    {
        throw std::invalid_argument("A masked articulation write requires paired values and flags for every element");
    }
    const auto fitted = data->size() == target.size() ? data->reshape(target) : data->broadcastTo(target);
    const auto source = fitted.flatten().get<std::vector<float>>();
    // Resolved properties merge their axis groups, so a running stage receives a single Newton write when no
    // per-axis or legacy opinion needs rewriting.
    std::map<std::string, ResolvedTarget> resolved;
    for (const auto& [attribute, cells] : groupCells(rows, prop))
    {
        if (prop.resolution == Resolution::eStored)
        {
            writeCells(operations, stageId, attribute, cells, field, source, masked, queued);
        }
        else
        {
            collectResolvedCells(operations, stageId, attribute, cells, prop.resolution, source, masked, resolved);
        }
    }
    writeResolvedTargets(operations, stageId, resolved, queued);
}

namespace
{
template <class T, class Operation>
interfaces::Result<T> companionOperation(Operation&& operation)
{
    try
    {
        return operation();
    }
    catch (const interfaces::StatusError& error)
    {
        return interfaces::Unexpected(error.getStatus());
    }
    catch (const std::invalid_argument& error)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, error.what(), {} });
    }
    catch (const std::exception& error)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, error.what(), {} });
    }
}
} // namespace

interfaces::Result<interfaces::Values> readCompanionArticulationAttribute(int64_t stageId,
                                                                          interfaces::IData& data,
                                                                          const Strings& paths,
                                                                          std::string_view name,
                                                                          std::optional<interfaces::Timestamp> time,
                                                                          const std::vector<int64_t>* columns)
{
    if (paths.empty() && !isArticulationProperty(name))
    {
        return interfaces::Values(Strings{});
    }
    return companionOperation<interfaces::Values>(
        [&] {
            return readArticulationAttribute(
                getOperations(Backend::eOvStage), stageId, paths, name, &data, time, columns);
        });
}

interfaces::Result<std::vector<interfaces::AttributeWrite>> convertArticulationWrite(int64_t stageId,
                                                                                     const Strings& paths,
                                                                                     std::string_view name,
                                                                                     const interfaces::Values& values)
{
    if (paths.empty())
    {
        if (values.getBatchSize() != 0)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Values were given without paths", {} });
        }
        return std::vector<interfaces::AttributeWrite>{};
    }
    return companionOperation<std::vector<interfaces::AttributeWrite>>(
        [&]
        {
            std::vector<interfaces::AttributeWrite> queued;
            writeArticulationAttribute(getOperations(Backend::eOvStage), stageId, paths, name, values, &queued);
            return queued;
        });
}

} // namespace isaacsim::context::usd::details
