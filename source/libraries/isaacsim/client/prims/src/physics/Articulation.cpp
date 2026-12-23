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

#include "../details/Arguments.hpp"
#include "details/EngineData.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics/Articulation.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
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

namespace
{

using details::resolveIndices;

std::vector<int32_t> resolveNameIndices(const std::variant<std::string, std::vector<std::string>>& names,
                                        const std::vector<std::string>& referenceNames,
                                        const std::string& label)
{
    // Index the reference names once so that resolving N names costs O(N) lookups rather than O(N) linear scans.
    // Duplicated names resolve to their first occurrence.
    std::unordered_map<std::string_view, int32_t> indexByName;
    indexByName.reserve(referenceNames.size());
    for (std::size_t i = 0; i < referenceNames.size(); ++i)
    {
        indexByName.emplace(referenceNames[i], static_cast<int32_t>(i));
    }

    const std::vector<std::string> requestedNames = prims::details::toStringList(names);
    std::vector<int32_t> indices;
    indices.reserve(requestedNames.size());
    for (const auto& name : requestedNames)
    {
        auto it = indexByName.find(name);
        if (it == indexByName.end())
        {
            throw std::invalid_argument("Unknown " + label + " name in 'names': '" + name + "'");
        }
        indices.push_back(it->second);
    }
    return indices;
}

} // namespace

Articulation::Articulation(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : isaacsim::client::prims::Xform(std::move(context), paths, std::nullopt)
{
    if (rootPaths().size() != m_paths.size())
    {
        throw std::runtime_error("The context must resolve one articulation root per wrapped prim");
    }
}

array::Array Articulation::_readColumns(const std::string& name,
                                        const std::optional<array::Array>& indices,
                                        const std::optional<array::Array>& columnIndices,
                                        const std::string& label) const
{
    const std::string attribute = "articulation:" + name;
    if (!columnIndices)
    {
        return std::get<array::Array>(getAttributeValues(attribute, indices));
    }
    auto values = m_dataInterface->readColumns(
        _resolveIndexedQuery(indices), attribute, columnIndices->flatten().get<std::vector<int64_t>>());
    if (!values)
    {
        if (values.getError().details.count("column_index"))
        {
            throw std::out_of_range(label + ": " + values.getError().message);
        }
        throw interfaces::StatusError(std::move(values.getError()));
    }
    return std::get<array::Array>(std::move(values.getValue().getStorage()));
}

void Articulation::_writeColumns(const std::string& name,
                                 const array::Array& values,
                                 const std::optional<array::Array>& indices,
                                 const std::optional<array::Array>& columnIndices,
                                 const std::string& label) const
{
    if (!columnIndices.has_value())
    {
        setAttributeValues("articulation:" + name, values, indices);
        return;
    }
    _writeSelection(name, { values }, indices, columnIndices, label, false);
}

void Articulation::_writeComponents(const std::string& name,
                                    const std::vector<std::optional<array::Array>>& components,
                                    const std::optional<array::Array>& indices,
                                    const std::optional<array::Array>& columnIndices,
                                    const std::string& label) const
{
    _writeSelection(name, components, indices, columnIndices, label, true);
}

void Articulation::_writeSelection(const std::string& name,
                                   const std::vector<std::optional<array::Array>>& values,
                                   const std::optional<array::Array>& indices,
                                   const std::optional<array::Array>& columnIndices,
                                   const std::string& label,
                                   bool byComponent) const
{
    const auto count = _resolveIndexedSize(indices);
    if (count == 0)
    {
        return;
    }
    const std::string attribute = "articulation:" + name;
    auto shapes = std::get<array::Array>(getAttributeValues(attribute + ":shape", indices));
    auto dims = shapes.at({ 0 }).flatten().get<std::vector<int64_t>>();
    if (std::any_of(dims.begin(), dims.end(), [](int64_t dim) { return dim < 0; }))
    {
        dims = std::get<array::Array>(getAttributeValues(attribute, indices)).shape().shape();
    }
    else
    {
        dims.insert(dims.begin(), count);
    }
    const auto supplied = std::find_if(values.begin(), values.end(), [](const auto& value) { return value.has_value(); });
    if (supplied == values.end())
    {
        throw std::invalid_argument("Supply at least one component of '" + attribute + "'");
    }
    const array::Array& first = **supplied;
    const bool partial = columnIndices.has_value() ||
                         std::any_of(values.begin(), values.end(), [](const auto& value) { return !value.has_value(); });
    // Packed numeric components (limits, friction and drive-model parameters) are float fields.
    const auto dtype = byComponent ? array::Dtype::Float32() : first.dtype();
    auto data = array::zeros(array::Shape(dims), dtype, first.device());
    auto selected =
        partial ? std::optional<array::Array>(array::zeros(data.shape(), data.dtype(), data.device())) : std::nullopt;
    for (size_t i = 0; i < values.size(); ++i)
    {
        if (values[i])
        {
            const auto component = byComponent ? std::optional<int64_t>(static_cast<int64_t>(i)) : std::nullopt;
            details::scatterColumns(data, columnIndices, *values[i], label, component);
            if (selected)
            {
                details::scatterColumns(*selected, columnIndices, array::Array(1), label, component);
            }
        }
    }
    if (selected)
    {
        dims.push_back(2);
        auto payload = array::empty(array::Shape(dims), data.dtype(), data.device());
        payload.set({ array::Ellipsis{}, 0 }, data);
        payload.set({ array::Ellipsis{}, 1 }, *selected);
        setAttributeValues(attribute + ":masked", payload, indices);
    }
    else
    {
        setAttributeValues(attribute, data, indices);
    }
}

Articulation Articulation::apply(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Articulation(context, paths);
}

std::vector<std::string> Articulation::rootPaths() const
{
    return std::get<std::vector<std::string>>(getAttributeValues("articulation:prim-paths"));
}

size_t Articulation::numDofs() const
{
    return static_cast<size_t>(details::readIntegerMetadata(*this, "articulation:num-dofs").at(0));
}

std::vector<std::string> Articulation::dofNames() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:dof-names")).at(0);
}

std::vector<std::vector<std::string>> Articulation::dofPaths() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:dof-paths"));
}

std::vector<std::string> Articulation::dofTypes() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:dof-types")).at(0);
}

size_t Articulation::numJoints() const
{
    return static_cast<size_t>(details::readIntegerMetadata(*this, "articulation:num-joints").at(0));
}

std::vector<std::string> Articulation::jointNames() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:joint-names")).at(0);
}

std::vector<std::vector<std::string>> Articulation::jointPaths() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:joint-paths"));
}

std::vector<std::string> Articulation::jointTypes() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:joint-types")).at(0);
}

size_t Articulation::numLinks() const
{
    return static_cast<size_t>(details::readIntegerMetadata(*this, "articulation:num-links").at(0));
}

std::vector<std::string> Articulation::linkNames() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:link-names")).at(0);
}

std::vector<std::vector<std::string>> Articulation::linkPaths() const
{
    return std::get<std::vector<std::vector<std::string>>>(getAttributeValues("articulation:link-paths"));
}

size_t Articulation::numShapes() const
{
    return static_cast<size_t>(details::readIntegerMetadata(*this, "articulation:num-shapes").at(0));
}

size_t Articulation::numFixedTendons() const
{
    return static_cast<size_t>(details::readIntegerMetadata(*this, "articulation:num-fixed-tendons").at(0));
}

std::tuple<size_t, size_t, size_t> Articulation::jacobianMatrixShape() const
{
    // Shape of one articulation's Jacobian: (R, C) where R = (L-1)*6 for a fixed base and L*6 for a floating base.
    const std::vector<int64_t> shape = details::readIntegerMetadata(*this, "articulation:jacobians:shape");
    return { static_cast<size_t>(shape.at(0)) / 6, 6, static_cast<size_t>(shape.at(1)) };
}

std::tuple<size_t, size_t> Articulation::massMatrixShape() const
{
    const auto size =
        static_cast<size_t>(details::readIntegerMetadata(*this, "articulation:generalized-mass-matrices:shape").at(0));
    return { size, size };
}

array::Array Articulation::getDofIndices(const std::variant<std::string, std::vector<std::string>>& names) const
{
    return array::Array(resolveNameIndices(names, dofNames(), "DOF"));
}

array::Array Articulation::getJointIndices(const std::variant<std::string, std::vector<std::string>>& names) const
{
    return array::Array(resolveNameIndices(names, jointNames(), "joint"));
}

array::Array Articulation::getLinkIndices(const std::variant<std::string, std::vector<std::string>>& names) const
{
    return array::Array(resolveNameIndices(names, linkNames(), "link"));
}

// -- DOF-related methods --

std::tuple<array::Array, array::Array> Articulation::getDofLimits(const std::optional<array::Array>& indices,
                                                                  const std::optional<array::Array>& dofIndices) const
{
    const array::Array limits = _readColumns("dof-limits", indices, dofIndices, "DOF"); // (N, D, 2)
    return { details::selectComponent(limits, 0), details::selectComponent(limits, 1) };
}

void Articulation::setDofLimits(const std::optional<array::Array>& lowerLimits,
                                const std::optional<array::Array>& upperLimits,
                                const std::optional<array::Array>& indices,
                                const std::optional<array::Array>& dofIndices) const
{
    prims::details::requireAny({ lowerLimits.has_value(), upperLimits.has_value() }, "'lower_limits' and 'upper_limits'");
    _writeComponents("dof-limits", { lowerLimits, upperLimits }, indices, dofIndices, "DOF");
}

std::tuple<array::Array, array::Array, array::Array> Articulation::getDofFrictionProperties(
    const std::optional<array::Array>& indices, const std::optional<array::Array>& dofIndices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Articulation.getDofFrictionProperties");
    // (N, D, 3)
    const array::Array properties = _readColumns("dof-friction-properties", indices, dofIndices, "DOF");
    return { details::selectComponent(properties, 0), details::selectComponent(properties, 1),
             details::selectComponent(properties, 2) };
}

void Articulation::setDofFrictionProperties(const std::optional<array::Array>& staticFrictions,
                                            const std::optional<array::Array>& dynamicFrictions,
                                            const std::optional<array::Array>& viscousFrictions,
                                            const std::optional<array::Array>& indices,
                                            const std::optional<array::Array>& dofIndices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Articulation.setDofFrictionProperties");
    prims::details::requireAny({ staticFrictions.has_value(), dynamicFrictions.has_value(), viscousFrictions.has_value() },
                               "'static_frictions', 'dynamic_frictions' and 'viscous_frictions'");
    _writeComponents(
        "dof-friction-properties", { staticFrictions, dynamicFrictions, viscousFrictions }, indices, dofIndices, "DOF");
}

std::tuple<array::Array, array::Array, array::Array> Articulation::getDofDriveModelProperties(
    const std::optional<array::Array>& indices, const std::optional<array::Array>& dofIndices) const
{
    const array::Array properties = _readColumns("dof-drive-model-properties", indices, dofIndices, "DOF"); // (N, D, 3)
    return { details::selectComponent(properties, 0), details::selectComponent(properties, 1),
             details::selectComponent(properties, 2) };
}

void Articulation::setDofDriveModelProperties(const std::optional<array::Array>& speedEffortGradients,
                                              const std::optional<array::Array>& maximumActuatorVelocities,
                                              const std::optional<array::Array>& velocityDependentResistances,
                                              const std::optional<array::Array>& indices,
                                              const std::optional<array::Array>& dofIndices) const
{
    prims::details::requireAny({ speedEffortGradients.has_value(), maximumActuatorVelocities.has_value(),
                                 velocityDependentResistances.has_value() },
                               "'speed_effort_gradients', 'maximum_actuator_velocities' and "
                               "'velocity_dependent_resistances'");
    _writeComponents("dof-drive-model-properties",
                     { speedEffortGradients, maximumActuatorVelocities, velocityDependentResistances }, indices,
                     dofIndices, "DOF");
}

array::Array Articulation::getDofArmatures(const std::optional<array::Array>& indices,
                                           const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-armatures", indices, dofIndices, "DOF");
}

void Articulation::setDofArmatures(const array::Array& armatures,
                                   const std::optional<array::Array>& indices,
                                   const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-armatures", armatures, indices, dofIndices, "DOF");
}

std::vector<std::vector<std::string>> Articulation::getDofDriveTypes(const std::optional<array::Array>& indices,
                                                                     const std::optional<array::Array>& dofIndices) const
{
    // Contexts report drive types as codes: 1 for force drives, 2 for acceleration drives, anything else
    // for DOFs without a drive.
    const array::Array codes = _readColumns("drive-types", indices, dofIndices, "DOF"); // (N, D)
    const auto rowCount = static_cast<std::size_t>(codes.shape()[0]);
    const auto columnCount = static_cast<std::size_t>(codes.shape()[1]);
    const auto values = codes.flatten().get<std::vector<uint8_t>>();
    std::vector<std::vector<std::string>> types(rowCount, std::vector<std::string>(columnCount));
    for (std::size_t i = 0; i < rowCount; ++i)
    {
        for (std::size_t j = 0; j < columnCount; ++j)
        {
            const uint8_t code = values[i * columnCount + j];
            types[i][j] = code == 1 ? "force" : code == 2 ? "acceleration" : "none";
        }
    }
    return types;
}

void Articulation::setDofDriveTypes(const std::variant<std::string, std::vector<std::vector<std::string>>>& types,
                                    const std::optional<array::Array>& indices,
                                    const std::optional<array::Array>& dofIndices) const
{
    const std::vector<int64_t> resolvedPrimIndices = _resolveIndexValues(indices);
    const std::vector<int64_t> resolvedDofIndices = resolveIndices(dofIndices, numDofs(), "DOF");
    const std::size_t rowCount = resolvedPrimIndices.size();
    const std::size_t columnCount = resolvedDofIndices.size();

    // Broadcast the requested types to a dense (N, D) table so that a single string, a single row, or a single
    // column can all stand in for the full table.
    std::vector<std::vector<std::string>> table;
    if (std::holds_alternative<std::string>(types))
    {
        table.assign(rowCount, std::vector<std::string>(columnCount, std::get<std::string>(types)));
    }
    else
    {
        const auto& given = std::get<std::vector<std::vector<std::string>>>(types);
        if (given.empty() || (given.size() != 1 && given.size() != rowCount))
        {
            throw std::invalid_argument("'types' must have 1 or " + std::to_string(rowCount) +
                                        " rows of drive types, got " + std::to_string(given.size()));
        }
        table.resize(rowCount);
        for (std::size_t i = 0; i < rowCount; ++i)
        {
            const auto& row = given[given.size() == 1 ? 0 : i];
            if (row.empty() || (row.size() != 1 && row.size() != columnCount))
            {
                throw std::invalid_argument("Each row of 'types' must have 1 or " + std::to_string(columnCount) +
                                            " drive types, got " + std::to_string(row.size()));
            }
            table[i] = row.size() == 1 ? std::vector<std::string>(columnCount, row[0]) : row;
        }
    }

    std::vector<uint8_t> codes;
    codes.reserve(rowCount * columnCount);
    for (const auto& row : table)
    {
        for (const auto& type : row)
        {
            if (type != "force" && type != "acceleration" && type != "none")
            {
                throw std::invalid_argument("Invalid drive type: " + type);
            }
            codes.push_back(type == "force" ? 1 : type == "acceleration" ? 2 : 0);
        }
    }
    _writeColumns("drive-types", array::Array(codes).reshape({ rowCount, columnCount }), indices, dofIndices, "DOF");
}

array::Array Articulation::getDofMaxVelocities(const std::optional<array::Array>& indices,
                                               const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-max-velocities", indices, dofIndices, "DOF");
}

void Articulation::setDofMaxVelocities(const array::Array& maxVelocities,
                                       const std::optional<array::Array>& indices,
                                       const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-max-velocities", maxVelocities, indices, dofIndices, "DOF");
}

array::Array Articulation::getDofMaxEfforts(const std::optional<array::Array>& indices,
                                            const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-max-forces", indices, dofIndices, "DOF");
}

void Articulation::setDofMaxEfforts(const array::Array& maxEfforts,
                                    const std::optional<array::Array>& indices,
                                    const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-max-forces", maxEfforts, indices, dofIndices, "DOF");
}

std::tuple<array::Array, array::Array> Articulation::getDofGains(const std::optional<array::Array>& indices,
                                                                 const std::optional<array::Array>& dofIndices) const
{
    return { _readColumns("dof-stiffnesses", indices, dofIndices, "DOF"),
             _readColumns("dof-dampings", indices, dofIndices, "DOF") };
}

void Articulation::setDofGains(const std::optional<array::Array>& stiffnesses,
                               const std::optional<array::Array>& dampings,
                               const std::optional<array::Array>& indices,
                               const std::optional<array::Array>& dofIndices,
                               bool updateDefaultGains)
{
    prims::details::requireAny({ stiffnesses.has_value(), dampings.has_value() }, "'stiffnesses' and 'dampings'");
    if (updateDefaultGains)
    {
        _recordGainsIfMissing();
    }
    // Each accepted column records the commanded values of the elements it writes, before the other column is tried.
    // A write during a run takes effect at physics' next step, so reading the gains back now would return the old ones.
    auto write = [&](const char* name, const array::Array& values, std::optional<array::Array>& recorded)
    {
        _writeColumns(name, values, indices, dofIndices, "DOF");
        const std::vector<int64_t> primIndices = _resolveIndexValues(indices);
        if (!updateDefaultGains || primIndices.empty())
        {
            return;
        }
        // The explicit shape keeps the rows of zero-DOF articulations, as in switchDofControlMode.
        array::Array table = recorded->reshape({ m_paths.size(), numDofs() }).copy();
        array::Array rows = array::take(table, primIndices, 0);
        details::scatterColumns(rows, dofIndices, values, "DOF");
        table.set({ array::IndexItem(primIndices) }, rows);
        recorded = std::move(table);
    };
    if (stiffnesses.has_value())
    {
        write("dof-stiffnesses", *stiffnesses, m_defaultDofStiffnesses);
    }
    if (dampings.has_value())
    {
        write("dof-dampings", *dampings, m_defaultDofDampings);
    }
}

void Articulation::_recordGainsIfMissing()
{
    if (m_defaultDofStiffnesses.has_value() && m_defaultDofDampings.has_value())
    {
        return;
    }
    auto [stiffnesses, dampings] = getDofGains();
    if (!m_defaultDofStiffnesses.has_value())
    {
        m_defaultDofStiffnesses = std::move(stiffnesses);
    }
    if (!m_defaultDofDampings.has_value())
    {
        m_defaultDofDampings = std::move(dampings);
    }
}

void Articulation::switchDofControlMode(const std::string& mode,
                                        const std::optional<array::Array>& indices,
                                        const std::optional<array::Array>& dofIndices)
{
    if (mode != "position" && mode != "velocity" && mode != "effort")
    {
        throw std::invalid_argument("'mode' must be 'position', 'velocity' or 'effort', got '" + mode + "'");
    }
    // Capture the authored gains the first time a mode switch happens; they are what "position" mode restores.
    _recordGainsIfMissing();
    const std::vector<int64_t> resolvedPrimIndices = _resolveIndexValues(indices);
    const std::vector<int64_t> resolvedDofIndices = resolveIndices(dofIndices, numDofs(), "DOF");
    auto selectDefaults = [&](const array::Array& defaults)
    {
        // The defaults hold every wrapped articulation; the explicit shape keeps the rows of zero-DOF articulations.
        const array::Array rows = array::take(defaults.reshape({ m_paths.size(), numDofs() }), resolvedPrimIndices, 0);
        return array::take(rows, resolvedDofIndices, 1).toDtype(array::Dtype::Float32());
    };

    const array::Array zeros(std::vector<float>{ 0.0f });
    const array::Array stiffnesses = mode == "position" ? selectDefaults(*m_defaultDofStiffnesses) : zeros;
    const array::Array dampings = mode == "effort" ? zeros : selectDefaults(*m_defaultDofDampings);
    setDofGains(stiffnesses, dampings, indices, dofIndices, /*updateDefaultGains=*/false);
}

// -- DOF targets --

array::Array Articulation::getDofPositionTargets(const std::optional<array::Array>& indices,
                                                 const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-position-targets", indices, dofIndices, "DOF");
}

void Articulation::setDofPositionTargets(const array::Array& positions,
                                         const std::optional<array::Array>& indices,
                                         const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-position-targets", positions, indices, dofIndices, "DOF");
}

array::Array Articulation::getDofVelocityTargets(const std::optional<array::Array>& indices,
                                                 const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-velocity-targets", indices, dofIndices, "DOF");
}

void Articulation::setDofVelocityTargets(const array::Array& velocities,
                                         const std::optional<array::Array>& indices,
                                         const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-velocity-targets", velocities, indices, dofIndices, "DOF");
}

// -- DOF state --

array::Array Articulation::getDofPositions(const std::optional<array::Array>& indices,
                                           const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-positions", indices, dofIndices, "DOF");
}

void Articulation::setDofPositions(const array::Array& positions,
                                   const std::optional<array::Array>& indices,
                                   const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-positions", positions, indices, dofIndices, "DOF");
}

array::Array Articulation::getDofVelocities(const std::optional<array::Array>& indices,
                                            const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-velocities", indices, dofIndices, "DOF");
}

void Articulation::setDofVelocities(const array::Array& velocities,
                                    const std::optional<array::Array>& indices,
                                    const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-velocities", velocities, indices, dofIndices, "DOF");
}

array::Array Articulation::getDofEfforts(const std::optional<array::Array>& indices,
                                         const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-actuation-forces", indices, dofIndices, "DOF");
}

void Articulation::setDofEfforts(const array::Array& efforts,
                                 const std::optional<array::Array>& indices,
                                 const std::optional<array::Array>& dofIndices) const
{
    _writeColumns("dof-actuation-forces", efforts, indices, dofIndices, "DOF");
}

array::Array Articulation::getDofProjectedJointForces(const std::optional<array::Array>& indices,
                                                      const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("dof-projected-joint-forces", indices, dofIndices, "DOF");
}

// -- Root state --

std::tuple<array::Array, array::Array> Articulation::getWorldPoses(const std::optional<array::Array>& indices,
                                                                   const std::string& rotationFormat) const
{
    if (_resolveIndexedSize(indices) == 0)
    {
        // Match the float32 precision of the context's packed poses.
        auto [positions, orientations] = Xform::getWorldPoses(indices, rotationFormat);
        return { positions.toDtype(array::Dtype::Float32()), orientations.toDtype(array::Dtype::Float32()) };
    }
    auto [positions, orientations] = details::readSplitField(*this, "articulation:root-transforms", { 7 }, 3, indices);
    return { positions, details::fromXyzw(orientations, rotationFormat) };
}

void Articulation::setWorldPoses(const std::optional<array::Array>& positions,
                                 const std::optional<array::Array>& orientations,
                                 const std::optional<array::Array>& indices,
                                 const std::string& rotationFormat) const
{
    details::writeWorldPoseField(*this, "articulation:root-transforms", _resolveIndexedSize(indices), positions,
                                 orientations, indices, rotationFormat);
}

std::tuple<array::Array, array::Array> Articulation::getVelocities(const std::optional<array::Array>& indices) const
{
    return details::readSplitField(*this, "articulation:root-velocities", { 6 }, 3, indices);
}

void Articulation::setVelocities(const std::optional<array::Array>& linearVelocities,
                                 const std::optional<array::Array>& angularVelocities,
                                 const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ linearVelocities.has_value(), angularVelocities.has_value() },
                               "'linear_velocities' and 'angular_velocities'");
    details::writeSplitField(
        *this, "articulation:root-velocities", { 6 }, 3, linearVelocities, angularVelocities, indices);
}

// -- Link-related methods --

std::tuple<array::Array, array::Array> Articulation::getLinkWorldPoses(const std::optional<array::Array>& indices,
                                                                       const std::optional<array::Array>& linkIndices,
                                                                       const std::string& rotationFormat) const
{
    auto [positions, orientations] = details::readSplitField(
        *this, "articulation:link-transforms", { -1, 7 }, 3, indices, linkIndices, "Link", "articulation:num-links");
    return { positions, details::fromXyzw(orientations, rotationFormat) };
}

std::tuple<array::Array, array::Array> Articulation::getLinkIncomingJointForces(
    const std::optional<array::Array>& indices, const std::optional<array::Array>& linkIndices) const
{
    // (N, L, 6), split into forces (N, L, 3) and torques (N, L, 3).
    return details::readSplitField(*this, "articulation:link-incoming-joint-force", { -1, 6 }, 3, indices, linkIndices,
                                   "Link", "articulation:num-links");
}

std::tuple<array::Array, array::Array> Articulation::getLinkComs(const std::optional<array::Array>& indices,
                                                                 const std::optional<array::Array>& linkIndices) const
{
    return details::readSplitField(
        *this, "articulation:coms", { -1, 7 }, 3, indices, linkIndices, "Link", "articulation:num-links");
}

void Articulation::setLinkComs(const std::optional<array::Array>& positions,
                               const std::optional<array::Array>& orientations,
                               const std::optional<array::Array>& indices,
                               const std::optional<array::Array>& linkIndices) const
{
    prims::details::requireAny({ positions.has_value(), orientations.has_value() }, "'positions' and 'orientations'");
    details::writeSplitField(*this, "articulation:coms", { -1, 7 }, 3, positions, orientations, indices, linkIndices,
                             "Link", "articulation:num-links");
}

array::Array Articulation::getLinkInertias(const std::optional<array::Array>& indices,
                                           const std::optional<array::Array>& linkIndices,
                                           bool inverse) const
{
    return _readColumns(inverse ? "inv-inertias" : "inertias", indices, linkIndices, "Link");
}

void Articulation::setLinkInertias(const array::Array& inertias,
                                   const std::optional<array::Array>& indices,
                                   const std::optional<array::Array>& linkIndices) const
{
    _writeColumns("inertias", inertias, indices, linkIndices, "Link");
}

array::Array Articulation::getLinkMasses(const std::optional<array::Array>& indices,
                                         const std::optional<array::Array>& linkIndices,
                                         bool inverse) const
{
    return _readColumns(inverse ? "inv-masses" : "masses", indices, linkIndices, "Link");
}

void Articulation::setLinkMasses(const array::Array& masses,
                                 const std::optional<array::Array>& indices,
                                 const std::optional<array::Array>& linkIndices) const
{
    _writeColumns("masses", masses, indices, linkIndices, "Link");
}

array::Array Articulation::getLinkEnabledGravities(const std::optional<array::Array>& indices,
                                                   const std::optional<array::Array>& linkIndices) const
{
    return array::logicalNot(_readColumns("disable-gravities", indices, linkIndices, "Link"));
}

void Articulation::setLinkEnabledGravities(const array::Array& enabled,
                                           const std::optional<array::Array>& indices,
                                           const std::optional<array::Array>& linkIndices) const
{
    _writeColumns("disable-gravities", array::logicalNot(enabled).toDtype(enabled.dtype()), indices, linkIndices, "Link");
}

// -- Dynamics --

array::Array Articulation::getJacobianMatrices(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("articulation:jacobians", indices));
}

array::Array Articulation::getMassMatrices(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("articulation:generalized-mass-matrices", indices));
}

array::Array Articulation::getDofCoriolisAndCentrifugalCompensationForces(const std::optional<array::Array>& indices,
                                                                          const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("coriolis-and-centrifugal-compensation-forces", indices, dofIndices, "DOF");
}

array::Array Articulation::getDofGravityCompensationForces(const std::optional<array::Array>& indices,
                                                           const std::optional<array::Array>& dofIndices) const
{
    return _readColumns("gravity-compensation-forces", indices, dofIndices, "DOF");
}

// -- Fixed tendons --

array::Array Articulation::getFixedTendonStiffnesses(const std::optional<array::Array>& indices,
                                                     const std::optional<array::Array>& tendonIndices) const
{
    return _readColumns("fixed-tendon-stiffnesses", indices, tendonIndices, "Tendon");
}

array::Array Articulation::getFixedTendonDampings(const std::optional<array::Array>& indices,
                                                  const std::optional<array::Array>& tendonIndices) const
{
    return _readColumns("fixed-tendon-dampings", indices, tendonIndices, "Tendon");
}

array::Array Articulation::getFixedTendonLimitStiffnesses(const std::optional<array::Array>& indices,
                                                          const std::optional<array::Array>& tendonIndices) const
{
    return _readColumns("fixed-tendon-limit-stiffnesses", indices, tendonIndices, "Tendon");
}

std::tuple<array::Array, array::Array> Articulation::getFixedTendonLimits(
    const std::optional<array::Array>& indices, const std::optional<array::Array>& tendonIndices) const
{
    // (N, T, 2)
    const array::Array limits = _readColumns("fixed-tendon-limits", indices, tendonIndices, "Tendon");
    return { details::selectComponent(limits, 0), details::selectComponent(limits, 1) };
}

array::Array Articulation::getFixedTendonRestLengths(const std::optional<array::Array>& indices,
                                                     const std::optional<array::Array>& tendonIndices) const
{
    return _readColumns("fixed-tendon-rest-lengths", indices, tendonIndices, "Tendon");
}

array::Array Articulation::getFixedTendonOffsets(const std::optional<array::Array>& indices,
                                                 const std::optional<array::Array>& tendonIndices) const
{
    return _readColumns("fixed-tendon-offsets", indices, tendonIndices, "Tendon");
}

void Articulation::setFixedTendonProperties(const std::optional<array::Array>& stiffnesses,
                                            const std::optional<array::Array>& dampings,
                                            const std::optional<array::Array>& limitStiffnesses,
                                            const std::optional<array::Array>& lowerLimits,
                                            const std::optional<array::Array>& upperLimits,
                                            const std::optional<array::Array>& restLengths,
                                            const std::optional<array::Array>& offsets,
                                            const std::optional<array::Array>& indices,
                                            const std::optional<array::Array>& tendonIndices) const
{
    prims::details::requireAny(
        { stiffnesses.has_value(), dampings.has_value(), limitStiffnesses.has_value(), lowerLimits.has_value(),
          upperLimits.has_value(), restLengths.has_value(), offsets.has_value() },
        "'stiffnesses', 'dampings', 'limit_stiffnesses', 'lower_limits', 'upper_limits', "
        "'rest_lengths' and 'offsets'");
    const std::pair<const char*, const std::optional<array::Array>&> properties[] = {
        { "fixed-tendon-stiffnesses", stiffnesses },
        { "fixed-tendon-dampings", dampings },
        { "fixed-tendon-limit-stiffnesses", limitStiffnesses },
        { "fixed-tendon-rest-lengths", restLengths },
        { "fixed-tendon-offsets", offsets },
    };
    for (const auto& [name, values] : properties)
    {
        if (values.has_value())
        {
            _writeColumns(name, *values, indices, tendonIndices, "Tendon");
        }
    }
    if (lowerLimits.has_value() || upperLimits.has_value())
    {
        _writeComponents("fixed-tendon-limits", { lowerLimits, upperLimits }, indices, tendonIndices, "Tendon");
    }
}

// -- PhysX-specific methods --

std::tuple<array::Array, array::Array> Articulation::getSolverIterationCounts(const std::optional<array::Array>& indices) const
{
    const Prim rootPrims(m_context, rootPaths(), /*resolvePaths=*/false);
    return {
        std::get<array::Array>(rootPrims.getAttributeValues("physxArticulation:solverPositionIterationCount", indices)),
        std::get<array::Array>(rootPrims.getAttributeValues("physxArticulation:solverVelocityIterationCount", indices))
    };
}

void Articulation::setSolverIterationCounts(const std::optional<array::Array>& positionCounts,
                                            const std::optional<array::Array>& velocityCounts,
                                            const std::optional<array::Array>& indices) const
{
    prims::details::requireAny(
        { positionCounts.has_value(), velocityCounts.has_value() }, "'position_counts' and 'velocity_counts'");
    const Prim rootPrims(m_context, rootPaths(), /*resolvePaths=*/false);
    if (positionCounts.has_value())
    {
        rootPrims.setAttributeValues("physxArticulation:solverPositionIterationCount", *positionCounts, indices);
    }
    if (velocityCounts.has_value())
    {
        rootPrims.setAttributeValues("physxArticulation:solverVelocityIterationCount", *velocityCounts, indices);
    }
}

array::Array Articulation::getStabilizationThresholds(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(Prim(m_context, rootPaths(), /*resolvePaths=*/false)
                                      .getAttributeValues("physxArticulation:stabilizationThreshold", indices));
}

void Articulation::setStabilizationThresholds(const array::Array& thresholds,
                                              const std::optional<array::Array>& indices) const
{
    Prim(m_context, rootPaths(), /*resolvePaths=*/false)
        .setAttributeValues("physxArticulation:stabilizationThreshold", thresholds, indices);
}

array::Array Articulation::getEnabledSelfCollisions(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(Prim(m_context, rootPaths(), /*resolvePaths=*/false)
                                      .getAttributeValues("physxArticulation:enabledSelfCollisions", indices));
}

void Articulation::setEnabledSelfCollisions(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    Prim(m_context, rootPaths(), /*resolvePaths=*/false)
        .setAttributeValues("physxArticulation:enabledSelfCollisions", enabled, indices);
}

array::Array Articulation::getSleepThresholds(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(Prim(m_context, rootPaths(), /*resolvePaths=*/false)
                                      .getAttributeValues("physxArticulation:sleepThreshold", indices));
}

void Articulation::setSleepThresholds(const array::Array& thresholds, const std::optional<array::Array>& indices) const
{
    Prim(m_context, rootPaths(), /*resolvePaths=*/false)
        .setAttributeValues("physxArticulation:sleepThreshold", thresholds, indices);
}

array::Array Articulation::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    const isaacsim::client::prims::Prim prims(context, paths);
    const std::vector<bool> areXformable = prims.isA("Xformable").flatten().get<std::vector<bool>>();
    const std::vector<std::string>& primPaths = prims.paths();
    std::vector<bool> result(primPaths.size());
    for (std::size_t i = 0; i < primPaths.size(); ++i)
    {
        // Look for the articulation root on the prim itself and its direct children only, so classification stays
        // cheap for large hierarchies.
        result[i] = areXformable[i] &&
                    isaacsim::client::utils::getFirstMatchingChildPrim(
                        context, primPaths[i],
                        [&context](const std::string& candidatePath) -> bool
                        {
                            isaacsim::client::prims::Prim prim(context, candidatePath, /*resolvePaths=*/false);
                            return prim.hasApi("PhysicsArticulationRootAPI").item<bool>();
                        },
                        /*includeSelf=*/true, /*maxDepth=*/1)
                        .has_value();
    }
    return array::Array(result).reshape({ -1, 1 });
}

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
