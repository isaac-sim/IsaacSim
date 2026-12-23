// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim::common::interfaces::details
{

/**
 * @brief Return whether a physics output name (isPhysicsOutputName()) holds one value per DOF of an articulation, which
 * an engine pads to the widest articulation of a view.
 */
inline bool isDofOutputName(std::string_view attribute)
{
    return attribute == "articulation:dof-positions" || attribute == "articulation:dof-velocities" ||
           attribute == "articulation:dof-projected-joint-forces";
}

/**
 * @brief Return whether a name is a physics output name: a value that physics computes during a run and that only
 * physics writes under the name, so a run refuses it as input while such physics is attached.
 * @details The body velocities and the articulation state that physics integrates or measures each step. Joint
 * forces (`articulation:dof-actuation-forces`) are none: they are an input that physics keeps and reads back.
 */
inline bool isPhysicsOutputName(std::string_view attribute)
{
    return attribute == "physics:velocity" || attribute == "physics:angularVelocity" || isDofOutputName(attribute) ||
           attribute == "articulation:root-velocities";
}

/**
 * @brief Return the type that rows of a physics output name are stored with: the schema type of an authored body
 * velocity, or empty for engine state that has no authored type.
 */
inline std::string_view physicsRowType(std::string_view attribute)
{
    return attribute == "physics:velocity" || attribute == "physics:angularVelocity" ? "vector3f" : "";
}

/** @brief Return whether the field supplies xyz position and an xyzw quaternion for each entity. */
inline bool isPackedWorldPose(std::string_view attribute)
{
    return attribute == "rigid-body:transforms" || attribute == "articulation:root-transforms";
}

/** @brief Return whether values of a packed world pose hold only its position or only its orientation per entity. */
inline bool isPartialPose(std::string_view attribute, const Values& values)
{
    const auto* data = std::get_if<array::Array>(&values.getStorage());
    return isPackedWorldPose(attribute) && data && data->ndim() == 2 && (data->shape()[1] == 3 || data->shape()[1] == 4);
}

/**
 * @brief Return the entity scope of a field, the name before its first colon when that is `articulation`,
 * `rigid-body`, `surface-deformable-body` or `volume-deformable-body`, or empty for any other name.
 * @details A scoped field selects an entity view of physics even when several views expose the same operation name.
 * No schema in the tree declares one; the hyphenated scopes are not valid USD names.
 */
inline std::string_view entityScope(std::string_view attribute)
{
    const auto separator = attribute.find(':');
    if (separator == std::string_view::npos)
    {
        return {};
    }
    const auto scope = attribute.substr(0, separator);
    if (scope == "articulation" || scope == "rigid-body" || scope == "surface-deformable-body" ||
        scope == "volume-deformable-body")
    {
        return scope;
    }
    return {};
}

/**
 * @brief Return whether a name is a masked articulation field, such as `articulation:dof-positions:masked`: the
 * `articulation:` scope and the `:masked` suffix around an operation, which pairs each value with a selection flag.
 * @details Such a field is write-only: physics applies it, or a context converts it into the attributes it changes,
 * and no prim stores it. `articulation:masked` names the operation `masked`, not a masked field without an operation.
 */
inline bool isMaskedArticulationField(std::string_view attribute)
{
    constexpr std::string_view scope = "articulation:";
    constexpr std::string_view suffix = ":masked";
    return attribute.size() > scope.size() && attribute.substr(0, scope.size()) == scope &&
           attribute != "articulation:masked" && attribute.size() >= suffix.size() &&
           attribute.substr(attribute.size() - suffix.size()) == suffix;
}

/** @brief Return the authored USD property for a rigid-body mass field, or an empty name. */
inline std::string_view authoredMassField(std::string_view attribute)
{
    if (attribute == "rigid-body:densities")
    {
        return "physics:density";
    }
    if (attribute == "rigid-body:masses" || attribute == "rigid-body:inv-masses")
    {
        return "physics:mass";
    }
    return {};
}

/**
 * @brief Return the inverse of a mass, or of each mass in an array, for a stage-derived inverse-mass field.
 * @details An unauthored or zero mass gives 1e8 rather than infinity, as the client prims reported before the
 * contexts served this field.
 */
template <class Mass>
auto inverseMass(const Mass& mass)
{
    return 1.0f / (mass + 1e-8f);
}

/**
 * @brief Read the authored mass or density of each body as `(rows, 1)` float32 values, as a USD context reads them.
 * @details A body that authors neither the attribute nor its MassAPI reads 0, the MassAPI fallback, instead of making
 * the whole read absent. The selection is resolved through `usd-path` only when some body lacks the attribute.
 * @param[in] data Provider of the authored attribute and of `usd-path`.
 * @param[in] paths Bodies to read.
 * @param[in] field Authored property, as authoredMassField() names it.
 * @return The values, or the provider's failure other than an absent attribute, or StatusCode::eInvalidArgument when
 * the provider returns other than one number per body.
 */
inline Result<array::Array> readAuthoredMasses(const IData& data, const Query& paths, std::string_view field)
{
    const auto column = [field](const Values& values, int64_t count) -> Result<array::Array>
    {
        const auto* numeric = std::get_if<array::Array>(&values.getStorage());
        if (!numeric || static_cast<int64_t>(numeric->size()) != count)
        {
            return Unexpected(Status{ StatusCode::eInvalidArgument,
                                      "Expected one number per body for '" + std::string(field) + "'" });
        }
        return numeric->reshape(array::Shape({ count, int64_t{ 1 } })).toDtype(array::Dtype::Float32());
    };
    const auto missing = [](const Status& status) { return getAbsence(status) == Absence::eAttribute; };
    auto stored = data.read(paths, field);
    if (stored)
    {
        // A literal path list fixes the row count; a pattern selects as many rows as the provider returns.
        const auto* listed = QueryAccess::pathList(paths);
        return column(
            stored.getValue(), static_cast<int64_t>(listed ? listed->size() : stored.getValue().getBatchSize()));
    }
    if (!missing(stored.getError()))
    {
        return Unexpected(std::move(stored.getError()));
    }
    auto prims = data.read(paths, "usd-path");
    if (!prims)
    {
        return Unexpected(std::move(prims.getError()));
    }
    const auto& listed = std::get<Values::StringList>(prims.getValue().getStorage());
    std::vector<float> masses(listed.size(), 0.f);
    for (size_t i = 0; i < listed.size(); ++i)
    {
        auto single = data.read(Query(std::vector<std::string>{ listed[i] }), field);
        if (!single)
        {
            if (missing(single.getError()))
            {
                continue;
            }
            return Unexpected(std::move(single.getError()));
        }
        auto value = column(single.getValue(), 1);
        if (!value)
        {
            return Unexpected(std::move(value.getError()));
        }
        masses[i] = value.getValue().flatten().item<float>();
    }
    return array::Array(std::move(masses)).reshape(array::Shape({ static_cast<int64_t>(listed.size()), int64_t{ 1 } }));
}

} // namespace isaacsim::common::interfaces::details
