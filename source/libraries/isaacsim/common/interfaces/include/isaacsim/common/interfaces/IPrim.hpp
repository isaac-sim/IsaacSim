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

#pragma once

#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief Named USD variant sets of one prim, each with its available choices.
 */
using VariantSets = std::unordered_map<std::string, std::vector<std::string>>;

/**
 * @brief Active USD variant choice of one prim, per variant set name.
 */
using VariantSelection = std::unordered_map<std::string, std::string>;

/**
 * @brief Connection source attribute paths of one attribute, such as "/World/Material/Shader.outputs:surface".
 */
using AttributeConnections = std::vector<std::string>;

/**
 * @class IPrim
 * @brief Explicit scene authoring: variants, API schemas, prims and attributes.
 * @details Stages apply supported edits immediately. Simulation views stage supported edits as activation output;
 * they become visible after publication. Unsupported operations fail with StatusCode::eNotSupported.
 *
 * Batched edits preserve the path order, including repeated paths. They are not atomic: a failure does not
 * roll back the edits already applied to earlier paths. A view selects paths from its activation input.
 */
class IPrim
{
public:
    /**
     * @brief Destroys the prim authoring interface.
     */
    virtual ~IPrim() = default;

    /**
     * @brief Inspects attribute definitions without authoring them.
     * @param[in] typeName Concrete prim type.
     * @param[in] appliedSchemas API identifiers, including instance suffixes for multiple-apply APIs.
     * @return Composed definitions, or eNotSupported when the backend cannot inspect schemas.
     */
    virtual Result<std::vector<SchemaAttribute>> getSchemaAttributes(const std::string& typeName,
                                                                     const std::vector<std::string>& appliedSchemas) const
    {
        (void)typeName;
        (void)appliedSchemas;
        return Unexpected(Status{ StatusCode::eNotSupported, "Schema attribute inspection is not supported", {} });
    }

    /**
     * @brief Checks API applicability without modifying a prim.
     * @param[in] typeName Concrete prim type.
     * @param[in] apiSchema API identifier, including an instance suffix for multiple-apply APIs.
     * @return Applicability, or eNotSupported when the backend cannot inspect schemas.
     */
    virtual Result<bool> canApplyApiSchema(const std::string& typeName, const std::string& apiSchema) const
    {
        (void)typeName;
        (void)apiSchema;
        return Unexpected(Status{ StatusCode::eNotSupported, "API applicability inspection is not supported", {} });
    }


    /**
     * @brief Gets the available variant sets of each selected prim.
     *
     * @param[in] paths Prims to inspect.
     *
     * @return The variant sets, one entry per path, or the failure.
     */
    virtual Result<std::vector<VariantSets>> getVariantSets(const Query& paths) const = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<VariantSets>> getVariantSets(const Paths& paths) const
    {
        return getVariantSets(Query(paths));
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<VariantSets>> getVariantSets(std::initializer_list<std::string> paths) const
    {
        return getVariantSets(Query(paths));
    }

    /**
     * @brief Gets the active variant selection of each selected prim.
     *
     * @param[in] paths Prims to inspect.
     *
     * @return The variant selections, one entry per path, or the failure.
     */
    virtual Result<std::vector<VariantSelection>> getVariantSelection(const Query& paths) const = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<VariantSelection>> getVariantSelection(const Paths& paths) const
    {
        return getVariantSelection(Query(paths));
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<VariantSelection>> getVariantSelection(std::initializer_list<std::string> paths) const
    {
        return getVariantSelection(Query(paths));
    }

    /**
     * @brief Applies the same variant selection to each selected prim.
     *
     * @param[in] paths Prims to edit.
     * @param[in] variants Variant choice per variant set name.
     *
     * @return Success, or StatusCode::eInvalidArgument for an unknown variant set or choice.
     */
    virtual Result<void> setVariantSelection(const Query& paths, const VariantSelection& variants) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] variants Variant choice per variant set name.
     *
     * @return The result of the Query overload.
     */
    Result<void> setVariantSelection(const Paths& paths, const VariantSelection& variants)
    {
        return setVariantSelection(Query(paths), variants);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] variants Variant choice per variant set name.
     *
     * @return The result of the Query overload.
     */
    Result<void> setVariantSelection(std::initializer_list<std::string> paths, const VariantSelection& variants)
    {
        return setVariantSelection(Query(paths), variants);
    }

    /**
     * @brief Applies an API schema to each selected prim.
     * @details An already applied schema counts as a success. A false flag means the schema cannot be applied to
     * that prim.
     *
     * @param[in] paths Prims to edit.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return Whether the schema was applied, one flag per path, or the failure.
     *
     * @note Overrides must keep the default argument, since it binds to the static type.
     */
    virtual Result<std::vector<bool>> applyApi(const Query& paths,
                                               std::string_view schemaType,
                                               std::optional<std::string_view> instanceName = std::nullopt) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> applyApi(const Paths& paths,
                                       std::string_view schemaType,
                                       std::optional<std::string_view> instanceName = std::nullopt)
    {
        return applyApi(Query(paths), schemaType, instanceName);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> applyApi(std::initializer_list<std::string> paths,
                                       std::string_view schemaType,
                                       std::optional<std::string_view> instanceName = std::nullopt)
    {
        return applyApi(Query(paths), schemaType, instanceName);
    }

    /**
     * @brief Removes an API schema from each selected prim.
     * @details A schema that is not applied counts as a success, so the flags do not report whether it was present.
     * A false flag means the schema cannot be removed from that prim.
     *
     * @param[in] paths Prims to edit.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return Whether the schema was removed, one flag per path, or the failure.
     *
     * @note Overrides must keep the default argument, since it binds to the static type.
     */
    virtual Result<std::vector<bool>> removeApi(const Query& paths,
                                                std::string_view schemaType,
                                                std::optional<std::string_view> instanceName = std::nullopt) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> removeApi(const Paths& paths,
                                        std::string_view schemaType,
                                        std::optional<std::string_view> instanceName = std::nullopt)
    {
        return removeApi(Query(paths), schemaType, instanceName);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> removeApi(std::initializer_list<std::string> paths,
                                        std::string_view schemaType,
                                        std::optional<std::string_view> instanceName = std::nullopt)
    {
        return removeApi(Query(paths), schemaType, instanceName);
    }

    /**
     * @brief Checks whether each selected prim is, or derives from, a schema type.
     *
     * @param[in] paths Prims to inspect.
     * @param[in] schemaType Schema type name.
     *
     * @return Whether the prim is of the schema type, one flag per path, or StatusCode::eInvalidArgument for an
     * unknown schema type.
     */
    virtual Result<std::vector<bool>> isA(const Query& paths, std::string_view schemaType) const = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType Schema type name.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> isA(const Paths& paths, std::string_view schemaType) const
    {
        return isA(Query(paths), schemaType);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType Schema type name.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> isA(std::initializer_list<std::string> paths, std::string_view schemaType) const
    {
        return isA(Query(paths), schemaType);
    }

    /**
     * @brief Checks whether an API schema is applied to each selected prim.
     *
     * @param[in] paths Prims to inspect.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return Whether the schema is applied, one flag per path, or StatusCode::eInvalidArgument for a schema type
     * that is not an applied API schema.
     *
     * @note Overrides must keep the default argument, since it binds to the static type.
     */
    virtual Result<std::vector<bool>> hasApi(const Query& paths,
                                             std::string_view schemaType,
                                             std::optional<std::string_view> instanceName = std::nullopt) const = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> hasApi(const Paths& paths,
                                     std::string_view schemaType,
                                     std::optional<std::string_view> instanceName = std::nullopt) const
    {
        return hasApi(Query(paths), schemaType, instanceName);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] schemaType API schema type name.
     * @param[in] instanceName Instance name for a multiple-apply schema, or no value for a single-apply schema.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<bool>> hasApi(std::initializer_list<std::string> paths,
                                     std::string_view schemaType,
                                     std::optional<std::string_view> instanceName = std::nullopt) const
    {
        return hasApi(Query(paths), schemaType, instanceName);
    }

    /**
     * @brief Defines each selected prim with the given type.
     *
     * @param[in] paths Prims to define.
     * @param[in] typeName Prim type name.
     *
     * @return Success, or the failure.
     */
    virtual Result<void> definePrim(const Query& paths, std::string_view typeName) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] typeName Prim type name.
     *
     * @return The result of the Query overload.
     */
    Result<void> definePrim(const Paths& paths, std::string_view typeName)
    {
        return definePrim(Query(paths), typeName);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] typeName Prim type name.
     *
     * @return The result of the Query overload.
     */
    Result<void> definePrim(std::initializer_list<std::string> paths, std::string_view typeName)
    {
        return definePrim(Query(paths), typeName);
    }

    /**
     * @brief Removes each selected prim and all its descendants.
     *
     * @param[in] paths Prims to remove.
     *
     * @return Success, or the failure.
     */
    virtual Result<void> removePrim(const Query& paths) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     *
     * @return The result of the Query overload.
     */
    Result<void> removePrim(const Paths& paths)
    {
        return removePrim(Query(paths));
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     *
     * @return The result of the Query overload.
     */
    Result<void> removePrim(std::initializer_list<std::string> paths)
    {
        return removePrim(Query(paths));
    }

    /**
     * @brief Clones a prim and its descendants to each explicit destination path.
     * @details Internal paths in the subtree are rebased to each destination. A simulation view stages the clone
     * for publication with its activation's output. Backends without cloning support return eNotSupported.
     * @param[in] source Source prim path.
     * @param[in] targets Destination prim paths, whose parents must exist.
     * @return Success, or the failure. Destination conflicts can be reported at publication by a simulation view.
     */
    virtual Result<void> clonePrim(std::string_view /*source*/, const std::vector<std::string>& /*targets*/)
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Subtree cloning is not supported", {} });
    }

    /**
     * @brief Moves one prim and its descendants to a new path.
     *
     * @param[in] from Current prim path.
     * @param[in] to New prim path.
     *
     * @return Success, or the failure.
     */
    virtual Result<void> movePrim(std::string_view from, std::string_view to) = 0;

    /**
     * @brief Creates an attribute of the given type on each selected prim, without a value.
     *
     * @param[in] paths Prims to edit.
     * @param[in] attribute Attribute name.
     * @param[in] typeName Attribute value type name.
     *
     * @return Success, or StatusCode::eInvalidArgument for a read-only attribute name.
     */
    virtual Result<void> createPrimAttribute(const Query& paths, std::string_view attribute, std::string_view typeName) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] typeName Attribute value type name.
     *
     * @return The result of the Query overload.
     */
    Result<void> createPrimAttribute(const Paths& paths, std::string_view attribute, std::string_view typeName)
    {
        return createPrimAttribute(Query(paths), attribute, typeName);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] typeName Attribute value type name.
     *
     * @return The result of the Query overload.
     */
    Result<void> createPrimAttribute(std::initializer_list<std::string> paths,
                                     std::string_view attribute,
                                     std::string_view typeName)
    {
        return createPrimAttribute(Query(paths), attribute, typeName);
    }

    /**
     * @brief Removes an attribute from each selected prim.
     *
     * @param[in] paths Prims to edit.
     * @param[in] attribute Attribute name.
     *
     * @return Success, or StatusCode::eInvalidArgument for a read-only attribute name.
     */
    virtual Result<void> removePrimAttribute(const Query& paths, std::string_view attribute) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     *
     * @return The result of the Query overload.
     */
    Result<void> removePrimAttribute(const Paths& paths, std::string_view attribute)
    {
        return removePrimAttribute(Query(paths), attribute);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     *
     * @return The result of the Query overload.
     */
    Result<void> removePrimAttribute(std::initializer_list<std::string> paths, std::string_view attribute)
    {
        return removePrimAttribute(Query(paths), attribute);
    }

    /**
     * @brief Gets the connection sources of an attribute on each selected prim.
     * @details An attribute that does not exist has no connection sources.
     *
     * @param[in] paths Prims to inspect.
     * @param[in] attribute Attribute name.
     *
     * @return The source attribute paths, such as "/World/Material/Shader.outputs:surface", one list per path,
     * or the failure.
     */
    virtual Result<std::vector<AttributeConnections>> getPrimAttributeConnections(const Query& paths,
                                                                                  std::string_view attribute) const = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<AttributeConnections>> getPrimAttributeConnections(const Paths& paths,
                                                                          std::string_view attribute) const
    {
        return getPrimAttributeConnections(Query(paths), attribute);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<AttributeConnections>> getPrimAttributeConnections(std::initializer_list<std::string> paths,
                                                                          std::string_view attribute) const
    {
        return getPrimAttributeConnections(Query(paths), attribute);
    }

    /**
     * @brief Sets the connection sources of an existing attribute on each selected prim, replacing the previous ones.
     *
     * @param[in] paths Prims to edit.
     * @param[in] attribute Attribute name.
     * @param[in] sources Source attribute paths, such as "/World/Material/Shader.outputs:surface", one list per path.
     *                    An empty list removes the connections of that path.
     *
     * @return Success, or the failure, such as StatusCode::eInvalidArgument for a source count that does not match
     * the path count or a source that is not an attribute path, or StatusCode::eNotFound for a missing prim or
     * attribute.
     */
    virtual Result<void> setPrimAttributeConnections(const Query& paths,
                                                     std::string_view attribute,
                                                     const std::vector<AttributeConnections>& sources) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] sources Source attribute paths, such as "/World/Material/Shader.outputs:surface", one list per path.
     *                    An empty list removes the connections of that path.
     *
     * @return The result of the Query overload.
     */
    Result<void> setPrimAttributeConnections(const Paths& paths,
                                             std::string_view attribute,
                                             const std::vector<AttributeConnections>& sources)
    {
        return setPrimAttributeConnections(Query(paths), attribute, sources);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] sources Source attribute paths, such as "/World/Material/Shader.outputs:surface", one list per path.
     *                    An empty list removes the connections of that path.
     *
     * @return The result of the Query overload.
     */
    Result<void> setPrimAttributeConnections(std::initializer_list<std::string> paths,
                                             std::string_view attribute,
                                             const std::vector<AttributeConnections>& sources)
    {
        return setPrimAttributeConnections(Query(paths), attribute, sources);
    }

    /**
     * @brief Gets the relationship targets of a relationship on each selected prim.
     * @details An absent relationship has no targets. Direct targets are returned without forwarding.
     *
     * @param[in] paths Prims to inspect.
     * @param[in] relationship Relationship name.
     *
     * @return The target paths, such as "/World/Camera", one list per path,
     * or the failure.
     */
    virtual Result<std::vector<std::vector<std::string>>> getPrimRelationshipTargets(const Query& /*paths*/,
                                                                                     std::string_view /*relationship*/) const
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Relationship targets are not supported", {} });
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] relationship Relationship name.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<std::vector<std::string>>> getPrimRelationshipTargets(const Paths& paths,
                                                                             std::string_view relationship) const
    {
        return getPrimRelationshipTargets(Query(paths), relationship);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] relationship Relationship name.
     *
     * @return The result of the Query overload.
     */
    Result<std::vector<std::vector<std::string>>> getPrimRelationshipTargets(std::initializer_list<std::string> paths,
                                                                             std::string_view relationship) const
    {
        return getPrimRelationshipTargets(Query(paths), relationship);
    }

    /**
     * @brief Sets relationship targets on each selected prim, replacing the previous ones.
     *
     * @details Creates a non-custom relationship when absent. Targets need not exist.
     *          Name and target syntax validation depends on the backend.
     * @param[in] paths Prims to edit.
     * @param[in] relationship Relationship name.
     * @param[in] targets Absolute target prim paths, such as "/World/Camera", one list per path.
     *                    An empty list removes the targets of that path.
     *
     * @return Success, or the failure, such as StatusCode::eInvalidArgument for a target count that does not match
     * the path count, or StatusCode::eNotFound for a missing prim. Backend name and target errors are propagated.
     */
    virtual Result<void> setPrimRelationshipTargets(const Query& /*paths*/,
                                                    std::string_view /*relationship*/,
                                                    const std::vector<std::vector<std::string>>& /*targets*/)
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Relationship targets are not supported", {} });
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] relationship Relationship name.
     * @param[in] targets Absolute target prim paths, such as "/World/Camera", one list per path.
     *                    An empty list removes the targets of that path.
     *
     * @return The result of the Query overload.
     */
    Result<void> setPrimRelationshipTargets(const Paths& paths,
                                            std::string_view relationship,
                                            const std::vector<std::vector<std::string>>& targets)
    {
        return setPrimRelationshipTargets(Query(paths), relationship, targets);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] relationship Relationship name.
     * @param[in] targets Absolute target prim paths, such as "/World/Camera", one list per path.
     *                    An empty list removes the targets of that path.
     *
     * @return The result of the Query overload.
     */
    Result<void> setPrimRelationshipTargets(std::initializer_list<std::string> paths,
                                            std::string_view relationship,
                                            const std::vector<std::vector<std::string>>& targets)
    {
        return setPrimRelationshipTargets(Query(paths), relationship, targets);
    }

    /**
     * @brief Gets one metadata field of a property on each selected prim.
     * @details Values are returned like attribute values: string and token fields, such as "interpolation", as a
     * string list; string and token array fields as a nested string list; and numeric fields, such as "elementSize",
     * as an Array with one row per path. A field that is not authored reads as an empty string, an empty list, or
     * zeros; schema fallback values are not reported. A backend that keeps no metadata schema reads a field that no
     * selected prim stores as empty strings, and one that only some selected prims store as an empty string list.
     *
     * @param[in] paths Prims to inspect.
     * @param[in] property Attribute or relationship name.
     * @param[in] key Metadata field name.
     *
     * @return The values, one per path, or an empty string list as described above; or the failure, such as
     * StatusCode::eNotFound for a missing prim or property, or StatusCode::eInvalidArgument for a field that is unknown
     * or has an unsupported value type.
     */
    virtual Result<Values> getPrimPropertyMetadata(const Query& /*paths*/,
                                                   std::string_view /*property*/,
                                                   std::string_view /*key*/) const
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Property metadata is not supported", {} });
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] property Attribute or relationship name.
     * @param[in] key Metadata field name.
     *
     * @return The result of the Query overload.
     */
    Result<Values> getPrimPropertyMetadata(const Paths& paths, std::string_view property, std::string_view key) const
    {
        return getPrimPropertyMetadata(Query(paths), property, key);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] property Attribute or relationship name.
     * @param[in] key Metadata field name.
     *
     * @return The result of the Query overload.
     */
    Result<Values> getPrimPropertyMetadata(std::initializer_list<std::string> paths,
                                           std::string_view property,
                                           std::string_view key) const
    {
        return getPrimPropertyMetadata(Query(paths), property, key);
    }

    /**
     * @brief Sets one metadata field of an existing property on each selected prim.
     * @details Values are given like attribute values and converted to the field's type. A single string, a 0-D Array,
     * or a batch of one value is applied to every path.
     *
     * @param[in] paths Prims to edit.
     * @param[in] property Attribute or relationship name.
     * @param[in] key Metadata field name.
     * @param[in] values One value per path: strings, string lists, or an Array with one row per path.
     *
     * @return Success, or the failure, such as StatusCode::eInvalidArgument for a value count that does not match
     * the path count, values that do not match the field's type, or a field that is unknown or has an unsupported value
     * type, or StatusCode::eNotFound for a missing prim or property.
     */
    virtual Result<void> setPrimPropertyMetadata(const Query& /*paths*/,
                                                 std::string_view /*property*/,
                                                 std::string_view /*key*/,
                                                 const Values& /*values*/)
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Property metadata is not supported", {} });
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] property Attribute or relationship name.
     * @param[in] key Metadata field name.
     * @param[in] values One value per path: strings, string lists, or an Array with one row per path.
     *
     * @return The result of the Query overload.
     */
    Result<void> setPrimPropertyMetadata(const Paths& paths,
                                         std::string_view property,
                                         std::string_view key,
                                         const Values& values)
    {
        return setPrimPropertyMetadata(Query(paths), property, key, values);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] property Attribute or relationship name.
     * @param[in] key Metadata field name.
     * @param[in] values One value per path: strings, string lists, or an Array with one row per path.
     *
     * @return The result of the Query overload.
     */
    Result<void> setPrimPropertyMetadata(std::initializer_list<std::string> paths,
                                         std::string_view property,
                                         std::string_view key,
                                         const Values& values)
    {
        return setPrimPropertyMetadata(Query(paths), property, key, values);
    }
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
