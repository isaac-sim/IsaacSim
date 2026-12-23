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

#include <isaacsim/client/prims/Export.h>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

using InputValueType =
    std::variant<std::string, std::vector<std::string>, std::vector<std::vector<std::string>>, array::Array, interfaces::Values::ArrayList>;
using OutputValueType =
    std::variant<std::vector<std::string>, std::vector<std::vector<std::string>>, array::Array, interfaces::Values::ArrayList>;
using ColorType = std::variant<std::string, std::vector<std::string>, array::Array>;

/**
 * @class Prim
 * @brief High-level wrapper over one or more USD prims for batch attribute and schema operations.
 * @details
 * Wraps a list of USD prim paths and exposes a unified interface for querying and modifying prim
 * metadata, schema APIs, variant selections, and arbitrary attributes. All methods that accept an
 * @p indices parameter operate only on the prims at those positions; when @p indices is omitted,
 * all wrapped prims are processed.
 *
 * Paths may contain regular expressions; the constructor resolves them against the context
 * unless @p resolvePaths is @c false.
 *
 * Errors common to the methods of this class and its subclasses:
 * - An @p indices entry outside @c [-N, N) throws @c std::out_of_range, where @c N is the number of wrapped
 *   prims. Negative entries count from the end.
 * - A failed context operation throws @c interfaces::StatusError with the status reported by the context, for
 *   example INVALID_ARGUMENT with the absence detail when reading a missing attribute. Methods that add or
 *   remove prims, schemas, or attributes require a context that implements @c interfaces::IPrim, and other
 *   contexts throw @c interfaces::StatusError (NOT_SUPPORTED).
 */
class ISAACSIM_CLIENT_PRIMS_API Prim
{
public:
    /**
     * @brief Construct a Prim wrapper for one or more USD prim paths.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths  Single path string or list of path strings. May include regular
     *                   expressions that are expanded against the context.
     * @param[in] resolvePaths Whether to resolve and expand the given paths (@c true)
     *                         or use them as-is (@c false).
     * @throws std::invalid_argument if @p context is null.
     * @throws interfaces::StatusError with StatusCode::eNotSupported if @p context does not implement IData.
     * @throws std::runtime_error if @p resolvePaths is @c true and a path or expression does not resolve to an
     *         existing prim. See @ref resolvePaths for the cases.
     */
    Prim(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, bool resolvePaths = true);
    virtual ~Prim() = default;

    /**
     * @brief Return the number of wrapped prims.
     * @return Count of prims managed by this wrapper.
     */
    size_t size() const;

    /**
     * @brief Return the resolved stage paths of all wrapped prims.
     * @return Ordered list of absolute USD stage paths.
     */
    const std::vector<std::string>& paths() const;

    /**
     * @brief Return the simulation context retained by this wrapper.
     * @return The retained context.
     */
    std::shared_ptr<interfaces::IContext> getContext() const;

    /**
     * @brief Return a stage view over the context of the wrapped prims.
     * @return Stage view sharing this wrapper's context.
     */
    stage::Stage getStage() const;

    /**
     * @brief Resolve a path expression against the context.
     * @param[in] context           Simulation context of the prims.
     * @param[in] paths             Single path or list of paths, may include regular expressions.
     * @param[in] raiseOnMixedPaths If @c true, throws unless every input matches existing prims or every input is a
     *                              valid path to a non-existing prim.
     * @return A pair of (existing paths, non-existing paths). Existing paths list the matches of each input in
     *         input order. Non-existing paths list the inputs that match no prim but are valid prim paths. Inputs that
     *         match no prim and are not valid prim paths appear in neither list.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if @p raiseOnMixedPaths is @c true and the inputs neither all match existing prims
     *         nor all are valid paths to non-existing prims.
     */
    static std::tuple<std::vector<std::string>, std::vector<std::string>> resolvePaths(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        bool raiseOnMixedPaths = true);

    /**
     * @brief Get the prim names (leaf tokens of each path) for the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of name tokens, one per selected prim.
     */
    std::vector<std::string> getName(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the USD schema type names of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of type name strings, one per selected prim.
     */
    std::vector<std::string> getTypeName(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the parent prim paths of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of parent path strings, one per selected prim.
     */
    std::vector<std::string> getParent(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the direct child prim paths of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of child path lists, one list per selected prim.
     */
    std::vector<std::vector<std::string>> getChildren(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the variant sets and their available variants for the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of maps from variant-set name to list of available variant names,
     *         one map per selected prim.
     */
    std::vector<std::unordered_map<std::string, std::vector<std::string>>> getVariantSets(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the active variant selection for each selected prim.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of maps from variant-set name to selected variant name,
     *         one map per selected prim.
     */
    std::vector<std::unordered_map<std::string, std::string>> getVariantSelection(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the active variant selection on the selected prims.
     * @param[in] variants Map of variant-set name to variant name to activate.
     * @param[in] indices  Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setVariantSelection(const std::unordered_map<std::string, std::string>& variants,
                             const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Check whether each selected prim is typed as the given USD schema type.
     * @param[in] schemaType USD schema type name to test (e.g. @c "UsdGeomMesh").
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per selected prim.
     */
    array::Array isA(const std::string& schemaType, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Check whether each selected prim has the given USD API schema applied.
     * @param[in] schemaType   USD API schema type name.
     * @param[in] instanceName For multi-apply schemas, the instance name to check. Single-apply schemas leave this
     * empty.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per selected prim.
     */
    array::Array hasApi(const std::string& schemaType,
                        const std::optional<std::string>& instanceName = std::nullopt,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Apply a USD API schema to each selected prim.
     * @param[in] schemaType   USD API schema type name.
     * @param[in] instanceName For multi-apply schemas, the instance name to use.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per selected prim. A flag is @c true when the schema is
     *         applied, including when it was already applied, and @c false when the context cannot apply it to that
     *         prim. Other failures throw @c interfaces::StatusError.
     */
    array::Array applyApi(const std::string& schemaType,
                          const std::optional<std::string>& instanceName = std::nullopt,
                          const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Remove a USD API schema from each selected prim.
     * @param[in] schemaType   USD API schema type name.
     * @param[in] instanceName For multi-apply schemas, the instance name to remove.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per selected prim. A flag is @c true when the schema is
     *         not applied afterwards, including when it was never applied, and @c false when the context cannot
     *         remove it from that prim. Other failures throw @c interfaces::StatusError.
     */
    array::Array removeApi(const std::string& schemaType,
                           const std::optional<std::string>& instanceName = std::nullopt,
                           const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the names of all applied API schemas for each selected prim.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of schema name lists, one list per selected prim.
     */
    std::vector<std::vector<std::string>> getAppliedSchemas(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Create a custom attribute on each selected prim.
     * @param[in] attributeName Name of the attribute to create.
     * @param[in] typeName      USD value type name (e.g. @c "float", @c "double3").
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per selected prim. Every flag is @c true; failures
     *         throw @c interfaces::StatusError.
     */
    array::Array createAttribute(const std::string& attributeName,
                                 const std::string& typeName,
                                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Remove a custom attribute from each selected prim.
     * @param[in] attributeName Name of the attribute to remove.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per selected prim. Every flag is @c true; failures
     *         throw @c interfaces::StatusError.
     */
    array::Array removeAttribute(const std::string& attributeName,
                                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the values of a named attribute for each selected prim.
     * @param[in] attributeName Name of the attribute to query.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Attribute values as an @c OutputValueType variant (string list, nested string list, numeric array, or
     * multi-array list).
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    OutputValueType getAttributeValues(const std::string& attributeName,
                                       const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the values of a named attribute on each selected prim.
     * @param[in] attributeName Name of the attribute to set.
     * @param[in] values        New attribute values as an @c InputValueType variant, forwarded unchanged. Contexts
     *                          that support it broadcast a single value (or a single string) to every selected prim
     *                          according to the attribute's declared type. An empty selection writes nothing. A
     *                          write the context refuses as invalid is retried with the attribute's stored type
     *                          named only where the values already have its element type. The retry converts
     *                          no numbers; the context converts them only before the first start or to a type that
     *                          a schema declares, so during a run or while paused float64 values for a @c float
     *                          attribute that no schema declares keep the refusal.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setAttributeValues(const std::string& attributeName,
                            const InputValueType& values,
                            const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Read direct relationship targets, preserving target order.
     * @param[in] relationshipName Relationship name.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return One list of target paths per selected prim; absent relationships have empty lists.
     */
    std::vector<std::vector<std::string>> getRelationshipTargets(
        const std::string& relationshipName, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Replace relationship targets, creating a non-custom relationship when absent.
     * @param[in] relationshipName Relationship name.
     * @param[in] targets One list of absolute prim paths per selected prim. A single list broadcasts.
     *                    An empty inner list clears targets. Target prims need not exist yet. An empty selection
     *                    writes nothing.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if the outer list has neither one row nor one row per selected prim.
     */
    void setRelationshipTargets(const std::string& relationshipName,
                                const std::vector<std::vector<std::string>>& targets,
                                const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Read one metadata field of a property on each selected prim.
     * @param[in] propertyName Attribute or relationship name.
     * @param[in] key Metadata field name, such as @c "interpolation" or @c "elementSize".
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return One value per selected prim, as attribute values are returned: strings, lists of strings, or an array
     *         with one row per prim. A field that is not authored reads as an empty string, an empty list, or zeros.
     */
    OutputValueType getPropertyMetadata(const std::string& propertyName,
                                        const std::string& key,
                                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Author one metadata field of an existing property on each selected prim.
     * @param[in] propertyName Attribute or relationship name.
     * @param[in] key Metadata field name, such as @c "interpolation" or @c "elementSize".
     * @param[in] values One value per selected prim, given as attribute values are and converted to the field's type.
     *                   A single string, a scalar, or a batch of one value applies to every selected prim. An empty
     *                   selection writes nothing.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setPropertyMetadata(const std::string& propertyName,
                             const std::string& key,
                             const InputValueType& values,
                             const std::optional<array::Array>& indices = std::nullopt) const;

protected:
    /**
     * @brief Wraps existing prims, checking that each one is of the given schema type.
     * @details All four parameters are required so that no call can also match the public constructor: with
     *          three arguments, string literals would otherwise select its @c bool parameter.
     * @param[in] context      Simulation context retained by the wrapper.
     * @param[in] paths        Single path or list of paths. May include regular expressions.
     * @param[in] resolvePaths Whether to resolve and expand the given paths (@c true) or use them as-is
     *                         (@c false).
     * @param[in] typeName     USD schema type name every wrapped prim must be (e.g. @c "Cube", @c "Xformable").
     *                         If omitted, the prim types are not checked.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not correspond to an existing prim, or a prim is not of
     *         @p typeName.
     */
    Prim(std::shared_ptr<interfaces::IContext> context,
         const interfaces::Paths& paths,
         bool resolvePaths,
         const std::optional<std::string>& typeName);

    /**
     * @brief Defines new prims of the given type in the context.
     * @param[in] context  Simulation context of the prims.
     * @param[in] paths    Single path or list of paths to non-existing prims.
     * @param[in] typeName USD type name of the defined prims.
     * @return Paths of the defined prims.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws interfaces::StatusError if the context does not implement IPrim (NOT_SUPPORTED) or fails to
     *         define the prims.
     */
    static std::vector<std::string> _definePrims(const std::shared_ptr<interfaces::IContext>& context,
                                                 const interfaces::Paths& paths,
                                                 const std::string& typeName);

    /**
     * @brief Converts optional selection indices into non-negative index values.
     * @param[in] indices Indices of prims to select. Negative entries count from the end. If omitted, all wrapped
     *                    prims are selected.
     * @return One index in @c [0, N) per selected prim, in selection order.
     * @throws std::out_of_range if an entry is outside @c [-N, N).
     */
    std::vector<int64_t> _resolveIndexValues(const std::optional<array::Array>& indices) const;
    /**
     * @brief Returns the number of selected prims.
     * @param[in] indices Indices of prims to select. If omitted, all wrapped prims are selected.
     * @return Number of elements in @p indices, or the number of wrapped prims. Indices are not
     *         range-checked.
     */
    int64_t _resolveIndexedSize(const std::optional<array::Array>& indices) const;
    /**
     * @brief Returns paths for the selected prims.
     * @param[in] indices Indices of prims to select. If omitted, all wrapped prims are selected.
     * @return One path per selected prim, in selection order.
     * @throws std::out_of_range if an entry is outside @c [-N, N).
     */
    std::vector<std::string> _resolveIndexedPaths(const std::optional<array::Array>& indices) const;
    /**
     * @brief Expands a string or list of strings value to match the selected prim count.
     * @param[in] values       A single string, a one-element list (both broadcast), or one string per selected prim.
     * @param[in] indices      Indices of prims to select. If omitted, all wrapped prims are selected.
     * @param[in] argumentName Name of the caller's argument (in its Python form), reported in error messages.
     * @return One string per selected prim; none for an empty selection, whose values are not checked.
     * @throws std::invalid_argument if the selection is not empty and @p values is an empty list, or a list whose
     *         length is neither 1 nor the number of selected prims.
     */
    std::vector<std::string> _resolveStringList(const std::variant<std::string, std::vector<std::string>>& values,
                                                const std::optional<array::Array>& indices,
                                                const std::string& argumentName) const;

    /**
     * @brief Forwards a string or list of strings as attribute values, which the context broadcasts.
     * @param[in] values A single string or a list of strings.
     * @return @p values as an @c InputValueType holding the same alternative.
     */
    static InputValueType _toInputValue(const std::variant<std::string, std::vector<std::string>>& values);

    /**
     * @brief Author one property metadata field on each selected prim, if the context supports property metadata.
     * @details Contexts without property metadata, such as simulation views, leave the field unchanged.
     * @param[in] propertyName Attribute or relationship name.
     * @param[in] key Metadata field name.
     * @param[in] value Value authored on every selected prim.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void _setPropertyMetadataIfSupported(const std::string& propertyName,
                                         const std::string& key,
                                         const std::string& value,
                                         const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Returns the context selection for the selected prims.
     * @details Selections are cached per index list, so repeated calls with the same indices reuse one selection.
     * @param[in] indices Indices of prims to select. If omitted, all wrapped prims are selected.
     * @return Selection of the selected prims, in selection order.
     * @throws std::out_of_range if an entry is outside @c [-N, N).
     */
    interfaces::Query _resolveIndexedQuery(const std::optional<array::Array>& indices) const;

    /** @brief Resolved USD paths wrapped by this object. */
    std::vector<std::string> m_paths;
    /** @brief Reusable selection of all wrapped prims. */
    interfaces::Query m_query = interfaces::PrimPaths({});
    /** @brief Reusable selections indexed by their resolved index values. */
    mutable std::map<std::vector<int64_t>, interfaces::Query> m_indexQueries;
    /** @brief Protects indexed selection lookup and insertion. */
    std::shared_ptr<std::mutex> m_queryMutex = std::make_shared<std::mutex>();

    /** @brief Simulation context retained by this object. */
    std::shared_ptr<interfaces::IContext> m_context;
    /**
     * @brief Data access capability of m_context, looked up once at construction and owned by m_context.
     * @note Keep it in step with m_context: reassigning m_context alone leaves this pointer stale.
     */
    interfaces::IData* m_dataInterface = nullptr;
};

} // namespace prims
} // namespace client
} // namespace isaacsim
