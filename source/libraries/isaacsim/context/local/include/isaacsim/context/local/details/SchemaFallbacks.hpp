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

#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/local/Export.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @brief Layout of the values that schema fallbacks complete, which a numeric fallback takes, so that it reads as a
 * stored value of its type does.
 */
enum class RowLayout
{
    /**
     * @brief As a read of the OVStage stage gives values: the components of an element on a trailing axis, `(rows,
     * components)` or `(rows, elements, components)`, such as `(rows, 1)` for a `float` and `(rows, elements, 1)` for a
     * `float[]`, in the element type the stage stores, such as 16-bit floats for a `half`.
     */
    eStage,
    /**
     * @brief As usd::ovstage::toStageLayout() lays out a read of a simulation's published state: as eStage, except
     * `uint64` and `uint64[]`, which World State leaves unnamed, so they keep its layout: `(rows,)` or `(rows,
     * elements)` in a read, and `(1)` or `(elements)` in a table row. The stored rows of a table column without a type
     * name, as of prims that store different types, keep World State's layout too, and a fallback there has the layout
     * eWorldState gives it, in the element type of the column's first stored row; for an empty quaternion, matrix or
     * frame array that layout is OpenUSD's `(0, 0)`, and World State lays out a matrix as `(4, 4)` but a frame as
     * `(16)`.
     */
    ePublished,
    /** @brief As the World State service reads scalars, `(rows,)`; other fallbacks keep the layout OpenUSD reads. */
    eWorldState,
};

/**
 * @brief Completes a read that failed for lack of a value with the schema fallbacks of the unauthored attributes, as
 * OpenUSD reads them.
 * @details Applies only when @p failed is an absence (interfaces::details::isAbsent()) and @p attribute is not
 * structural (named `usd-`).
 * The prims come from @p structure, by their `usd-path`, `usd-prim-type` and `usd-schemas`, and the fallbacks from
 * @p schemas, for each prim's type and applied API schemas. Each prim is then read alone with @p readPrim: a prim
 * read that fails as absent takes its fallback, and the rows are stacked in the path order. When @p paths lists one
 * path and @p failed reports that its prim lacks only the value (interfaces::details::Absence::eAttribute), that
 * failed read is the one @p readPrim would make, so the prim is not read again and takes its fallback. A numeric
 * row taken from @p readPrim keeps its shape and element type; a numeric fallback has the shape and element type that
 * @p layout gives a stored value of its type. Rows are never converted to one type: rows of different kinds (numbers
 * or text), numbers of different element types or ranks, or text of different type names refuse the read with
 * StatusCode::eInvalidArgument and the `attribute` and `incompatible_rows` details. The values name the type that
 * the rows name, as `<type>_array` for an array type, when every row that names one names the same type.
 *
 * @param[in] failed The read to complete.
 * @param[in] paths Prims of the read.
 * @param[in] attribute Attribute of the read.
 * @param[in] structure Context that resolves the prims and their schemas.
 * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the fallbacks.
 * @param[in] readPrim Reads @p attribute of one prim, as the failed read did; not called for the one listed path above.
 * Neither it nor @p structure may take a lock that the caller holds.
 * @param[in] layout Layout of the values that @p readPrim reads.
 * @return The completed values, or @p failed when a prim is missing, a prim lacking a value has no schema fallback
 * for @p attribute, a prim read fails otherwise, or the rows cannot stack; the refusal above when the rows differ in
 * type.
 */
ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<interfaces::Values> readSchemaFallbacks(
    interfaces::Result<interfaces::Values> failed,
    const interfaces::Query& paths,
    std::string_view attribute,
    const interfaces::IData& structure,
    const interfaces::IPrim& schemas,
    const std::function<interfaces::Result<interfaces::Values>(const interfaces::Query&)>& readPrim,
    RowLayout layout);

/**
 * @brief Counts of the work that the row type check (checkRowTypes(), checkTableRowTypes()) and readSchemaFallbacks()
 * do, over the process; for tests.
 */
struct RowTypeCounts
{
    std::atomic<size_t> gates{ 0 }; //!< Reads and columns of two rows or more that the gate looked at.
    std::atomic<size_t> trips{ 0 }; //!< Of those, the ones whose rows may not hold a declared type.
    std::atomic<size_t> structureReads{ 0 }; //!< Reads of the prims' types and applied schemas (each batch or prim).
    std::atomic<size_t> listings{ 0 }; //!< Listings of a filter's prims.
    std::atomic<size_t> stacks{ 0 }; //!< Rows of single-prim reads that readSchemaFallbacks() stacked.
    std::atomic<size_t> stackRefusals{ 0 }; //!< Of those, the stacks refused for rows of different types.

    /** @brief Sets every count to zero. */
    void reset()
    {
        for (auto* count : { &gates, &trips, &structureReads, &listings, &stacks, &stackRefusals })
        {
            count->store(0);
        }
    }
};

/** @brief The process's RowTypeCounts. */
ISAACSIM_CONTEXT_LOCAL_API details::RowTypeCounts& rowTypeCounts();

/** @brief Reads an attribute of a query as the read being checked did, from the same provider and state. */
using RawRead = std::function<interfaces::Result<interfaces::Values>(const interfaces::Query&)>;

/**
 * @brief Refuses a read of several prims whose rows may not have each prim's declared type.
 * @details One dense read of several prims, of the OVStage stage or of World State, can return one prim's value in
 * another prim's type, as for an unauthored schema fallback beside a stored value of another type. The check applies
 * to a successful read of two rows or more of an attribute that is not structural (named `usd-`):
 * - The gate passes, reading nothing, when no registered schema declares @p attribute with a fallback
 *   (usd::openusd::getDeclaredAttributeTypes()), or when the rows hold every declared type: the same element type,
 *   array-ness, component count and text type, or unnamed text where every declared type is text.
 * - Otherwise the prims' types and applied schemas are read through @p structure, and the read is refused when a
 *   prim whose schemas declare @p attribute has a declared type that the rows do not hold, or when a prim's
 *   declaration cannot be resolved. Prims whose schemas do not declare @p attribute are not compared.
 * A filter's prims are first listed through @p structure and read again by that list with @p readRaw, which must give
 * the same rows.
 *
 * @param[in] read The read to check, or its failure, which is returned as it is.
 * @param[in] paths Prims of the read.
 * @param[in] attribute Attribute of the read.
 * @param[in] structure Context that resolves the prims and their schemas, at the read's state.
 * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the declarations.
 * @param[in] readRaw Reads @p attribute as the read did, without the check. Neither it nor @p structure may take a lock
 * that the caller holds.
 * @param[in] layout Layout of the values of @p read.
 * @return @p read; StatusCode::eInvalidArgument with the `attribute` and `incompatible_rows` details when the rows may
 * not have a prim's type; StatusCode::ePreconditionFailed when a filter's prims changed during the read; or the failure
 * of a listing, a read again or a structure read.
 */
ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<interfaces::Values> checkRowTypes(interfaces::Result<interfaces::Values> read,
                                                                                const interfaces::Query& paths,
                                                                                std::string_view attribute,
                                                                                const interfaces::IData& structure,
                                                                                const interfaces::IPrim& schemas,
                                                                                const RawRead& readRaw,
                                                                                RowLayout layout);

/**
 * @brief Refuses a table of World State whose column has a row that may not have its prim's declared type.
 * @details One dense read of World State can return one prim's value in another prim's type, and
 * fillSchemaFallbacks() converts an empty row's fallback to the column's first present row. A column of two rows or
 * more of an attribute that is not structural is checked cell by cell when it does not pass passesRowTypeGate():
 * - a present row must hold the declared type of its prim, if its prim's schemas declare the attribute;
 * - an empty row whose prim declares a fallback value must have a fallback type that the column's first present row
 *   holds.
 * A prim whose declaration cannot be resolved refuses the table.
 * @param[in] table The table, in World State's layout, before usd::ovstage::toStageLayout().
 * @param[in] structure Context that resolves the table's prims and their schemas, at the table's state.
 * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the declarations.
 * @return Success; StatusCode::eInvalidArgument with the `attribute` and `incompatible_rows` details for a column that
 * does not pass; or the failure of the structure read.
 */
ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<void> checkTableRowTypes(const interfaces::AttributeTable& table,
                                                                       const interfaces::IData& structure,
                                                                       const interfaces::IPrim& schemas);

/**
 * @brief Whether a column's present rows each hold every type that registered schemas declare its attribute with,
 * as checkRowTypes()'s gate tells from metadata alone; true for structural columns and columns of fewer than two rows.
 * @param[in] column The column.
 * @param[in] layout Layout of the rows: RowLayout::eStage, or RowLayout::ePublished for World State's own layout of a
 * table, in which a row of a column without a type name holds a scalar type as one axis of its components.
 */
ISAACSIM_CONTEXT_LOCAL_API bool passesRowTypeGate(const interfaces::AttributeColumn& column, RowLayout layout);

/**
 * @brief Whether every empty row of a column whose prim declares a fallback value declares the column's type name, so
 * that fillSchemaFallbacks() fills it in its own type; true for a column without a type name or without empty rows.
 * @param[in] column The column, of the prims of @p paths in their order.
 * @param[in] paths The table's prims.
 * @param[in] structure Context that resolves the prims and their schemas.
 * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the declarations.
 * @return Whether the column keeps its name; false when the prims or their schemas cannot be read.
 */
ISAACSIM_CONTEXT_LOCAL_API bool fallbacksHaveColumnType(const interfaces::AttributeColumn& column,
                                                        const interfaces::Query& paths,
                                                        const interfaces::IData& structure,
                                                        const interfaces::IPrim& schemas);

/**
 * @brief Converts a USD value type name to the interfaces::Values type naming, which spells `float[]` as
 * `float_array`.
 * @param[in] typeName USD value type name, such as `float3` or `float[]`.
 * @return The name in the Values type naming.
 */
ISAACSIM_CONTEXT_LOCAL_API std::string toValuesTypeName(std::string typeName);

/** @brief How fillSchemaFallbacks() treats a table that the prims' schemas cannot fill. */
enum class TableChecks
{
    /** @brief Leave such a table as it is, for a reader whose packing reports the rows that stay empty. */
    eNone,
    /**
     * @brief Fail as a table of a simulation's published state must: as absent for a missing prim, with the failure of
     * the read of the prims, and with StatusCode::eNotSupported for a text fallback, as for an authored text value.
     */
    eSelection,
};

/** @brief The type fillSchemaFallbacks() gives a row it fills in a column without a type name. */
enum class FilledTypes
{
    /** @brief The type and device of an authored row of the column, for a reader that packs the column. */
    eAuthored,
    /**
     * @brief The type the prim's schema gives its fallback, as a read of the prim alone gives it, for a table whose
     * rows of different types each keep their own.
     */
    eDeclared,
};

/**
 * @brief Fills the rows of a table that hold no value with the numeric schema fallbacks the prims' types and applied
 * schemas declare.
 * @details A filled row has the shape and element type that @p layout gives a table row of a stored value of its type,
 * then the element type and device of an authored row of its column, unless the column has none, or has no type name
 * and @p filledTypes is FilledTypes::eDeclared. Structural columns, rows without a numeric fallback, and a table whose
 * prims cannot be read, or are not those @p paths selects, are left as they are, except as @p checks says. With
 * TableChecks::eSelection, the prims are read to fill a row, or, for a path list, when a row stays empty or the table
 * has no column, so a missing prim fails as absent and another failure of that read is returned, and a row whose
 * fallback is text fails with StatusCode::eNotSupported.
 *
 * @param[in] table The table, or its failure, which is returned as it is.
 * @param[in] paths Prims the table was read for.
 * @param[in] structure Context that resolves prim types and applied schemas.
 * @param[in] schemas Context whose schema registry supplies the fallbacks.
 * @param[in] layout Layout of the table's rows, without the row axis.
 * @param[in] checks How to treat a table the schemas cannot fill.
 * @param[in] filledTypes The type of a filled row in a column without a type name.
 * @return The table with its fallbacks, or the failure.
 */
ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<interfaces::AttributeTable> fillSchemaFallbacks(
    interfaces::Result<interfaces::AttributeTable> table,
    const interfaces::Query& paths,
    const interfaces::IData& structure,
    const interfaces::IPrim& schemas,
    RowLayout layout,
    TableChecks checks,
    FilledTypes filledTypes);

/**
 * @brief Tells, for each of some attributes, whether the schemas of any prim of a query declare it with a fallback,
 * which readSchemaFallbacks() would then read and fillSchemaFallbacks() could fill an empty row with.
 * @details The prims, their types and their applied schemas are read once for all attributes, as those functions read
 * them, and a prim's declaration is found as they find it.
 *
 * @param[in] paths Query of the prims.
 * @param[in] prims The prims that @p paths is expected to select, in order.
 * @param[in] attributes The attributes.
 * @param[in] structure Context that resolves the prims, their types and their applied schemas.
 * @param[in] schemas Context whose schema registry gives the declarations.
 * @return Whether each attribute has a declared fallback on a prim; no value when the prims cannot be read or are not
 * @p prims.
 */
ISAACSIM_CONTEXT_LOCAL_API std::optional<std::vector<bool>> findFallbackDeclarations(
    const interfaces::Query& paths,
    const std::vector<std::string>& prims,
    const std::vector<std::string>& attributes,
    const interfaces::IData& structure,
    const interfaces::IPrim& schemas);

/**
 * @brief Tells, for each of some attributes, whether the schemas of any of some prims declare it with a fallback, for
 * prims whose types and applied schemas are known, as the other overload finds it from the ones it reads.
 *
 * @param[in] types Type of each prim, empty for a typeless one.
 * @param[in] applied Applied API schemas of each prim, in the order the prim lists them.
 * @param[in] attributes The attributes.
 * @param[in] schemas Context whose schema registry gives the declarations.
 * @return Whether each attribute has a declared fallback on a prim, or no value if @p types and @p applied do not have
 * one entry per prim each.
 */
ISAACSIM_CONTEXT_LOCAL_API std::optional<std::vector<bool>> findFallbackDeclarations(
    const std::vector<std::string>& types,
    const std::vector<std::vector<std::string>>& applied,
    const std::vector<std::string>& attributes,
    const interfaces::IPrim& schemas);

/**
 * @brief Creates, on the prims of @p paths that lack it, an attribute that their schemas declare, so that a write
 * of a value that a read reported as the schema fallback can store it.
 * @details The prims and their declarations come from @p structure and @p schemas as for readSchemaFallbacks(). The
 * attribute is created, with its declared type, on every prim whose read with @p readPrim fails as absent, or on
 * none: nothing is created when such a prim's schemas do not declare @p attribute, when
 * a prim read fails otherwise, when a prim is missing, or for a structural attribute (named `usd-`). When a creation
 * fails, the attributes created before it are removed.
 *
 * @param[in] paths Prims of the write.
 * @param[in] attribute Attribute of the write.
 * @param[in] structure Context that resolves the prims and their schemas.
 * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the declarations.
 * @param[in] readPrim Reads @p attribute of one prim from @p target. Neither it nor @p structure may take a lock
 * that the caller holds.
 * @param[in,out] target Context that stores the attribute.
 * @return The prims the attribute was created on, possibly none, or the error of a creation that failed.
 */
ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<std::vector<std::string>> createSchemaAttributes(
    const interfaces::Query& paths,
    std::string_view attribute,
    const interfaces::IData& structure,
    const interfaces::IPrim& schemas,
    const std::function<interfaces::Result<interfaces::Values>(const interfaces::Query&)>& readPrim,
    interfaces::IPrim& target);

/**
 * @brief Returns the type that the schemas of every prim of @p paths declare @p attribute with, in the naming of
 * interfaces::Values type names (`float`, `color3f`, `float3_array`).
 * @details The prims and their declarations come from @p structure and @p schemas as for readSchemaFallbacks().
 *
 * @param[in] paths Prims of the write.
 * @param[in] attribute The attribute.
 * @param[in] structure Context that resolves the prims and their schemas.
 * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the declarations.
 * @return The declared type, or no value when a prim is missing, a prim's schemas do not declare the attribute, the
 * prims declare it with different types, or the attribute is structural (named `usd-`).
 */
ISAACSIM_CONTEXT_LOCAL_API std::optional<std::string> declaredTypeName(const interfaces::Query& paths,
                                                                       std::string_view attribute,
                                                                       const interfaces::IData& structure,
                                                                       const interfaces::IPrim& schemas);

/** @brief The prims of a query, each with its applied API schemas and whether its schemas declare an attribute. */
struct SchemaDeclarations
{
    std::vector<std::string> prims; //!< The prims, in query order.
    /** @brief Each prim's API schemas, as the structure context lists them, which for an OVStage stage include the
     * type's built-in API schemas. */
    std::vector<std::vector<std::string>> appliedSchemas;
    std::vector<bool> declared; //!< Whether each prim's type or applied schemas declare the attribute.
};

/**
 * @brief Gets, for each prim of a query, its applied API schemas and whether its type or applied schemas declare an
 * attribute.
 *
 * @param[in] paths Prims to inspect.
 * @param[in] attribute Attribute to look for.
 * @param[in] structure Context that resolves the prims, their types and their applied schemas.
 * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the declarations.
 * @return The prims' schemas and declarations, none when the query selects no prim; or the failure of reading the prims
 * or their schemas, such as the absence of a missing prim. A typeless prim's type reads as empty; its applied API
 * schemas declare their attributes, though it has no definition that gives them a fallback.
 */
ISAACSIM_CONTEXT_LOCAL_API interfaces::Result<details::SchemaDeclarations> findSchemaDeclarations(
    const interfaces::Query& paths,
    std::string_view attribute,
    const interfaces::IData& structure,
    const interfaces::IPrim& schemas);

/**
 * @brief Names, on a write a simulation may create the attribute from, the type the prims' schemas declare, which the
 * values alone do not give.
 * @details A simulation that takes a write of an attribute a prim lacks creates the attribute from the values, which
 * do not say whether one number per prim is a scalar or an array of one number, whether three numbers per prim are a
 * vector or an array of three numbers, nor whether text is a token, a string or an asset path; it refuses to create one
 * from numbers of rank three or more. So untyped text is named, and untyped numbers with one number per row. Untyped
 * numbers with several per row are named when they have one row per prim, so that no row is broadcast to other prims,
 * and hold one value of the declared type per prim, or a whole number of its values per prim for an array type, in a
 * shape that the type keeps (interfaces::details::nameValuesTypeKeepingShape()). Declared types are cached per prims
 * and attribute for one generation of the structure, which the caller passes; a new generation clears the cache. A
 * write of the named values that is refused before it stores changes should be retried with the values as given: a
 * prim that holds the attribute may store it with a type other than the declared one. A caller that retries a batch
 * as a whole should keep the named type of several numbers per row only where no prim stores the attribute with
 * another type, so that such a column does not make the batch lose the other columns' types. Thread-safe.
 */
class ISAACSIM_CONTEXT_LOCAL_API CreationTypes
{
public:
    /**
     * @brief Returns @p values with the declared type of @p attribute named, if they can hold it.
     * @param[in] paths Prims of the write, as an explicit path list.
     * @param[in] attribute Attribute of the write.
     * @param[in] values Values of the write, untyped.
     * @param[in] structure Context that resolves the prims and their schemas.
     * @param[in] schemas Context whose IPrim::getSchemaAttributes() gives the declarations.
     * @param[in] generation Identifies the structure the cached types were found in; a different one clears them.
     * @return The named values, or no value for typed values, multi-array values, a path that is not a list, values
     * that cannot hold the declared type, or an attribute the prims do not all declare with one type.
     */
    std::optional<interfaces::Values> name(const interfaces::Query& paths,
                                           std::string_view attribute,
                                           const interfaces::Values& values,
                                           const interfaces::IData& structure,
                                           const interfaces::IPrim& schemas,
                                           uint64_t generation);

private:
    std::mutex m_mutex;
    uint64_t m_generation = 0;
    std::map<std::pair<std::string, std::vector<std::string>>, std::optional<std::string>> m_declared;
};

/**
 * @brief Removes the attributes that createSchemaAttributes() created, after the write they were created for failed,
 * so that reads return the schema fallback again.
 * @details Each prim's removal is attempted, whether or not another fails. The caller keeps other changes to the
 * stage out between the creation and the removal: the removal may discard values written meanwhile, and a change that
 * overlaps a removal can make it fail, which leaves that attribute without a value.
 *
 * @param[in] prims Prims the attribute was created on.
 * @param[in] attribute The attribute.
 * @param[in,out] target Context that stores the attribute.
 */
ISAACSIM_CONTEXT_LOCAL_API void removeSchemaAttributes(const std::vector<std::string>& prims,
                                                       std::string_view attribute,
                                                       interfaces::IPrim& target);

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
