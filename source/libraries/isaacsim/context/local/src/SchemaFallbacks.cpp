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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/interfaces/details/TypeNaming.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/local/details/SchemaFallbacks.hpp>
#include <isaacsim/usd/openusd/Schemas.hpp>
#include <isaacsim/usd/ovstage/StageLayout.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{

namespace
{

using interfaces::Result;
using interfaces::Values;
using isaacsim::common::array::Array;

/** @brief The value of one prim: a string, a string list, or a numeric array without the prim dimension. */
using Row = std::variant<std::string, std::vector<std::string>, Array>;

/** @brief Tells whether an attribute is structural, generated from the stage rather than stored (named `usd-`). */
bool isStructural(std::string_view attribute)
{
    return attribute.substr(0, 4) == "usd-";
}

/**
 * @brief Keeps the applied API schemas of a prim that the schema registry can apply to @p typeName.
 * @details OVStage lists a multiple-apply schema both bare and with each instance name, and lists schemas that the
 * OpenUSD registry may not know, such as renderer-specific ones; either fails a lookup of the whole list, and a
 * lookup of that schema alone.
 */
std::vector<std::string> filterAppliedSchemas(const interfaces::IPrim& schemas,
                                              const std::string& typeName,
                                              const std::vector<std::string>& appliedSchemas)
{
    std::vector<std::string> kept;
    kept.reserve(appliedSchemas.size());
    for (const auto& schema : appliedSchemas)
    {
        if (schemas.getSchemaAttributes(typeName, { schema }))
        {
            kept.push_back(schema);
        }
    }
    return kept;
}

/** @brief Gets the schema declaration of an attribute for a prim type and its applied API schemas, if it has one. */
std::optional<interfaces::SchemaAttribute> findDeclaration(const interfaces::IPrim& schemas,
                                                           const std::string& typeName,
                                                           const std::vector<std::string>& appliedSchemas,
                                                           std::string_view attribute,
                                                           bool* unresolved = nullptr)
{
    // Prims without a concrete type have no schema definition.
    if (typeName.empty())
    {
        return std::nullopt;
    }
    const auto find = [&](const Result<std::vector<interfaces::SchemaAttribute>>& definitions)
        -> std::optional<interfaces::SchemaAttribute>
    {
        if (!definitions)
        {
            return std::nullopt;
        }
        for (const auto& definition : definitions.getValue())
        {
            if (definition.name == attribute)
            {
                return definition;
            }
        }
        return std::nullopt;
    };
    if (const auto definitions = schemas.getSchemaAttributes(typeName, appliedSchemas))
    {
        return find(definitions);
    }
    const auto definitions =
        schemas.getSchemaAttributes(typeName, filterAppliedSchemas(schemas, typeName, appliedSchemas));
    if (unresolved)
    {
        *unresolved = !definitions;
    }
    return find(definitions);
}

/** @brief The prims of a query, each with the schema declaration of an attribute, if its schemas declare one. */
struct Declarations
{
    std::vector<std::string> prims;
    std::vector<std::optional<interfaces::SchemaAttribute>> declarations;
};

/** @brief The failure of a structural read whose rows are not of the expected kind. */
interfaces::Unexpected unexpectedRows(std::string_view attribute)
{
    return interfaces::Unexpected(
        interfaces::Status{ interfaces::StatusCode::eInternalError,
                            "The selected prims' '" + std::string(attribute) + "' rows have an unexpected kind",
                            {} });
}

/**
 * @brief Read one value of a structural attribute per prim, treating an unauthored one as empty: the applied schemas
 * of a prim without any, or the type of a typeless prim, which some providers omit.
 * @return The rows, or the failure of a read, such as the absence of a missing prim, which a read of several prims may
 * report only after the absence of a typeless prim's value.
 */
template <typename Rows>
Result<Rows> readPerPrim(const interfaces::IData& structure,
                         const interfaces::Query& paths,
                         const Values::StringList& prims,
                         std::string_view attribute)
{
    ++rowTypeCounts().structureReads;
    auto batch = structure.read(paths, attribute);
    if (batch)
    {
        if (auto* rows = std::get_if<Rows>(&batch.getValue().getStorage()))
        {
            return std::move(*rows);
        }
        return unexpectedRows(attribute);
    }
    if (interfaces::details::getAbsence(batch.getError()) != interfaces::details::Absence::eAttribute)
    {
        return interfaces::Unexpected(std::move(batch.getError()));
    }
    if (prims.size() == 1)
    {
        return Rows(1);
    }
    Rows result;
    result.reserve(prims.size());
    // A failed batch gives us no rows, so recover the authored values without assuming every selected prim lacks one.
    for (const auto& prim : prims)
    {
        ++rowTypeCounts().structureReads;
        auto row = structure.read(interfaces::Query(prim), attribute);
        if (!row)
        {
            if (interfaces::details::getAbsence(row.getError()) != interfaces::details::Absence::eAttribute)
            {
                return interfaces::Unexpected(std::move(row.getError()));
            }
            result.emplace_back();
            continue;
        }
        auto* rows = std::get_if<Rows>(&row.getValue().getStorage());
        if (!rows || rows->size() != 1)
        {
            return unexpectedRows(attribute);
        }
        result.push_back(std::move(rows->front()));
    }
    return result;
}

/** @brief Prim types and applied schemas for one selection. */
struct PrimSchemas
{
    Values::StringList prims;
    Values::StringList types;
    Values::NestedStringList applied;
};

/** @brief Reads the prims of a selection with their types and applied schemas; none for a selection of no prim. */
Result<PrimSchemas> readPrimSchemas(const interfaces::Query& paths, const interfaces::IData& structure)
{
    PrimSchemas selected;
    if (const auto* explicitPaths = interfaces::details::QueryAccess::pathList(paths))
    {
        selected.prims = *explicitPaths;
    }
    else
    {
        ++rowTypeCounts().listings;
        auto listed = structure.read(paths, "usd-path");
        if (!listed)
        {
            if (interfaces::details::isAbsent(listed.getError()))
            {
                return selected; // the filters select no prim
            }
            return interfaces::Unexpected(std::move(listed.getError()));
        }
        auto* listedPaths = std::get_if<Values::StringList>(&listed.getValue().getStorage());
        if (!listedPaths)
        {
            return unexpectedRows("usd-path");
        }
        selected.prims = std::move(*listedPaths);
    }
    if (selected.prims.empty())
    {
        return selected;
    }
    auto types = readPerPrim<Values::StringList>(structure, paths, selected.prims, "usd-prim-type");
    if (!types)
    {
        return interfaces::Unexpected(std::move(types.getError()));
    }
    auto applied = readPerPrim<Values::NestedStringList>(structure, paths, selected.prims, "usd-schemas");
    if (!applied)
    {
        return interfaces::Unexpected(std::move(applied.getError()));
    }
    if (types.getValue().size() != selected.prims.size() || applied.getValue().size() != selected.prims.size())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInternalError,
                                "The selected prims' types and schemas do not have one row per prim",
                                {} });
    }
    selected.types = std::move(types.getValue());
    selected.applied = std::move(applied.getValue());
    return selected;
}

/** @brief Resolves declarations once per distinct prim type and set of applied schemas, one per prim of @p types. */
std::vector<std::optional<interfaces::SchemaAttribute>> declarationsFor(const Values::StringList& types,
                                                                        const Values::NestedStringList& applied,
                                                                        std::string_view attribute,
                                                                        const interfaces::IPrim& schemas)
{
    std::vector<std::optional<interfaces::SchemaAttribute>> declarations;
    // Prims of one type and schemas share their declaration, as finding it builds the schemas' prim definition.
    std::map<std::pair<std::string, std::vector<std::string>>, std::optional<interfaces::SchemaAttribute>> byDefinition;
    declarations.reserve(types.size());
    for (size_t i = 0; i < types.size(); ++i)
    {
        auto key = std::make_pair(types[i], applied[i]);
        auto definition = byDefinition.find(key);
        if (definition == byDefinition.end())
        {
            auto declaration = findDeclaration(schemas, key.first, key.second, attribute);
            definition = byDefinition.emplace(std::move(key), std::move(declaration)).first;
        }
        declarations.push_back(definition->second);
    }
    return declarations;
}

std::optional<Declarations> findDeclarations(const interfaces::Query& paths,
                                             std::string_view attribute,
                                             const interfaces::IData& structure,
                                             const interfaces::IPrim& schemas)
{
    auto selected = readPrimSchemas(paths, structure);
    if (!selected || selected.getValue().prims.empty())
    {
        return std::nullopt;
    }
    auto declarations = declarationsFor(selected.getValue().types, selected.getValue().applied, attribute, schemas);
    return Declarations{ std::move(selected.getValue().prims), std::move(declarations) };
}

/** @brief Takes the only row of a one-prim read, or nothing for values that are not one row. */
std::optional<Row> takeRow(Values values)
{
    return std::visit(
        [](auto& storage) -> std::optional<Row>
        {
            using Storage = std::decay_t<decltype(storage)>;
            if constexpr (std::is_same_v<Storage, std::string>)
            {
                return Row(std::move(storage));
            }
            else if constexpr (std::is_same_v<Storage, Array>)
            {
                if (storage.ndim() == 0 || storage.shape()[0] != 1)
                {
                    return std::nullopt;
                }
                return Row(storage.at(0));
            }
            else if constexpr (std::is_same_v<Storage, Values::ArrayList>)
            {
                return std::nullopt;
            }
            else
            {
                if (storage.size() != 1)
                {
                    return std::nullopt;
                }
                return Row(std::move(storage.front()));
            }
        },
        values.getStorage());
}

/**
 * @brief Stacks one row per prim, all of one kind and numeric rows of one shape, into values.
 * @details Numeric values take the element type and device of the row at @p readRow, or else of the first row.
 */
std::optional<Values> stackRows(std::vector<Row> rows, std::optional<size_t> readRow)
{
    const size_t kind = rows.front().index();
    for (const auto& row : rows)
    {
        if (row.index() != kind)
        {
            return std::nullopt;
        }
    }
    if (const auto* first = std::get_if<Array>(&rows.front()))
    {
        const std::vector<int64_t> rowShape = first->shape().shape();
        for (const auto& row : rows)
        {
            if (std::get<Array>(row).shape().shape() != rowShape)
            {
                return std::nullopt;
            }
        }
        std::vector<int64_t> shape = rowShape;
        shape.insert(shape.begin(), static_cast<int64_t>(rows.size()));
        Array stacked =
            std::get<Array>(rows[readRow.value_or(0)]).broadcastTo(isaacsim::common::array::Shape(shape), true);
        for (size_t i = 0; i < rows.size(); ++i)
        {
            stacked.at(static_cast<int64_t>(i)).set(std::get<Array>(rows[i]));
        }
        return Values(std::move(stacked));
    }
    if (std::holds_alternative<std::string>(rows.front()))
    {
        Values::StringList strings;
        strings.reserve(rows.size());
        for (auto& row : rows)
        {
            strings.push_back(std::move(std::get<std::string>(row)));
        }
        return Values(std::move(strings));
    }
    Values::NestedStringList lists;
    lists.reserve(rows.size());
    for (auto& row : rows)
    {
        lists.push_back(std::move(std::get<std::vector<std::string>>(row)));
    }
    return Values(std::move(lists));
}

/**
 * @brief Lays out one prim's numeric fallback as @p layout lays out a stored value of its declared type.
 * @details OpenUSD reads a fallback with the components of its elements flattened, as `(elements)` for a `float[]`
 * and `(0, 0)` for an empty `matrix4d[]`, and half-precision values as 32-bit floats.
 * @return The fallback in the stored value's element type and shape, without the row axis; a single value of a read
 * keeps no axis where the layout gives it none.
 */
Array layOutFallback(const Array& fallback, const std::string& typeName, RowLayout layout)
{
    if (layout == RowLayout::eWorldState)
    {
        return fallback;
    }
    const auto valuesTypeName = toValuesTypeName(typeName);
    const auto stored = interfaces::details::nameValuesType(Values(fallback), valuesTypeName);
    const Array& value = stored ? std::get<Array>(stored->getStorage()) : fallback;
    // World State names no uint64 type, as it stores text ids the same way (ovstage's nameValueType()), so a published
    // one keeps World State's layout.
    if (layout == RowLayout::ePublished && (valuesTypeName == "uint64" || valuesTypeName == "uint64_array"))
    {
        return value;
    }
    return isaacsim::usd::ovstage::toStageLayout(value, valuesTypeName);
}

/**
 * @brief Whether one of a typeless prim's applied API schemas declares an attribute.
 * @details The schema registry defines only concrete types, so each schema is applied to a stand-in Scope, and the
 * attribute counts only when the Scope alone does not declare it. A schema that cannot be applied declares nothing.
 */
bool apiSchemaDeclares(const interfaces::IPrim& schemas,
                       const std::vector<std::string>& appliedSchemas,
                       std::string_view attribute)
{
    const std::string standIn = "Scope";
    const auto declares = [&](const std::vector<std::string>& applied)
    {
        const auto definitions = schemas.getSchemaAttributes(standIn, applied);
        return definitions &&
               std::any_of(definitions.getValue().begin(), definitions.getValue().end(),
                           [&](const interfaces::SchemaAttribute& definition) { return definition.name == attribute; });
    };
    return !declares({}) && std::any_of(appliedSchemas.begin(), appliedSchemas.end(),
                                        [&](const std::string& schema) { return declares({ schema }); });
}

/**
 * @brief Whether numbers hold one value of a type per prim, or a whole number of its values per prim for an array type.
 * @param[in] numbers Numbers with one row per prim; a scalar is one prim's row.
 * @param[in] typeName The type, in OV Sim Data API spelling, such as `color3f_array`.
 */
bool holdsComponents(const isaacsim::common::array::Array& numbers, std::string_view typeName)
{
    constexpr std::string_view arraySuffix = "_array";
    const bool array =
        typeName.size() > arraySuffix.size() && typeName.substr(typeName.size() - arraySuffix.size()) == arraySuffix;
    const auto components = isaacsim::usd::ovstage::valueComponents(
        array ? typeName.substr(0, typeName.size() - arraySuffix.size()) : typeName);
    if (!components || *components <= 0)
    {
        return false;
    }
    const int64_t rows = numbers.ndim() ? numbers.shape()[0] : 1;
    if (rows <= 0)
    {
        return true;
    }
    const int64_t perPrim = numbers.size() / rows;
    return array ? perPrim % *components == 0 : perPrim == *components;
}


/** @brief A declaration of each prim: none for a prim that declares nothing, and no value for one not resolved. */
using Declared = std::vector<std::optional<std::optional<interfaces::SchemaAttribute>>>;

/** @brief Resolves each prim's declaration of @p attribute, as declarationsFor() does, telling unresolved ones apart.
 */
Declared resolveDeclarations(const PrimSchemas& selected, std::string_view attribute, const interfaces::IPrim& schemas)
{
    Declared declared;
    std::map<std::pair<std::string, std::vector<std::string>>, std::optional<std::optional<interfaces::SchemaAttribute>>>
        byDefinition;
    for (size_t i = 0; i < selected.prims.size(); ++i)
    {
        auto key = std::make_pair(selected.types[i], selected.applied[i]);
        auto found = byDefinition.find(key);
        if (found == byDefinition.end())
        {
            bool unresolved = false;
            auto declaration = findDeclaration(schemas, key.first, key.second, attribute, &unresolved);
            found = byDefinition
                        .emplace(std::move(key), unresolved ? std::nullopt :
                                                              std::optional<std::optional<interfaces::SchemaAttribute>>(
                                                                  std::move(declaration)))
                        .first;
        }
        declared.push_back(found->second);
    }
    return declared;
}

/** @brief The type of the rows of a read, or of one row, as their metadata tell it. */
struct RowType
{
    enum class Kind
    {
        eNumbers,
        eText,
        eTextArrays,
        eOther,
    };
    Kind kind = Kind::eOther;
    isaacsim::common::array::Dtype dtype = isaacsim::common::array::Dtype::UInt8();
    std::vector<int64_t> shape; //!< One row's shape, without the row axis.
    std::optional<std::string> typeName;
    bool cell = false; //!< Whether it is one row of a table, without the row axis.
};

/** @brief The type of the rows of values with one row per prim. */
RowType rowTypeOf(const Values& values)
{
    RowType type;
    type.typeName = values.getTypeName();
    const auto& storage = values.getStorage();
    if (const auto* numbers = std::get_if<Array>(&storage))
    {
        type.kind = RowType::Kind::eNumbers;
        type.dtype = numbers->dtype();
        const auto shape = numbers->shape().shape();
        if (!shape.empty())
        {
            type.shape.assign(shape.begin() + 1, shape.end());
        }
    }
    else if (std::holds_alternative<std::string>(storage) || std::holds_alternative<Values::StringList>(storage))
    {
        type.kind = RowType::Kind::eText;
    }
    else if (std::holds_alternative<Values::NestedStringList>(storage))
    {
        type.kind = RowType::Kind::eTextArrays;
    }
    return type;
}

/** @brief The type of one numeric row, without the row axis, of a column with a type name or none. */
RowType rowTypeOf(const Array& row, const std::optional<std::string>& typeName)
{
    RowType type;
    type.kind = RowType::Kind::eNumbers;
    type.dtype = row.dtype();
    type.shape = row.shape().shape();
    type.typeName = typeName;
    type.cell = true;
    return type;
}

/** @brief A type name's parts: its element type, whether it is an array, its components, and whether it is text. */
struct TypeParts
{
    std::string_view base;
    bool array = false;
    bool text = false;
    std::optional<isaacsim::common::array::Dtype::Kind> element;
    std::optional<int64_t> components;
};

TypeParts partsOf(std::string_view typeName)
{
    constexpr std::string_view arraySuffix = "_array";
    TypeParts parts;
    parts.array =
        typeName.size() > arraySuffix.size() && typeName.substr(typeName.size() - arraySuffix.size()) == arraySuffix;
    parts.base = parts.array ? typeName.substr(0, typeName.size() - arraySuffix.size()) : typeName;
    parts.text =
        parts.base == "token" || parts.base == "string" || parts.base == "asset" || parts.base == "pathExpression";
    if (!parts.text)
    {
        parts.element = interfaces::details::valuesElementKind(parts.base);
        parts.components = isaacsim::usd::ovstage::valueComponents(parts.base);
    }
    return parts;
}

/**
 * @brief Whether rows of a type hold a declared type: the same text type, or the same element type, array-ness and
 * component count, as far as the rows' metadata tell. Unnamed text holds no text type, as it may be any of them; a
 * populated USD `string` or `string[]` read as unnamed `uint64` dictionary identifiers holds `string` or
 * `string_array`, laid out as `uint64` or `uint64_array`, and no other text type.
 * @param[in] layout Layout of unnamed numeric rows.
 */
bool holdsDeclared(const RowType& row, const std::string& declared, RowLayout layout)
{
    const auto want = partsOf(declared);
    if (want.text)
    {
        if (row.kind == RowType::Kind::eNumbers)
        {
            return !row.typeName && row.dtype == isaacsim::common::array::Dtype::UInt64() && want.base == "string" &&
                   holdsDeclared(row, want.array ? "uint64_array" : "uint64", layout);
        }
        return row.kind == (want.array ? RowType::Kind::eTextArrays : RowType::Kind::eText) && row.typeName &&
               *row.typeName == declared;
    }
    if (row.kind != RowType::Kind::eNumbers || !want.element || !want.components || row.dtype.kind() != *want.element)
    {
        return false;
    }
    // A table of World State holds a scalar as one axis of its components, as `(1)` for a `uint64`, and lays out an
    // array of one value alike.
    const auto& shape = row.shape;
    if (row.cell && layout == RowLayout::ePublished && !want.array && shape.size() == 1 &&
        shape.front() == *want.components)
    {
        return true;
    }
    if (row.typeName)
    {
        const auto have = partsOf(*row.typeName);
        return have.array == want.array && have.components == want.components;
    }
    int64_t count = 1;
    for (const auto extent : shape)
    {
        count *= extent;
    }
    if (layout == RowLayout::eStage)
    {
        // A value keeps its components on one axis, and an array its elements on one more.
        return want.array ? shape.size() == 2 && shape.back() == *want.components :
                            shape.size() == 1 && shape.front() == *want.components;
    }
    // World State's layout drops a single component's axis and keeps a matrix's two, so array-ness shows only where the
    // rank tells it.
    return want.array ? !shape.empty() && (*want.components == 1 ? shape.size() == 1 : shape.size() >= 2) :
                        count == *want.components && (*want.components == 1 ? shape.empty() : !shape.empty());
}

/** @brief Whether rows of a type pass the gate for the types registered schemas declare an attribute with. */
bool passesGate(const RowType& rows, const std::vector<std::string>& declared, RowLayout layout)
{
    if (declared.empty())
    {
        return true;
    }
    // Unnamed text of one kind, scalar or array, may be any text type of that kind.
    const auto ofRowKind = [&](const std::string& type)
    {
        const auto parts = partsOf(type);
        return parts.text && parts.array == (rows.kind == RowType::Kind::eTextArrays);
    };
    if (!rows.typeName && (rows.kind == RowType::Kind::eText || rows.kind == RowType::Kind::eTextArrays) &&
        std::all_of(declared.begin(), declared.end(), ofRowKind))
    {
        return true;
    }
    return std::all_of(
        declared.begin(), declared.end(), [&](const std::string& type) { return holdsDeclared(rows, type, layout); });
}

/** @brief The refusal of a read whose rows are not of one type, or whose prims' types cannot be established. */
interfaces::Unexpected refuseRowTypes(std::string_view attribute, bool unresolved = false)
{
    return interfaces::Unexpected(interfaces::Status{
        interfaces::StatusCode::eInvalidArgument,
        "The selected prims' '" + std::string(attribute) +
            (unresolved ? "' reads cannot establish each row's type" : "' values have different types") +
            "; read them apart",
        { { "attribute", std::string(attribute) },
          { std::string(interfaces::details::g_kIncompatibleRowsDetail), true } } });
}

/** @brief The refusal of a filter read whose prims changed between its reads. */
interfaces::Unexpected refuseChangedSelection(std::string_view attribute)
{
    return interfaces::Unexpected(
        interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                            "The prims that the read of '" + std::string(attribute) + "' selects changed during it",
                            { { "attribute", std::string(attribute) } } });
}

/** @brief Whether two arrays have the same dtype, shape and bytes. */
bool sameArray(const Array& left, const Array& right)
{
    if (!(left.dtype() == right.dtype()) || left.shape().shape() != right.shape().shape())
    {
        return false;
    }
    const auto cpu = isaacsim::common::array::Device::Cpu();
    const auto a = left.toDevice(cpu).contiguous();
    const auto b = right.toDevice(cpu).contiguous();
    return a.nbytes() == b.nbytes() && std::memcmp(a.data(), b.data(), a.nbytes()) == 0;
}

/** @brief Whether two reads of the same prims give the same rows: the same type and the same values. */
bool sameRows(const Values& left, const Values& right)
{
    if (left.getTypeName() != right.getTypeName() || left.getStorage().index() != right.getStorage().index())
    {
        return false;
    }
    if (const auto* numbers = std::get_if<Array>(&left.getStorage()))
    {
        return sameArray(*numbers, std::get<Array>(right.getStorage()));
    }
    if (const auto* text = std::get_if<Values::StringList>(&left.getStorage()))
    {
        return *text == std::get<Values::StringList>(right.getStorage());
    }
    if (const auto* lists = std::get_if<Values::NestedStringList>(&left.getStorage()))
    {
        return *lists == std::get<Values::NestedStringList>(right.getStorage());
    }
    if (const auto* one = std::get_if<std::string>(&left.getStorage()))
    {
        return *one == std::get<std::string>(right.getStorage());
    }
    if (const auto* arrays = std::get_if<Values::ArrayList>(&left.getStorage()))
    {
        const auto& others = std::get<Values::ArrayList>(right.getStorage());
        return arrays->size() == others.size() &&
               std::equal(arrays->begin(), arrays->end(), others.begin(),
                          [](const Array& a, const Array& b) { return sameArray(a, b); });
    }
    return false;
}
} // namespace

Result<SchemaDeclarations> findSchemaDeclarations(const interfaces::Query& paths,
                                                  std::string_view attribute,
                                                  const interfaces::IData& structure,
                                                  const interfaces::IPrim& schemas)
{
    auto selected = readPrimSchemas(paths, structure);
    if (!selected)
    {
        return interfaces::Unexpected(std::move(selected.getError()));
    }
    const auto declarations = declarationsFor(selected.getValue().types, selected.getValue().applied, attribute, schemas);
    SchemaDeclarations result;
    result.declared.reserve(declarations.size());
    for (size_t i = 0; i < declarations.size(); ++i)
    {
        // A typeless prim has no definition to give a fallback, but its applied API schemas still declare attributes.
        const auto& selection = selected.getValue();
        result.declared.push_back(
            declarations[i].has_value() ||
            (selection.types[i].empty() && apiSchemaDeclares(schemas, selection.applied[i], attribute)));
    }
    result.prims = std::move(selected.getValue().prims);
    result.appliedSchemas = std::move(selected.getValue().applied);
    return result;
}

Result<Values> readSchemaFallbacks(Result<Values> failed,
                                   const interfaces::Query& paths,
                                   std::string_view attribute,
                                   const interfaces::IData& structure,
                                   const interfaces::IPrim& schemas,
                                   const std::function<Result<Values>(const interfaces::Query&)>& readPrim,
                                   RowLayout layout)
{
    if (failed || !interfaces::details::isAbsent(failed.getError()) || isStructural(attribute))
    {
        return failed;
    }
    // A missing prim keeps the read failed, as does an attribute that no schema of these prims declares, without
    // reading each prim.
    const auto found = findDeclarations(paths, attribute, structure, schemas);
    if (!found || std::none_of(found->declarations.begin(), found->declarations.end(),
                               [](const auto& declaration) { return declaration && declaration->fallback; }))
    {
        return failed;
    }
    const auto& prims = found->prims;
    // A read of one listed path is the read readPrim would make, so when it tells that the prim lacks only the value,
    // that prim is not read again. A filter may reach other providers than a path does, so its prim is still read.
    const auto* listed = interfaces::details::QueryAccess::pathList(paths);
    const bool loneAbsent =
        listed && listed->size() == 1 &&
        interfaces::details::getAbsence(failed.getError()) == interfaces::details::Absence::eAttribute;

    std::vector<Row> rows;
    rows.reserve(prims.size());
    std::optional<size_t> firstRead;
    std::optional<std::string> typeName;
    bool typeNameAgrees = true;
    const auto agreeOn = [&](const std::optional<std::string>& name)
    {
        if (!name)
        {
            return;
        }
        if (typeName && *typeName != *name)
        {
            typeNameAgrees = false;
        }
        typeName = name;
    };
    for (size_t i = 0; i < prims.size(); ++i)
    {
        auto value = loneAbsent ? Result<Values>(interfaces::Unexpected(failed.getError())) :
                                  readPrim(interfaces::Query(prims[i]));
        if (value)
        {
            agreeOn(value.getValue().getTypeName());
            auto row = takeRow(std::move(value.getValue()));
            if (!row)
            {
                return failed;
            }
            firstRead = firstRead.value_or(rows.size());
            rows.push_back(std::move(*row));
            continue;
        }
        const auto& declaration = found->declarations[i];
        if (!interfaces::details::isAbsent(value.getError()) || !declaration || !declaration->fallback)
        {
            return failed;
        }
        agreeOn(toValuesTypeName(declaration->typeName));
        Row row = std::visit([](const auto& fallback) { return Row(fallback); }, *declaration->fallback);
        if (auto* number = std::get_if<Array>(&row))
        {
            row = layOutFallback(*number, declaration->typeName, layout);
        }
        rows.push_back(std::move(row));
    }
    // Rows of single-prim reads and fallbacks each have their prim's own type, so rows of different types are
    // refused rather than converted to one: numbers of another element type or rank, numbers beside text, or text of
    // other type names.
    rowTypeCounts().stacks += rows.size();
    const auto differs = [&](const Row& row)
    {
        const auto* number = std::get_if<Array>(&row);
        const auto* first = std::get_if<Array>(&rows.front());
        return row.index() != rows.front().index() ||
               (number && (!(number->dtype() == first->dtype()) || number->ndim() != first->ndim()));
    };
    if (std::any_of(rows.begin(), rows.end(), differs) ||
        (!typeNameAgrees && !std::holds_alternative<Array>(rows.front())))
    {
        ++rowTypeCounts().stackRefusals;
        return refuseRowTypes(attribute);
    }
    auto stacked = stackRows(std::move(rows), firstRead);
    if (!stacked)
    {
        return failed;
    }
    if (typeNameAgrees)
    {
        stacked->setTypeName(std::move(typeName));
    }
    return std::move(*stacked);
}

RowTypeCounts& rowTypeCounts()
{
    static RowTypeCounts s_counts;
    return s_counts;
}

Result<Values> checkRowTypes(Result<Values> read,
                             const interfaces::Query& paths,
                             std::string_view attribute,
                             const interfaces::IData& structure,
                             const interfaces::IPrim& schemas,
                             const RawRead& readRaw,
                             RowLayout layout)
{
    if (!read || isStructural(attribute) || read.getValue().getBatchSize() < 2)
    {
        return read;
    }
    auto& counts = rowTypeCounts();
    ++counts.gates;
    const auto rows = rowTypeOf(read.getValue());
    if (passesGate(rows, usd::openusd::getDeclaredAttributeTypes(std::string(attribute)), layout))
    {
        return read;
    }
    ++counts.trips;
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SchemaFallbacks.checkRowTypes");
    // The prims of each row: a path list's own, or a filter's, listed at the read's state and read again by that list,
    // which must give the same rows; equal counts alone do not tell that the prims are the same.
    std::vector<std::string> prims;
    if (const auto* listed = interfaces::details::QueryAccess::pathList(paths))
    {
        prims = *listed;
    }
    else
    {
        ++counts.listings;
        auto listing = structure.read(paths, "usd-path");
        if (!listing)
        {
            return interfaces::Unexpected(std::move(listing.getError()));
        }
        auto* found = std::get_if<Values::StringList>(&listing.getValue().getStorage());
        if (!found)
        {
            return unexpectedRows("usd-path");
        }
        prims = std::move(*found);
        auto again = readRaw(interfaces::Query(prims));
        if (!again)
        {
            return interfaces::Unexpected(std::move(again.getError()));
        }
        if (!sameRows(again.getValue(), read.getValue()))
        {
            return refuseChangedSelection(attribute);
        }
    }
    if (prims.size() != read.getValue().getBatchSize())
    {
        return refuseChangedSelection(attribute);
    }
    auto selected = readPrimSchemas(interfaces::Query(prims), structure);
    if (!selected)
    {
        return interfaces::Unexpected(std::move(selected.getError()));
    }
    // The rows share one type, so each prim whose schemas declare the attribute must declare a type they hold.
    for (const auto& declaration : resolveDeclarations(selected.getValue(), attribute, schemas))
    {
        if (!declaration)
        {
            return refuseRowTypes(attribute, /*unresolved=*/true);
        }
        if (*declaration && !holdsDeclared(rows, toValuesTypeName((*declaration)->typeName), layout))
        {
            return refuseRowTypes(attribute);
        }
    }
    return read;
}

bool passesRowTypeGate(const interfaces::AttributeColumn& column, RowLayout layout)
{
    if (isStructural(column.attribute) || column.rows.size() < 2)
    {
        return true;
    }
    const auto declared = usd::openusd::getDeclaredAttributeTypes(column.attribute);
    ++rowTypeCounts().gates;
    if (declared.empty())
    {
        return true;
    }
    const bool passes = std::all_of(column.rows.begin(), column.rows.end(),
                                    [&](const auto& row)
                                    { return !row || passesGate(rowTypeOf(*row, column.typeName), declared, layout); });
    if (!passes)
    {
        ++rowTypeCounts().trips;
    }
    return passes;
}

Result<void> checkTableRowTypes(const interfaces::AttributeTable& table,
                                const interfaces::IData& structure,
                                const interfaces::IPrim& schemas)
{
    std::optional<PrimSchemas> selected;
    for (const auto& column : table.columns)
    {
        if (column.rows.size() != table.paths.size() || passesRowTypeGate(column, RowLayout::ePublished))
        {
            continue;
        }
        // The column tripped the gate: its prims' structure, declarations and cells.
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "SchemaFallbacks.checkTableRowTypes");
        if (!selected)
        {
            auto read = readPrimSchemas(interfaces::Query(table.paths), structure);
            if (!read)
            {
                return interfaces::Unexpected(std::move(read.getError()));
            }
            selected.emplace(std::move(read.getValue()));
        }
        // Each row against its own prim's declaration; an empty row takes its fallback converted toward the first
        // present row, as fillSchemaFallbacks() fills it.
        const auto reference =
            std::find_if(column.rows.begin(), column.rows.end(), [](const auto& row) { return row.has_value(); });
        const auto declared = resolveDeclarations(*selected, column.attribute, schemas);
        for (size_t i = 0; i < column.rows.size(); ++i)
        {
            const auto& declaration = declared[i];
            if (!declaration)
            {
                return refuseRowTypes(column.attribute, /*unresolved=*/true);
            }
            if (!*declaration)
            {
                continue;
            }
            const auto type = toValuesTypeName((*declaration)->typeName);
            const bool holds =
                column.rows[i] ?
                    holdsDeclared(rowTypeOf(*column.rows[i], column.typeName), type, RowLayout::ePublished) :
                    !(*declaration)->fallback || reference == column.rows.end() ||
                        holdsDeclared(rowTypeOf(**reference, column.typeName), type, RowLayout::ePublished);
            if (!holds)
            {
                return refuseRowTypes(column.attribute);
            }
        }
    }
    return {};
}

bool fallbacksHaveColumnType(const interfaces::AttributeColumn& column,
                             const interfaces::Query& paths,
                             const interfaces::IData& structure,
                             const interfaces::IPrim& schemas)
{
    if (!column.typeName || std::all_of(column.rows.begin(), column.rows.end(), [](const auto& row) { return row; }))
    {
        return true;
    }
    const auto selected = readPrimSchemas(paths, structure);
    if (!selected || selected.getValue().prims.size() != column.rows.size())
    {
        return false;
    }
    const auto declarations =
        declarationsFor(selected.getValue().types, selected.getValue().applied, column.attribute, schemas);
    for (size_t i = 0; i < column.rows.size(); ++i)
    {
        const auto& declaration = declarations[i];
        if (!column.rows[i] && declaration && declaration->fallback &&
            toValuesTypeName(declaration->typeName) != *column.typeName)
        {
            return false;
        }
    }
    return true;
}

std::string toValuesTypeName(std::string typeName)
{
    constexpr std::string_view arraySuffix = "[]";
    if (typeName.size() > arraySuffix.size() &&
        std::string_view(typeName).substr(typeName.size() - arraySuffix.size()) == arraySuffix)
    {
        typeName.replace(typeName.size() - arraySuffix.size(), arraySuffix.size(), "_array");
    }
    return typeName;
}

std::optional<std::vector<bool>> findFallbackDeclarations(const interfaces::Query& paths,
                                                          const std::vector<std::string>& prims,
                                                          const std::vector<std::string>& attributes,
                                                          const interfaces::IData& structure,
                                                          const interfaces::IPrim& schemas)
{
    const auto selected = readPrimSchemas(paths, structure);
    if (!selected || selected.getValue().prims != prims)
    {
        return std::nullopt;
    }
    return findFallbackDeclarations(selected.getValue().types, selected.getValue().applied, attributes, schemas);
}

std::optional<std::vector<bool>> findFallbackDeclarations(const std::vector<std::string>& types,
                                                          const std::vector<std::vector<std::string>>& applied,
                                                          const std::vector<std::string>& attributes,
                                                          const interfaces::IPrim& schemas)
{
    if (types.size() != applied.size())
    {
        return std::nullopt;
    }
    std::vector<bool> declared;
    declared.reserve(attributes.size());
    for (const auto& attribute : attributes)
    {
        const auto declarations = declarationsFor(types, applied, attribute, schemas);
        declared.push_back(std::any_of(declarations.begin(), declarations.end(),
                                       [](const auto& declaration) { return declaration && declaration->fallback; }));
    }
    return declared;
}

Result<interfaces::AttributeTable> fillSchemaFallbacks(Result<interfaces::AttributeTable> table,
                                                       const interfaces::Query& paths,
                                                       const interfaces::IData& structure,
                                                       const interfaces::IPrim& schemas,
                                                       RowLayout layout,
                                                       TableChecks checks,
                                                       FilledTypes filledTypes)
{
    if (!table)
    {
        return table;
    }
    const bool strict = checks == TableChecks::eSelection;
    // A table can keep a missing prim's row, as World State does, so the prims are read to tell it apart.
    std::optional<PrimSchemas> selected;
    const auto select = [&]() -> Result<void>
    {
        auto read = readPrimSchemas(paths, structure);
        if (!read)
        {
            auto& failure = read.getError();
            if (interfaces::details::getAbsence(failure) != interfaces::details::Absence::ePrim)
            {
                return interfaces::Unexpected(std::move(failure));
            }
            const auto path = failure.details.find(std::string(interfaces::details::g_kAbsentPathDetail));
            const auto* named = path != failure.details.end() ? std::get_if<std::string>(&path->second) : nullptr;
            if (!named)
            {
                return interfaces::Unexpected(std::move(failure));
            }
            return interfaces::Unexpected(interfaces::details::makeAbsent(
                *named, interfaces::details::Absence::ePrim, "No prim at path '" + *named + "'"));
        }
        selected.emplace(std::move(read.getValue()));
        return {};
    };
    for (auto& column : table.getValue().columns)
    {
        if (isStructural(column.attribute) ||
            std::all_of(column.rows.begin(), column.rows.end(), [](const auto& row) { return row.has_value(); }))
        {
            continue;
        }
        if (!selected)
        {
            if (auto read = select(); !read)
            {
                if (strict)
                {
                    return interfaces::Unexpected(std::move(read.getError()));
                }
                return table;
            }
            if (selected->prims != table.getValue().paths)
            {
                return table;
            }
        }
        if (column.rows.size() != selected->prims.size())
        {
            return table;
        }
        const auto declarations = declarationsFor(selected->types, selected->applied, column.attribute, schemas);
        const auto authored =
            std::find_if(column.rows.begin(), column.rows.end(), [](const auto& row) { return row.has_value(); });
        // toStageLayout() lays out the stored rows of a published column only by the column's type name, so those of a
        // column without one, as of prims that store different types, keep World State's layout, as OpenUSD reads a
        // fallback, which then takes the authored row's element type.
        const RowLayout rowLayout = layout == RowLayout::ePublished && !column.typeName && authored != column.rows.end() ?
                                        RowLayout::eWorldState :
                                        layout;
        for (size_t i = 0; i < column.rows.size(); ++i)
        {
            const auto& declaration = declarations[i];
            if (column.rows[i] || !declaration || !declaration->fallback)
            {
                continue;
            }
            const auto* fallback = std::get_if<Array>(&*declaration->fallback);
            if (!fallback && !strict)
            {
                continue;
            }
            if (!fallback)
            {
                // A table holds numbers only, so a text fallback is refused as an authored text value is.
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                        "Array reads do not support text attribute '" + column.attribute + "'",
                                        { { "attribute", column.attribute } } });
            }
            // Numeric table rows have no path dimension. Keep the type/device of an authored row, unless the rows of
            // an unnamed column keep their own types.
            Array value = layOutFallback(*fallback, declaration->typeName, rowLayout);
            if (authored != column.rows.end() && (column.typeName || filledTypes == FilledTypes::eAuthored))
            {
                const auto& reference = **authored;
                if (value.ndim() == 0 && reference.size() == 1)
                {
                    value = value.reshape(reference.shape());
                }
                value = value.toDtype(reference.dtype()).toDevice(reference.device());
            }
            else if (value.ndim() == 0 && layout != RowLayout::eWorldState)
            {
                // A stage's table row holds a single value as one element, as toStageLayout() lays out a row.
                value = value.reshape(isaacsim::common::array::Shape({ 1 }));
            }
            column.rows[i] = std::move(value);
        }
    }
    // Without a row to fill, such as for no attribute or only structural ones, a missing prim is found by reading.
    const bool unfilled = std::any_of(
        table.getValue().columns.begin(), table.getValue().columns.end(),
        [](const auto& column)
        { return std::any_of(column.rows.begin(), column.rows.end(), [](const auto& row) { return !row; }); });
    if (strict && !selected && interfaces::details::QueryAccess::pathList(paths) &&
        (table.getValue().columns.empty() || unfilled))
    {
        if (auto read = select(); !read)
        {
            return interfaces::Unexpected(std::move(read.getError()));
        }
    }
    return table;
}

Result<std::vector<std::string>> createSchemaAttributes(const interfaces::Query& paths,
                                                        std::string_view attribute,
                                                        const interfaces::IData& structure,
                                                        const interfaces::IPrim& schemas,
                                                        const std::function<Result<Values>(const interfaces::Query&)>& readPrim,
                                                        interfaces::IPrim& target)
{
    std::vector<std::string> created;
    if (isStructural(attribute))
    {
        return created;
    }
    const auto found = findDeclarations(paths, attribute, structure, schemas);
    if (!found)
    {
        return created;
    }
    // Create on every prim that lacks the attribute, or on none: a prim whose schemas do not declare it, or whose read
    // fails otherwise, keeps the write failing as it did.
    std::set<std::string> visited;
    std::vector<std::pair<std::string, std::string>> lacking;
    for (size_t i = 0; i < found->prims.size(); ++i)
    {
        const auto& prim = found->prims[i];
        if (!visited.insert(prim).second)
        {
            continue;
        }
        auto value = readPrim(interfaces::Query(prim));
        if (value)
        {
            continue;
        }
        const auto& declaration = found->declarations[i];
        if (!interfaces::details::isAbsent(value.getError()) || !declaration)
        {
            return created;
        }
        lacking.emplace_back(prim, declaration->typeName);
    }
    for (const auto& [prim, typeName] : lacking)
    {
        auto made = target.createPrimAttribute(interfaces::Query(prim), attribute, typeName);
        if (!made)
        {
            removeSchemaAttributes(created, attribute, target);
            return interfaces::Unexpected(std::move(made.getError()));
        }
        created.push_back(prim);
    }
    return created;
}

std::optional<std::string> declaredTypeName(const interfaces::Query& paths,
                                            std::string_view attribute,
                                            const interfaces::IData& structure,
                                            const interfaces::IPrim& schemas)
{
    if (isStructural(attribute))
    {
        return std::nullopt;
    }
    const auto found = findDeclarations(paths, attribute, structure, schemas);
    if (!found || found->declarations.empty())
    {
        return std::nullopt;
    }
    std::optional<std::string> typeName;
    for (const auto& declaration : found->declarations)
    {
        if (!declaration || (typeName && *typeName != toValuesTypeName(declaration->typeName)))
        {
            return std::nullopt;
        }
        typeName = toValuesTypeName(declaration->typeName);
    }
    return typeName;
}

std::optional<Values> CreationTypes::name(const interfaces::Query& paths,
                                          std::string_view attribute,
                                          const Values& values,
                                          const interfaces::IData& structure,
                                          const interfaces::IPrim& schemas,
                                          uint64_t generation)
{
    if (values.getTypeName())
    {
        return std::nullopt;
    }
    const auto& storage = values.getStorage();
    const auto* numeric = std::get_if<isaacsim::common::array::Array>(&storage);
    if (!numeric && std::holds_alternative<Values::ArrayList>(storage))
    {
        return std::nullopt;
    }
    // Text, or one number per row, which a run stores as a string or a scalar where a schema may declare a token or an
    // array of one number.
    const bool oneNumberEach = !numeric || numeric->size() == values.getBatchSize();
    auto selected = interfaces::details::QueryAccess::requirePathList(paths);
    if (!selected)
    {
        return std::nullopt;
    }
    const auto prims = static_cast<int64_t>(selected.getValue().size());
    auto key = std::make_pair(std::string(attribute), std::move(selected.getValue()));
    std::optional<std::optional<std::string>> cached;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (generation != m_generation)
        {
            m_declared.clear();
            m_generation = generation;
        }
        if (const auto found = m_declared.find(key); found != m_declared.end())
        {
            cached = found->second;
        }
    }
    // Found outside the lock, which a missing declaration's structural reads would hold for long; two writers that
    // miss the same key find the same declaration.
    const auto declared = cached ? *cached : declaredTypeName(paths, attribute, structure, schemas);
    if (!cached)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (generation == m_generation)
        {
            // Bounded, as each distinct selection of prims is a key.
            constexpr size_t kMaximumEntries = 1024;
            if (m_declared.size() >= kMaximumEntries)
            {
                m_declared.clear();
            }
            m_declared.emplace(std::move(key), declared);
        }
    }
    if (!declared)
    {
        return std::nullopt;
    }
    if (oneNumberEach)
    {
        return interfaces::details::nameValuesType(values, *declared);
    }
    // Several numbers per row are named only with one row per prim, so that a row is never broadcast to other prims,
    // and only in a shape the type keeps, as a stage-free client names them.
    const int64_t rows = numeric->ndim() ? numeric->shape()[0] : 1;
    if (rows != prims || !holdsComponents(*numeric, *declared))
    {
        return std::nullopt;
    }
    return interfaces::details::nameValuesTypeKeepingShape(values, *declared);
}

void removeSchemaAttributes(const std::vector<std::string>& prims, std::string_view attribute, interfaces::IPrim& target)
{
    // Prim by prim, so that a removal that fails, as another owner of the stage changed it, does not keep the others
    // from running.
    for (const auto& prim : prims)
    {
        static_cast<void>(target.removePrimAttribute(interfaces::Query(prim), attribute));
    }
}

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
