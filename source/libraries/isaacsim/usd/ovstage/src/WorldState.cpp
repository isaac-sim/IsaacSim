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

#include "details/ChangeSpans.hpp"
#include "details/CudaReadiness.hpp"
#include "details/NameTable.hpp"
#include "details/StageInputSeal.hpp"
#include "details/UsdHelpers.hpp"
#include "details/ValueTypes.hpp"
#include "details/WorldStateNative.hpp"
#include "details/WorldStateRows.hpp"
#include "details/WriteLedger.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/ovstage/AppliedSchemas.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/common/ovstage/TransformJournalWriter.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovx/string_types.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

namespace interfaces = isaacsim::common::interfaces;

namespace
{

/** @brief Stored names of the transform attributes a transform journal follows. */
constexpr std::string_view g_kStoredLocalMatrix = "omni:fabric:localMatrix";
constexpr std::string_view g_kStoredResetXformStack = "omni:fabric:resetXformStack";

/** @brief One row of a native read, borrowed from a retained read group. */
struct ReadRow
{
    std::string path;
    DLTensor tensor;
    ovstage_attribute_semantic_t semantic;
    bool array;
    uint64_t ordinal;
    // Element type of the row's group, with the components of one element as lanes.
    DLDataType element;
    // Native id of the row's prim.
    ovx_primpath_t prim = OVX_INVALID_PRIMPATH;
    // True for dictionary ids of a declared string, which read as `string` text.
    bool stringIds = false;
};

/**
 * @brief Name the declared type every row shares.
 * @param[in] rows Rows in output order.
 * @param[in] textArrays For each row, true when its byte string holds a string array.
 * @return The type name, or no value when the rows differ or native storage cannot tell their type.
 */
std::optional<std::string> sharedTypeName(const std::vector<const ReadRow*>& rows, const std::vector<bool>& textArrays)
{
    std::optional<std::string> name;
    std::optional<details::ValueType> previous;
    for (size_t index = 0; index < rows.size(); ++index)
    {
        const auto* row = rows[index];
        const details::ValueType type{ row->element, row->semantic,
                                       row->semantic == OVSTAGE_SEMANTIC_STRING ? textArrays[index] : row->array,
                                       row->stringIds };
        // Rows of one native group share their type; name each distinct type once.
        if (previous && previous->dtype.code == type.dtype.code && previous->dtype.bits == type.dtype.bits &&
            previous->dtype.lanes == type.dtype.lanes && previous->semantic == type.semantic &&
            previous->array == type.array && previous->stringIds == type.stringIds)
        {
            continue;
        }
        const auto current = details::nameValueType(type);
        if (!current || (previous && current != name))
        {
            return std::nullopt;
        }
        name = current;
        previous = type;
    }
    return name;
}

/** @brief Presence generation of a layout whose pair is not known to hold a value. */
constexpr uint64_t g_kUnconfirmedPresence = std::numeric_limits<uint64_t>::max();

/** @brief Native layout of a stored value: element type, semantic, and fixed or array kind. */
struct ValueLayout
{
    DLDataType dtype;
    ovstage_attribute_semantic_t semantic;
    bool array;
    /**
     * @brief The stage's presence generation (details::WriteLedger::presenceGeneration()) as of which the pair held a
     * value, or g_kUnconfirmedPresence if it is not known to hold one, such as a layout from a declared type alone or
     * one a clone carried from its source.
     */
    uint64_t presence = g_kUnconfirmedPresence;
};

/** @brief Orders (path, attribute) keys, and finds them by a pair of string views without copying. */
struct PairLess
{
    // NOLINTNEXTLINE(readability-identifier-naming): The name std::map looks up.
    using is_transparent = void;
    template <typename Left, typename Right>
    bool operator()(const Left& left, const Right& right) const
    {
        const std::string_view leftPath = left.first;
        const std::string_view rightPath = right.first;
        return leftPath < rightPath ||
               (leftPath == rightPath && std::string_view(left.second) < std::string_view(right.second));
    }
};

/** @brief Rows of one write that share a native layout, with their original row indices. */
struct WriteGroup
{
    // The rows of the write in the group, in input order. paths holds their paths only when the group is a proper
    // subset of the write; a group of every row uses the write's own list.
    std::vector<std::string> paths;
    std::vector<uint32_t> indices;
    std::optional<details::NumericWriteLayout> layout;
    std::unique_ptr<details::NumericWriteRows> rows;
    std::unique_ptr<details::TextWriteRows> text;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    bool arrayValue = false;
    // Rows of an extent stored in the pinned layout (details::isPinnedExtent()), written as its six doubles.
    bool pinnedExtent = false;
};

const std::vector<std::string>& toList(const interfaces::Query& paths)
{
    auto valid = interfaces::details::QueryAccess::validateStructure(paths);
    if (!valid)
    {
        throw std::move(valid.getError());
    }
    if (const auto* list = interfaces::details::QueryAccess::pathList(paths))
    {
        return *list;
    }
    throw interfaces::Status{ interfaces::StatusCode::eNotSupported, "Writes require an explicit path list", {} };
}

using details::invalid;

/** @brief Whether an input element type can be stored over an existing one: native storage keeps its type. */
bool sameElementType(DLDataType stored, DLDataType input)
{
    return stored.code == input.code && stored.bits == input.bits;
}

/** @brief Convert a native element type to an array dtype, ignoring lanes; no value for an unsupported type. */
std::optional<common::array::Dtype> toDtype(DLDataType type)
{
    if (type.code == kDLBool)
    {
        return common::array::Dtype::Bool();
    }
    if (type.code != kDLFloat && type.code != kDLInt && type.code != kDLUInt)
    {
        return std::nullopt;
    }
    const char* kind = type.code == kDLFloat ? "float" : (type.code == kDLInt ? "int" : "uint");
    try
    {
        return common::array::Dtype::fromString(kind + std::to_string(type.bits));
    }
    catch (const std::invalid_argument&)
    {
        return std::nullopt;
    }
}

/** @brief Copy values with new storage, keeping their declared type name. */
interfaces::Values withStorage(interfaces::Values::Storage storage, const interfaces::Values& source)
{
    interfaces::Values result(interfaces::Values::StringList{});
    result.getStorage() = std::move(storage);
    result.setTypeName(source.getTypeName());
    return result;
}

/**
 * @brief Find the native storage a write declares, checking that its values can hold that type.
 * @param[in] values Values to write.
 * @param[in] attribute Attribute name, for diagnostics.
 * @return The declared storage, or no value when the values declare no type.
 * @throws isaacsim::common::interfaces::Status For an unknown or unsupported type name, or values of another kind.
 */
std::optional<details::ValueType> declaredType(const interfaces::Values& values, std::string_view attribute)
{
    const auto& name = values.getTypeName();
    if (!name)
    {
        return std::nullopt;
    }
    const std::string where = "for '" + std::string(attribute) + "'";
    if (*name == "opaque" || *name == "opaque_array")
    {
        throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                  "Opaque values have no native storage " + where,
                                  { { "attribute", std::string(attribute) } } };
    }
    auto type = details::findValueType(*name);
    if (!type)
    {
        throw invalid("Unknown value type '" + *name + "' " + where);
    }
    const auto& storage = values.getStorage();
    if (details::isNumeric(type->semantic))
    {
        const auto* input = std::get_if<common::array::Array>(&storage);
        if (!input)
        {
            throw invalid("Values of type '" + *name + "' must be numeric " + where);
        }
        const auto dtype = common::array::toDLPackBorrowed(*input).dtype;
        if (dtype.code != type->dtype.code || dtype.bits != type->dtype.bits)
        {
            throw invalid("Values of type '" + *name + "' have " + input->dtype().toString() + " elements " + where);
        }
    }
    else if (type->array ? !std::holds_alternative<interfaces::Values::NestedStringList>(storage) :
                           !std::holds_alternative<interfaces::Values::StringList>(storage) &&
                               !std::holds_alternative<std::string>(storage))
    {
        throw invalid("Values of type '" + *name + "' must be " + (type->array ? "lists of strings " : "strings ") +
                      where);
    }
    return type;
}

/**
 * @brief Check whether a declared type can be written over a stored one.
 * @details The types match, or share an underlying type as a role and its plain type do; byte strings accept either
 * array kind, as their stored kind follows each value. Path expressions and relationship targets accept the string
 * names reads give them.
 */
bool acceptsDeclared(const details::ValueType& stored, const details::ValueType& declared)
{
    // Reads name path expressions and relationship targets as strings, so those names write them back.
    if (declared.semantic == OVSTAGE_SEMANTIC_STRING && (stored.semantic == OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING ||
                                                         stored.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID))
    {
        return details::nameValueType(stored) == details::nameValueType(declared);
    }
    if (stored.semantic == OVSTAGE_SEMANTIC_STRING || declared.semantic == OVSTAGE_SEMANTIC_STRING)
    {
        return stored.semantic == declared.semantic;
    }
    if (stored.semantic == declared.semantic && stored.array == declared.array &&
        stored.dtype.code == declared.dtype.code && stored.dtype.bits == declared.dtype.bits &&
        stored.dtype.lanes == declared.dtype.lanes)
    {
        return true;
    }
    const auto storedName = details::nameValueType(stored);
    const auto declaredName = details::nameValueType(declared);
    return storedName && declaredName &&
           details::underlyingTypeName(*storedName) == details::underlyingTypeName(*declaredName);
}

/**
 * @brief Map the exception being handled to the status a call returns; rethrow anything that is neither a Status nor
 * a standard exception.
 * @param[in] mutationStarted True when a storing call stored part of its changes before failing.
 * @return The status, with the detail "mutation_started" when @p mutationStarted is true.
 */
interfaces::Status currentFailure(bool mutationStarted = false)
{
    interfaces::Status status;
    try
    {
        throw;
    }
    catch (const interfaces::Status& error)
    {
        status = error;
    }
    catch (const std::invalid_argument& error)
    {
        status = interfaces::Status{ interfaces::StatusCode::eInvalidArgument, error.what(), {} };
    }
    catch (const std::exception& error)
    {
        status = interfaces::Status{ interfaces::StatusCode::eInternalError, error.what(), {} };
    }
    if (mutationStarted)
    {
        status.details.emplace("mutation_started", true);
    }
    return status;
}

/**
 * @brief The failure of a path-list read whose listed prim lacks the value: the prim is absent, or its attribute.
 * @param[in] instance Native stage, to tell which; the caller holds native read access.
 * @param[in] names Name table of the stage of @p instance.
 * @param[in] list The read's listed paths, which validatePaths() accepted.
 * @param[in] query Native query over @p list, in order, or null.
 * @param[in] path The first listed path without the value.
 * @param[in] attribute Attribute read.
 * @param[in] message Diagnostic message.
 * @return The absence failure, StatusCode::eInvalidArgument.
 */
interfaces::Status absentValue(ovstage_instance_t* instance,
                               details::NameTable& names,
                               const std::vector<std::string>& list,
                               const details::NativePathQuery* query,
                               const std::string& path,
                               std::string_view attribute,
                               const std::string& message)
{
    // A lone path is checked through the read's own query rather than a new one, reading `usd-path` as
    // validatePrimAtPath() does.
    const bool exists = list.size() == 1 && query ? details::primsPresent(instance, names, list, query, true).front() :
                                                    details::validatePrimAtPath(instance, path);
    auto status = interfaces::details::makeAbsent(
        path, exists ? interfaces::details::Absence::eAttribute : interfaces::details::Absence::ePrim, message);
    status.details.emplace("attribute", std::string(attribute));
    return status;
}

void validatePaths(const std::vector<std::string>& paths)
{
    for (const auto& path : paths)
    {
        if (path.empty() || path.front() != '/' || path.find_first_of(".{}[]") != std::string::npos ||
            !details::isValidPathString(path))
        {
            throw invalid("Invalid absolute prim path '" + path + "'");
        }
    }
}

/**
 * @brief Refuse writes of the stage input record's prim, of prims under it, or of its attribute, which only its seals
 * write.
 * @param[in] paths Absolute prim paths.
 * @param[in] attribute Attribute name, or empty.
 */
void refuseStageInputRecord(const std::vector<std::string>& paths, std::string_view attribute = {})
{
    if (const auto reserved = details::findReservedStageInput(paths, attribute))
    {
        throw invalid(*reserved);
    }
}

/**
 * @brief The stage input watermarks a WorldState write raises.
 * @param[in] stored Stored name of the written attribute.
 * @param[in] newPair Whether some written prim held no value of the attribute.
 */
details::WatermarkBreaks writeBreaks(std::string_view stored, bool newPair)
{
    // Prim types, applied schemas and other USD metadata are structure, whatever the pair.
    if (stored.substr(0, 4) == "usd-")
    {
        return details::g_kStructureBreaks;
    }
    // No renderer reads these as scene input, so neither their values nor their first appearance matter.
    if (isaacsim::common::ovstage::isNonSceneStoredName(stored))
    {
        return {};
    }
    return newPair ? details::g_kStructureBreaks : details::g_kPoseBreaks;
}

} // namespace

namespace
{

/** @brief For each row in output order, whether its byte string holds a string array, which native storage cannot
 * report. */
std::vector<bool> textArrayRows(const std::vector<const ReadRow*>& ordered,
                                const std::string& name,
                                details::ArrayStore& store)
{
    std::vector<bool> result(ordered.size());
    // Only byte strings can hold a string array; other rows need no lookup.
    if (std::none_of(ordered.begin(), ordered.end(),
                     [](const ReadRow* row) { return row->semantic == OVSTAGE_SEMANTIC_STRING; }))
    {
        return result;
    }
    std::lock_guard<std::mutex> lock(store.typeMutex);
    for (size_t index = 0; index < ordered.size(); ++index)
    {
        if (ordered[index]->semantic != OVSTAGE_SEMANTIC_STRING)
        {
            continue;
        }
        const auto text = store.textArrays.find({ ordered[index]->path, name });
        result[index] = text != store.textArrays.end() && text->second == ordered[index]->ordinal;
    }
    return result;
}

/**
 * @class PresentedRows
 * @brief Rows of one attribute as callers read them, with pinned extent rows converted to USD `float3[]` points.
 * @details A pinned extent row (details::isPinnedExtent()) is replaced by a row of two float points that this object
 * owns; other rows are the borrowed rows themselves. The rows stay valid while this object and the borrowed rows do.
 */
class PresentedRows
{
public:
    /**
     * @brief Present rows in output order.
     * @param[in] ordered Borrowed rows in output order.
     * @param[in] name Attribute name.
     * @throws isaacsim::common::interfaces::Status As details::copyNumericRows().
     */
    PresentedRows(const std::vector<const ReadRow*>& ordered, std::string_view name) : m_rows(ordered)
    {
        std::vector<size_t> pinned;
        std::vector<DLTensor> stored;
        for (size_t index = 0; index < ordered.size(); ++index)
        {
            const auto* row = ordered[index];
            if (details::isPinnedExtent(name, { row->element, row->semantic, row->array }))
            {
                pinned.push_back(index);
                stored.push_back(row->tensor);
            }
        }
        if (pinned.empty())
        {
            return;
        }
        m_points = details::presentPinnedExtent(details::copyNumericRows(stored, name));
        const auto type = details::pinnedExtentType();
        const auto* points = static_cast<const float*>(m_points->data());
        m_copies.reserve(pinned.size());
        for (size_t index = 0; index < pinned.size(); ++index)
        {
            ReadRow row = *ordered[pinned[index]];
            row.tensor = DLTensor{};
            row.tensor.data = const_cast<float*>(points + index * 6);
            row.tensor.device = { kDLCPU, 0 };
            row.tensor.ndim = 2;
            row.tensor.dtype = { kDLFloat, 32, 1 };
            row.tensor.shape = m_shape.data();
            row.element = type.dtype;
            row.semantic = type.semantic;
            row.array = type.array;
            m_copies.push_back(std::move(row));
            m_rows[pinned[index]] = &m_copies.back();
        }
    }

    PresentedRows(const PresentedRows&) = delete;
    PresentedRows& operator=(const PresentedRows&) = delete;

    /** @brief Rows in output order. */
    const std::vector<const ReadRow*>& rows() const noexcept
    {
        return m_rows;
    }

private:
    std::vector<const ReadRow*> m_rows;
    std::vector<ReadRow> m_copies;
    std::optional<common::array::Array> m_points;
    // Each presented row holds two points of three floats.
    std::array<int64_t, 2> m_shape{ 2, 3 };
};

/**
 * @brief Copy rows of one attribute, in output order, into owned values that name their shared type.
 * @param[in] ordered Rows in output order; at least one.
 * @param[in] name Attribute name, for diagnostics.
 * @param[in] textArrays For each row, true when its byte string holds a string array.
 * @param[in] dictionary Native path dictionary, for text rows.
 * @return The values.
 * @throws std::invalid_argument When the rows mix numbers and text, or text scalars and arrays.
 */
interfaces::Values convertRows(const std::vector<const ReadRow*>& ordered,
                               const std::string& name,
                               const std::vector<bool>& textArrays,
                               path_dictionary_instance_t* dictionary)
{
    const auto isNumber = [](const ReadRow* row) { return details::isNumeric(row->semantic) && !row->stringIds; };
    const bool numeric = isNumber(ordered.front());
    for (const auto* row : ordered)
    {
        if (isNumber(row) != numeric)
        {
            throw invalid("Read mixes numeric and text values for '" + name + "'");
        }
    }
    if (numeric)
    {
        PresentedRows presented(ordered, name);
        const auto& rows = presented.rows();
        std::vector<DLTensor> tensors;
        tensors.reserve(rows.size());
        for (const auto* row : rows)
        {
            tensors.push_back(row->tensor);
        }
        interfaces::Values output(details::copyNumericRows(tensors, name));
        output.setTypeName(sharedTypeName(rows, textArrays));
        return output;
    }
    std::vector<details::TextValue> texts;
    texts.reserve(ordered.size());
    for (size_t index = 0; index < ordered.size(); ++index)
    {
        const auto* row = ordered[index];
        // A byte string is a scalar unless it was written as an array.
        const bool arrayValue = row->semantic == OVSTAGE_SEMANTIC_STRING ? textArrays[index] : row->array;
        texts.push_back(
            details::decodeTextRow(dictionary, row->tensor, row->semantic, arrayValue, row->path, row->stringIds));
        // A prim defined without a type stores the untyped prim type, which reads as no type.
        if (name == details::g_kPrimTypeAttribute && std::get_if<std::string>(&texts.back()) &&
            std::get<std::string>(texts.back()) == details::g_kUntypedSentinel)
        {
            texts.back() = std::string();
        }
    }
    if (std::holds_alternative<std::vector<std::string>>(texts.front()))
    {
        interfaces::Values::NestedStringList output;
        for (auto& text : texts)
        {
            if (!std::holds_alternative<std::vector<std::string>>(text))
            {
                throw invalid("Read mixes text scalars and arrays for '" + name + "'");
            }
            output.push_back(std::move(std::get<std::vector<std::string>>(text)));
        }
        interfaces::Values values(std::move(output));
        values.setTypeName(sharedTypeName(ordered, textArrays));
        return values;
    }
    interfaces::Values::StringList output;
    for (auto& text : texts)
    {
        if (!std::holds_alternative<std::string>(text))
        {
            throw invalid("Read mixes text scalars and arrays for '" + name + "'");
        }
        output.push_back(std::move(std::get<std::string>(text)));
    }
    interfaces::Values values(std::move(output));
    values.setTypeName(sharedTypeName(ordered, textArrays));
    return values;
}

/** @brief Applied API schemas of one prim, with the shape its read row borrows. */
struct AppliedSchemaRow
{
    isaacsim::common::ovstage::AppliedSchemaSet schemas;
    int64_t count = 0;
    /** @brief Native id of the prim. */
    ovx_primpath_t prim = OVX_INVALID_PRIMPATH;
};

/**
 * @brief Start a read of both applied-schema columns of the prims a native query selects.
 * @param[in] instance Native stage instance.
 * @param[in] query Native query selecting the prims.
 * @param[in] range Ordinals to read.
 * @param[out] read Lease that receives the read.
 * @throws interfaces::Status If the dictionary rejects the attribute names or the native read fails.
 */
void readAppliedSchemaColumns(ovstage_instance_t* instance,
                              ovstage_query_handle_t query,
                              const ovstage_ordinal_range_t& range,
                              isaacsim::common::ovstage::ReadLease& read)
{
    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::array<ovx_token_t, 2> attributes{};
    details::checkDictionary(
        dictionary, isaacsim::common::ovstage::internAppliedSchemaAttributes(dictionary, attributes));
    details::complete(
        instance,
        ovstage_read_attributes(instance, query, attributes.data(), attributes.size(), range, read.getHandleSlot()),
        "Read applied schemas", true);
}

/**
 * @brief Read the applied API schemas of the prims a native query selects, by the rule every schema reader shares.
 * @details The native read refuses @p ordinal when a selected prim has a newer schema value, since OVStage retains only
 * a prim's latest value. Column ordinals do not gate the read: a column reports a newer ordinal once any prim's value
 * changes, which says nothing about the selected prims.
 * @param[in] instance Native stage instance.
 * @param[in] query Native query selecting the prims.
 * @param[in] ordinal Newest ordinal to read.
 * @return Schemas by prim path, for the prims with a schema value at or below @p ordinal.
 * @throws interfaces::Status If the native read fails.
 */
std::map<std::string, AppliedSchemaRow> readAppliedSchemas(ovstage_instance_t* instance,
                                                           ovstage_query_handle_t query,
                                                           uint64_t ordinal)
{
    ovstage_ordinal_range_t range{};
    range.end_ordinal = static_cast<ovstage_ordinal_t>(ordinal);
    isaacsim::common::ovstage::ReadLease read(instance);
    readAppliedSchemaColumns(instance, query, range, read);
    std::unordered_map<ovx_primpath_t, AppliedSchemaRow> byPrim;
    details::check(isaacsim::common::ovstage::mergeAppliedSchemaRead(
                       instance, read, [&](ovx_primpath_t prim) { return &byPrim[prim].schemas; }),
                   "Fetch applied schemas", true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::map<std::string, AppliedSchemaRow> applied;
    for (auto& [prim, row] : byPrim)
    {
        // A prim whose schema columns hold no row in range has no value.
        if (row.schemas.getOrdinal() != OVSTAGE_ORDINAL_MIN)
        {
            row.count = static_cast<int64_t>(row.schemas.getTokens().size());
            row.prim = prim;
            applied.emplace(details::resolvePath(dictionary, prim), std::move(row));
        }
    }
    return applied;
}

/**
 * @brief List the prims of a native query whose applied-schema columns changed in a range.
 * @param[in] instance Native stage instance.
 * @param[in] query Native query selecting the prims.
 * @param[in] range Change range, with a start ordinal.
 * @return The changed prims' paths, each once, in native row order.
 * @throws interfaces::Status If the native read fails.
 */
std::vector<std::string> changedSchemaPrims(ovstage_instance_t* instance,
                                            ovstage_query_handle_t query,
                                            const ovstage_ordinal_range_t& range)
{
    isaacsim::common::ovstage::ReadLease read(instance);
    readAppliedSchemaColumns(instance, query, range, read);
    std::unordered_set<ovx_primpath_t> seen;
    std::vector<ovx_primpath_t> order;
    details::check(
        isaacsim::common::ovstage::forEachAppliedSchemaGroup(
            instance, read,
            [&](const ovstage_read_group_t& group, const std::vector<ovx_primpath_t>& prims)
            {
                for (size_t row = 0; row < group.prims.count; ++row)
                {
                    for (size_t column = 0; column < group.column_count; ++column)
                    {
                        // A value or a removal in either column changes the prim's set.
                        // native column: applied schemas
                        const auto view = isaacsim::common::ovstage::readColumnView(group, group.columns[column]);
                        if (isaacsim::common::ovstage::rowPresent(view, row) && seen.insert(prims[row]).second)
                        {
                            order.push_back(prims[row]);
                        }
                    }
                }
            }),
        "Fetch applied-schema changes", true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::vector<std::string> changed;
    changed.reserve(order.size());
    for (const auto prim : order)
    {
        changed.push_back(details::resolvePath(dictionary, prim));
    }
    return changed;
}

/** @brief Applied-schema predicates of a selection. */
struct SchemaPredicates
{
    /** @brief Schema names every selected prim must have. */
    std::vector<ovx_token_t> operands;
    /** @brief Whether the selection tests applied schemas at all. */
    bool present = false;
    /** @brief Whether the selection also tests prim types. */
    bool types = false;
};

/**
 * @brief Collect a selection's applied-schema predicates.
 * @param[in] instance Native stage instance, which interns the schema names.
 * @param[in] query Selection.
 * @return The predicates; SchemaPredicates::present is false when none tests applied schemas.
 */
SchemaPredicates schemaPredicates(ovstage_instance_t* instance, const interfaces::Query& query)
{
    using interfaces::details::QueryAccess;
    using interfaces::details::QueryOperation;
    SchemaPredicates result;
    for (const auto& predicate : QueryAccess::predicates(query))
    {
        const auto& name = predicate.attribute;
        if (predicate.operation == QueryOperation::eContains &&
            (name == details::g_kPrimTypeAttribute || name == details::g_kPrimTypeHierarchyAttribute))
        {
            result.types = true;
        }
        if (name != details::g_kSchemasAttribute)
        {
            continue;
        }
        if (predicate.operation == QueryOperation::eContains)
        {
            result.operands.push_back(
                details::internToken(instance, std::get<std::vector<std::string>>(predicate.operand).front()));
        }
        result.present |= predicate.operation == QueryOperation::eContains || predicate.operation == QueryOperation::eHas;
    }
    return result;
}

/**
 * @brief Select the prims of a native query that hold applied API schemas, including every operand.
 * @details Applied schemas are the union of both schema columns (isaacsim::common::ovstage::AppliedSchemaSet), and
 * native filters cannot test the authored-name column, so membership is evaluated on the rows of both columns. Like a
 * native filter, membership uses current values: OVStage queries select current prims, not the prims at an ordinal.
 * Only the selected prims' paths are resolved.
 * @param[in] instance Native stage instance.
 * @param[in] query Native query selecting the candidate prims.
 * @param[in] operands Schema name tokens every selected prim must have; at most 64. Without any, every prim with an
 * applied-schema value is selected.
 * @return The selected prim paths, in native row order.
 * @throws interfaces::Status If the native read fails.
 */
std::vector<std::string> selectBySchemas(ovstage_instance_t* instance,
                                         ovstage_query_handle_t query,
                                         const std::vector<ovx_token_t>& operands)
{
    if (operands.size() > 64)
    {
        throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                  "A query takes at most 64 applied-schema predicates",
                                  {} };
    }
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    isaacsim::common::ovstage::ReadLease read(instance);
    readAppliedSchemaColumns(instance, query, range, read);
    const uint64_t all = operands.size() == 64 ? ~uint64_t{ 0 } : (uint64_t{ 1 } << operands.size()) - 1;
    // Operands each prim was found to have, in either column, and the prims in the order rows first list them.
    std::unordered_map<ovx_primpath_t, uint64_t> found;
    std::vector<ovx_primpath_t> order;
    const auto status = isaacsim::common::ovstage::forEachAppliedSchemaGroup(
        instance, read,
        [&](const ovstage_read_group_t& group, const std::vector<ovx_primpath_t>& prims)
        {
            for (size_t row = 0; row < group.prims.count; ++row)
            {
                for (size_t column = 0; column < group.column_count; ++column)
                {
                    uint64_t matched = 0;
                    const bool present = isaacsim::common::ovstage::forEachAppliedSchema(
                        // native column: applied schemas
                        isaacsim::common::ovstage::readColumnView(group, group.columns[column]), row,
                        [&](ovx_token_t token)
                        {
                            for (size_t index = 0; index < operands.size(); ++index)
                            {
                                if (operands[index] == token)
                                {
                                    matched |= uint64_t{ 1 } << index;
                                }
                            }
                        });
                    // A row that holds none of the operands cannot complete a prim's set.
                    if (!present || (!matched && !operands.empty()))
                    {
                        continue;
                    }
                    const auto [entry, inserted] = found.emplace(prims[row], 0);
                    if (inserted)
                    {
                        order.push_back(prims[row]);
                    }
                    entry->second |= matched;
                }
            }
        });
    details::check(status, "Fetch applied schemas", true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::vector<std::string> selected;
    for (const auto prim : order)
    {
        if (found[prim] == all)
        {
            selected.push_back(details::resolvePath(dictionary, prim));
        }
    }
    return selected;
}

/**
 * @brief Borrow one prim's applied schemas as a token-array read row.
 * @param[in] path Prim path.
 * @param[in] row Schemas, which must outlive the returned row.
 * @return The row.
 */
ReadRow schemaRow(const std::string& path, const AppliedSchemaRow& row)
{
    DLTensor tensor{};
    // ovx_token_t is a single uint64_t identifier, so the tokens are a uint64 array.
    tensor.data = const_cast<ovx_token_t*>(row.schemas.getTokens().data());
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = { kDLUInt, 64, 1 };
    tensor.shape = const_cast<int64_t*>(&row.count);
    return { path,
             tensor,
             OVSTAGE_SEMANTIC_TOKEN_ID,
             true,
             isaacsim::common::ovstage::timelineOrdinal(row.schemas.getOrdinal()),
             tensor.dtype,
             row.prim };
}

} // namespace

struct CachedPaths;

/** @brief Validated write: input rows grouped by stored layout, ready for native writes. */
struct PreparedWrite
{
    PreparedWrite() = default;
    // Move-only: MSVC's std::map move is not noexcept and its copy is unconstrained, so a vector would grow by copying.
    PreparedWrite(const PreparedWrite&) = delete;
    PreparedWrite& operator=(const PreparedWrite&) = delete;
    PreparedWrite(PreparedWrite&&) = default;
    PreparedWrite& operator=(PreparedWrite&&) = default;

    std::map<std::tuple<bool, uint16_t, bool, int, bool, bool>, WriteGroup> groups;
    /** @brief The numeric input rows on the CPU, row-major, or no value for text. */
    std::optional<common::array::Array> numbers;
    /** @brief Whether every path's layout was already remembered, so committing has no layout to remember. */
    bool layoutsKnown = false;
    /**
     * @brief Whether some path is not known to hold a value of the attribute as of @ref presence, so the write may
     * give it its first value.
     */
    bool newPair = false;
    /** @brief The stage's presence generation the paths were classified at. */
    uint64_t presence = 0;
    /** @brief Cache entry of the write's query, which records that this object wrote every path, or null. */
    std::shared_ptr<CachedPaths> query;
};

/** @brief The stored layout of each path of a list, where one is known. */
using LayoutRows = std::vector<std::optional<ValueLayout>>;

/** @brief Cached native path selection; its owner releases the handle before the stage can close. */
struct CachedPaths
{
    /** @brief Native selection; taken with getQuery() or findQuery(), as clearQueries() may release it. */
    std::shared_ptr<const details::NativePathQuery> native;
    /** @brief Set once a write preparation found the paths valid absolute prim paths, each listed once. */
    std::atomic<bool> checked{ false };
    /**
     * @brief Cached stored layout of each path, by attribute, with the layout generation it was looked up at; guarded
     * by the world state's mutex.
     */
    std::map<std::string, std::pair<uint64_t, std::shared_ptr<const LayoutRows>>, std::less<>> layouts;
    /**
     * @brief The stage's presence generation as of which this object wrote every path, by attribute, so its pairs hold
     * a value while the generation stays; guarded by the world state's mutex.
     */
    std::map<std::string, uint64_t, std::less<>> written;
};

/** @brief State shared by the world-state entry points. */
struct WorldState::Impl
{
    static constexpr size_t s_kMaximumWriteQueries = 8;
    static constexpr size_t s_kMaximumWritePaths = 8192;
    static constexpr size_t s_kMaximumWriteBytes = 1024 * 1024;
    static constexpr size_t s_kMaximumWriteColumns = 64;

    mutable std::shared_ptr<const void> queryOwner = std::make_shared<int>(0);
    mutable std::vector<std::weak_ptr<CachedPaths>> queries;
    // Retain immutable descriptions only while this object holds the stage open or owns its exclusive scope.
    // A borrowed participant wrapper can otherwise outlive the native stage that owns its query handles.
    // Include the attribute so a query's retained layout map cannot grow with rejected writes to new names.
    std::vector<std::pair<std::string, interfaces::Query>> writePathQueries;
    size_t writePathCount = 0;
    size_t writePathBytes = 0;
    struct WriteSelection
    {
        std::vector<std::pair<std::string, interfaces::Query>> entries;
    };
    std::shared_ptr<const WriteSelection> checkedWriteSelection;

    /** @brief The kept selection when @p writes repeats it in order, so its queries serve each column; else null. */
    std::shared_ptr<const WriteSelection> matchingWriteSelection(const std::vector<AttributeWrite>& writes) const
    {
        auto kept = std::atomic_load(&checkedWriteSelection);
        if (!kept || kept->entries.size() != writes.size())
        {
            return {};
        }
        for (size_t index = 0; index < writes.size(); ++index)
        {
            if (kept->entries[index].first != writes[index].attribute ||
                *interfaces::details::QueryAccess::pathList(kept->entries[index].second) != writes[index].paths)
            {
                return {};
            }
        }
        return kept;
    }

    /** @brief Keeps @p selection, unless neither exclusive use nor a stage hold is active now. */
    void keepWriteSelection(std::shared_ptr<const WriteSelection> selection)
    {
        // Checked again under the mutex that clearQueries() holds: prepareWriteSelection() checked without it, so an
        // endExclusiveUse() on another thread between the two cannot leave a selection kept past the scope.
        std::lock_guard<std::mutex> lock(mutex);
        if (exclusive || holdsStage)
        {
            std::atomic_store(&checkedWriteSelection, std::move(selection));
        }
    }

    std::shared_ptr<const WriteSelection> prepareWriteSelection(const std::vector<AttributeWrite>& writes,
                                                                const std::vector<interfaces::Query>& selections) const
    {
        {
            // Only avoids building a plan; keepWriteSelection() makes the check that bounds its lifetime.
            std::lock_guard<std::mutex> lock(mutex);
            if (!exclusive && !holdsStage)
            {
                return {};
            }
        }
        if (writes.size() > s_kMaximumWriteColumns)
        {
            return {};
        }
        size_t count = 0;
        size_t bytes = 0;
        for (const auto& write : writes)
        {
            if (write.paths.size() > s_kMaximumWritePaths - count || write.attribute.size() > s_kMaximumWriteBytes - bytes)
            {
                return {};
            }
            count += write.paths.size();
            bytes += write.attribute.size();
            for (const auto& path : write.paths)
            {
                if (path.size() > s_kMaximumWriteBytes - bytes)
                {
                    return {};
                }
                bytes += path.size();
            }
        }
        auto found = std::make_shared<WriteSelection>();
        found->entries.reserve(writes.size());
        for (size_t index = 0; index < writes.size(); ++index)
        {
            found->entries.emplace_back(writes[index].attribute, selections[index]);
        }
        return found;
    }

    interfaces::Query writePathQuery(const std::vector<std::string>& paths, const std::string& attribute)
    {
        if (paths.empty() || paths.size() > s_kMaximumWritePaths || attribute.size() > s_kMaximumWriteBytes)
        {
            return interfaces::Query(paths);
        }
        std::lock_guard<std::mutex> lock(mutex);
        if (!exclusive && !holdsStage)
        {
            return interfaces::Query(paths);
        }
        for (const auto& [name, query] : writePathQueries)
        {
            if (name == attribute && *interfaces::details::QueryAccess::pathList(query) == paths)
            {
                return query;
            }
        }
        size_t bytes = attribute.size();
        for (const auto& path : paths)
        {
            if (path.size() > s_kMaximumWriteBytes - bytes)
            {
                return interfaces::Query(paths);
            }
            bytes += path.size();
        }
        while (writePathQueries.size() >= s_kMaximumWriteQueries ||
               writePathCount + paths.size() > s_kMaximumWritePaths || writePathBytes + bytes > s_kMaximumWriteBytes)
        {
            writePathBytes -= writePathQueries.front().first.size();
            const auto& evicted = *interfaces::details::QueryAccess::pathList(writePathQueries.front().second);
            writePathCount -= evicted.size();
            for (const auto& path : evicted)
            {
                writePathBytes -= path.size();
            }
            writePathQueries.erase(writePathQueries.begin());
        }
        writePathQueries.emplace_back(attribute, interfaces::Query(paths));
        writePathCount += paths.size();
        writePathBytes += bytes;
        return writePathQueries.back().second;
    }

    void clearQueries()
    {
        for (const auto& weak : queries)
        {
            if (const auto cached = weak.lock())
            {
                cached->native.reset();
            }
        }
        queries.clear();
        writePathQueries.clear();
        writePathCount = 0;
        writePathBytes = 0;
        std::atomic_store(&checkedWriteSelection, std::shared_ptr<const WriteSelection>{});
        queryOwner.reset();
    }

    ~Impl()
    {
        const details::ReleasedArrays released(releaseArrays());
        clearQueries();
        if (holdsStage)
        {
            details::releaseBorrow(stageId);
        }
    }

    /**
     * @brief A query's cache entry and its native selection, taken together under the mutex.
     * @details The selection stays alive while the caller holds it, even if clearQueries() releases the entry's.
     */
    struct QuerySelection
    {
        std::shared_ptr<CachedPaths> cached;
        std::shared_ptr<const details::NativePathQuery> native;
    };

    /** @brief The cached selection of @p query, or an empty one when this object has none. */
    QuerySelection findQuery(const interfaces::Query& query) const
    {
        std::lock_guard<std::mutex> lock(mutex);
        using interfaces::details::QueryAccess;
        if (!queryOwner)
        {
            return {};
        }
        auto cached = std::static_pointer_cast<CachedPaths>(QueryAccess::cache(query, queryOwner));
        // An entry found under the current owner keeps its selection: clearQueries() drops the owner as it releases
        // them, so no entry found under the current owner was released.
        auto native = cached ? cached->native : nullptr;
        return { std::move(cached), std::move(native) };
    }

    QuerySelection getQuery(const interfaces::Query& query) const
    {
        std::lock_guard<std::mutex> lock(mutex);
        using interfaces::details::QueryAccess;
        if (!queryOwner)
        {
            queryOwner = std::make_shared<int>(0);
        }
        if (auto found = std::static_pointer_cast<CachedPaths>(QueryAccess::cache(query, queryOwner)))
        {
            auto native = found->native;
            return { std::move(found), std::move(native) };
        }
        auto cached = std::make_shared<CachedPaths>();
        const auto* paths = QueryAccess::pathList(query);
        cached->native = std::make_shared<const details::NativePathQuery>(instance, buffers->names, *paths);
        queries.erase(std::remove_if(queries.begin(), queries.end(), [](const auto& item) { return item.expired(); }),
                      queries.end());
        queries.push_back(cached);
        QueryAccess::cache(query, queryOwner, cached);
        auto native = cached->native;
        return { std::move(cached), std::move(native) };
    }

    std::shared_ptr<details::ArrayStore> buffers;
    std::shared_ptr<const void> arrayWriter = std::make_shared<int>(0);

    /** @brief Detach this writer's retained arrays; the caller destroys them outside its locks. */
    std::vector<interfaces::Values::ArrayList> releaseArrays(const std::string* path = nullptr,
                                                             const std::string* attribute = nullptr)
    {
        std::vector<interfaces::Values::ArrayList> released;
        if (!buffers)
        {
            return released;
        }
        {
            std::lock_guard<std::mutex> lock(buffers->mutex);
            for (auto& [key, history] : buffers->entries)
            {
                for (auto& entry : history)
                {
                    if ((!path || key.first == *path) && (!attribute || key.second == *attribute) &&
                        entry.writer.lock() == arrayWriter && entry.value)
                    {
                        released.push_back(std::move(*entry.value));
                        entry.value.reset();
                    }
                }
            }
        }
        return released;
    }

    int64_t stageId = 0;
    ovstage_instance_t* instance = nullptr;
    // Layouts never change once an attribute holds a value, so each is inspected at most once while this object has
    // exclusive use; they are dropped when exclusive use begins or ends, since others may author the stage outside
    // it. Removals through a WorldState or stage function invalidate them for every WorldState of the stage; without
    // exclusive use, an attribute removed and recreated with another layout through the native API directly keeps
    // its stale cached layout, which can reject valid writes.
    mutable std::mutex mutex;
    mutable std::map<std::pair<std::string, std::string>, ValueLayout, PairLess> layouts;

    bool exclusive = false;
    bool holdsStage = false;
    details::CudaReadiness readiness;
    // Last ArrayStore::layoutRevision whose layout changes this object's cached layouts account for.
    uint64_t layoutRevision = 0;
    // Counts the changes to layouts, so a query's copy of its paths' layouts is reused only while it holds; guarded by
    // mutex.
    mutable uint64_t layoutGeneration = 0;

    /** @brief Transforms this object wrote, journaled once their ordinal is sealed; see recordTransformJournal(). */
    struct TransformJournal
    {
        /** @brief What this object wrote at one unsealed ordinal. */
        struct Ordinal
        {
            common::ovstage::TransformJournalBatch poses;
            /**
             * @brief Reset flags written (a prim and its value) and prims removed (a path), in the order they were
             * written; a removal forgets the resets of the prim and its descendants.
             */
            std::vector<std::variant<std::pair<ovx_primpath_t, bool>, std::string>> resets;
        };

        common::ovstage::TransformJournalWriter writer;
        /**
         * @brief Prims whose omni:resetXformStack this object last wrote true, as of the last sealed ordinal, and the
         * ordinal it wrote that at.
         */
        std::unordered_map<ovx_primpath_t, uint64_t> resets;
        /** @brief Writes at each unsealed ordinal. */
        std::map<uint64_t, Ordinal> pending;
        /** @brief Prims of the last journal written, sorted. */
        std::vector<uint64_t> lastPrims;
        /**
         * @brief The stage's presence generation as of which this object's last journal was written, so the journal
         * prim exists, or g_kUnconfirmedPresence before the first; a journal written otherwise may create the prim.
         */
        uint64_t presence = g_kUnconfirmedPresence;
    };
    /** @brief Set by recordTransformJournal(); its contents are guarded by journalMutex. */
    std::unique_ptr<TransformJournal> journal;
    std::mutex journalMutex;

    /** @brief Record the rows of a committed transform or reset write for the journal. */
    void recordJournal(const std::vector<std::string>& list,
                       std::string_view stored,
                       const common::array::Array& numbers,
                       uint64_t ordinal);
    /** @brief Write the journals of every recorded ordinal at or below @p ordinal, before the floor seals them. */
    void publishJournals(uint64_t ordinal);

    /** @brief Set by recordStageInputs(): this object's seals write the stage input record. */
    std::atomic<bool> stageInputs{ false };
    /**
     * @brief Write stage input record values at an ordinal and wait for the write; the caller holds
     * buffers->sealMutex.
     * @throws interfaces::Status If the native write fails.
     */
    void writeStageInputRecord(uint64_t ordinal, const std::array<int64_t, 5>& values);

    /**
     * @brief Path order of the prims of each attribute that readChanges() last returned, by the native order the read
     * gave them in; guarded by changeOrderMutex.
     */
    mutable std::map<std::string, std::pair<std::vector<ovx_primpath_t>, std::vector<uint32_t>>, std::less<>> changeOrders;
    mutable std::mutex changeOrderMutex;

    /**
     * @brief Rows of one attribute of a change read in prim path order.
     * @details A read that gives the same prims in the same native order as the attribute's previous read takes that
     * read's order, without comparing paths.
     */
    std::vector<const ReadRow*> changeOrder(const std::string& attribute, const std::vector<ReadRow>& rows) const;

    /** @brief Discard cached layouts that another writer replaced or removed since the last refresh. */
    void refreshLayouts()
    {
        std::lock_guard<std::mutex> lock(mutex);
        std::lock_guard<std::mutex> typeLock(buffers->typeMutex);
        if (layoutRevision == buffers->layoutRevision)
        {
            return;
        }
        for (auto entry = layouts.begin(); entry != layouts.end();)
        {
            entry = details::layoutChangedAfter(*buffers, entry->first, layoutRevision) ? layouts.erase(entry) :
                                                                                          std::next(entry);
        }
        layoutRevision = buffers->layoutRevision;
        ++layoutGeneration;
    }

    /** @brief Read the oldest ordinal whose exact changes the stage still retains. */
    uint64_t readOldestPreserved() const
    {
        return readOrdinal([](ovstage_instance_t* stage, ovstage_ordinal_query_handle_t* handle)
                           { return ovstage_get_oldest_preserved_ordinal(stage, handle); },
                           "Query oldest preserved ordinal", "Fetch oldest preserved ordinal");
    }

    /** @brief Read the native write floor. */
    uint64_t readFloor() const
    {
        return readOrdinal([](ovstage_instance_t* stage, ovstage_ordinal_query_handle_t* handle)
                           { return ovstage_get_attribute_write_floor(stage, {}, handle); },
                           "Query write floor", "Fetch write floor");
    }

    /**
     * @brief Enqueue a native ordinal query, fetch its ordinal and release it.
     * @param[in] enqueue Enqueues the native query into the handle it is given.
     * @param[in] queryOperation Label of the enqueue for error messages.
     * @param[in] fetchOperation Label of the fetch for error messages.
     */
    template <typename Enqueue>
    uint64_t readOrdinal(Enqueue&& enqueue, const char* queryOperation, const char* fetchOperation) const
    {
        ovstage_ordinal_query_handle_t handle = OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE;
        ovstage_ordinal_t value = 0;
        try
        {
            details::complete(instance, enqueue(instance, &handle), queryOperation);
            details::check(ovstage_fetch_ordinal(instance, handle, OVSTAGE_TIMEOUT_INFINITE, &value), fetchOperation);
        }
        catch (...)
        {
            if (handle != OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE)
            {
                try
                {
                    details::complete(instance, ovstage_release_ordinal_query(instance, handle), "Release ordinal query");
                }
                catch (const interfaces::Status&)
                {
                    // Report the query failure, which caused this release.
                }
            }
            throw;
        }
        details::complete(instance, ovstage_release_ordinal_query(instance, handle), "Release ordinal query");
        return isaacsim::common::ovstage::timelineOrdinal(value);
    }

    /** @brief Children of each prim, read natively; the caller holds buffers->nativeAccess shared. */
    interfaces::Values readChildren(const std::vector<std::string>& paths) const;

    /**
     * @brief Append the present rows of one native read group, once device values are ready.
     * @param[in] group Group of a retained read whose values hold @p attribute.
     * @param[in] attribute Attribute the group was read for.
     * @param[in,out] paths Path resolver for the column's shared prim layout.
     * @param[in,out] rows Rows to append to.
     * @param[in] stringIds Whether the group holds a declared string's ids (details::presentedView()), which its rows
     *            read as text.
     * @param[in] withPrims Whether each row also records its prim's native id, which change reads and reads of
     *            publication ordinals use.
     * @throws interfaces::Status With eNotSupported for a value that is neither numeric nor text.
     */
    void appendRows(const isaacsim::common::ovstage::ReadColumnView& group,
                    std::string_view attribute,
                    details::ReadGroupPaths& paths,
                    std::vector<ReadRow>& rows,
                    bool stringIds,
                    bool withPrims = false) const;
    /**
     * @brief The newest ordinal at or below @p end at which each row's prim changed any of @p attributes, which a
     * native read reports only for the whole column.
     * @details A read of the changes in [start, end] selects exactly the prims whose newest change is at or after
     * start, since a snapshot read at @p end succeeded and so no selected prim changed after it. Such reads split the
     * prims (details::findNewestChanges()) from the retention frontier (readOldestPreserved()) on, trying the column
     * ordinal of the rows, which most rows share, and the ordinals WorldState objects recently wrote or sealed at
     * (ArrayStore::recentOrdinals) first; each read after the first selects only its span's prims. A prim
     * before the retained history, as of the end of the resolution, gets the earlier of the ordinal just below it, at
     * most @p end, and its row's column ordinal. A prim whose newest change found lies before a write the ledger says
     * change-range reads may miss, within the retained history, gets the newest such ordinal instead, at most its row's
     * column ordinal. The caller holds buffers->nativeAccess shared.
     * @param[in] query Native query that selects at least the rows' prims.
     * @param[in] attributes Native names of the attribute columns.
     * @param[in] end Ordinal of the snapshot read that produced the rows.
     * @param[in] rows Rows with their prims' native ids, in output order.
     * @param[in] floor Native write floor observed by the read, which the ledger accounts for first.
     * @return One ordinal per row.
     * @throws interfaces::Status If a native read fails.
     */
    std::vector<uint64_t> resolveRowOrdinals(ovstage_query_handle_t query,
                                             const std::vector<ovx_token_t>& attributes,
                                             uint64_t end,
                                             const std::vector<const ReadRow*>& rows,
                                             uint64_t floor) const;
    /**
     * @brief The newest ordinal at or below @p end at which each row's prim's value of @p attributes was written, from
     * the writes buffers->ledger tracked, and change-range reads only for the prims writers outside WorldState may have
     * written since.
     * @details For each untracked range newer than a prim's tracked write, newest first, a change-range read from the
     * range's start tells whether the prim changed in it: then its newest change lies in the range, exact where the
     * range is one ordinal and otherwise found as resolveRowOrdinals() finds it. A range whose writes reads may miss
     * is not read: it bounds the prims at its newest ordinal. A prim that no read finds changed has its tracked write
     * as its newest, unless untracked writes may lie where reads no longer tell, before the retention frontier: then
     * it gets the newest such ordinal. Bounds are at most the row's column ordinal and @p end. A prim whose answer
     * rests on a read that started below the frontier as it is at the end gets the ordinal below that frontier. Where
     * more untracked ranges than g_kMaxReadRanges lie within the retained history, it answers as resolveRowOrdinals()
     * does instead. The caller holds buffers->nativeAccess shared.
     * @param[in] query Native query that selects at least the rows' prims.
     * @param[in] attributes Native names of the attribute columns.
     * @param[in] columns Native tokens of the stored names of @p attributes, as the ledger keys them.
     * @param[in] floor Native write floor observed by the read.
     * @param[in] end Ordinal of the snapshot read that produced the rows.
     * @param[in] rows Rows with their prims' native ids, in output order.
     * @return One ordinal per row.
     * @throws interfaces::Status If a native read fails.
     */
    std::vector<uint64_t> resolveLedgerOrdinals(ovstage_query_handle_t query,
                                                const std::vector<ovx_token_t>& attributes,
                                                const std::vector<uint64_t>& columns,
                                                uint64_t floor,
                                                uint64_t end,
                                                const std::vector<const ReadRow*>& rows) const;
    /**
     * @brief Replace @p changed with the prims of @p span, sorted, whose newest change of @p attributes is at or after
     * @p start: one change-range read through @p end, of @p query while @p span holds all @p count prims it selects.
     * @throws interfaces::Status If the native read fails.
     */
    void readChanged(ovstage_query_handle_t query,
                     const std::vector<ovx_token_t>& attributes,
                     uint64_t end,
                     size_t count,
                     const std::vector<ovx_primpath_t>& span,
                     int64_t start,
                     std::vector<ovx_primpath_t>& changed) const;
    std::optional<ValueLayout> findLayout(const std::string& path, const std::string& attribute) const;
    /** @brief What cachedLayouts() knows of an attribute of a path list. */
    struct CachedLayouts
    {
        /** @brief The cached layout of each path; empty where findLayout() must probe. */
        std::shared_ptr<const LayoutRows> rows;
        /**
         * @brief The presence generation as of which this object last wrote the attribute of every path of the query,
         * or no value if it wrote no such value through the query.
         */
        std::optional<uint64_t> written;
    };
    /**
     * @brief The cached layout of each path, and when this object last wrote them through the query, looked up under
     * one lock.
     * @param[in,out] query Cache entry of the query whose path list is @p paths, which keeps the layouts until a layout
     *                changes, or null.
     * @param[in] paths Paths to look up.
     * @param[in] attribute Attribute name.
     */
    CachedLayouts cachedLayouts(CachedPaths* query, const std::vector<std::string>& paths, std::string_view attribute) const;
    /**
     * @brief Take the cached layouts, and the queries this object wrote every path of, that held a value as of a
     * presence generation as holding one still, after a change of this object's own that kept them moved the stage to
     * the next generation; the caller holds mutex.
     * @param[in] previous Generation before the change.
     * @param[in] removed Native ids of the prims the change removed, whose pairs it did not keep; the caller has
     *            already forgotten their layouts. A query that selects one of them is not confirmed.
     */
    void confirmPresence(uint64_t previous, const std::vector<uint64_t>& removed = {})
    {
        for (auto& [key, layout] : layouts)
        {
            if (layout.presence == previous)
            {
                layout.presence = previous + 1;
            }
        }
        const std::unordered_set<uint64_t> gone(removed.begin(), removed.end());
        for (const auto& weak : queries)
        {
            const auto query = weak.lock();
            if (!query)
            {
                continue;
            }
            // A query whose selection was released cannot tell which prims it selects.
            const bool kept =
                query->native && std::none_of(query->native->ids().begin(), query->native->ids().end(),
                                              [&](const auto& prim) { return gone.count(prim.raw_id) != 0; });
            for (auto& [attribute, presence] : query->written)
            {
                if (kept && presence == previous)
                {
                    presence = previous + 1;
                }
            }
        }
        ++layoutGeneration;
    }
    /** @brief Forget cached layouts others may re-author; the caller holds mutex.
     * Runtime buffer tokens keep theirs: only world states write them, and a pending token makes probing fail.
     */
    void dropAuthoredLayouts()
    {
        const auto retained = buffers ? std::atomic_load(&buffers->attributes) : nullptr;
        for (auto it = layouts.begin(); it != layouts.end();)
        {
            it = retained && retained->count(it->first.second) ? std::next(it) : layouts.erase(it);
        }
        ++layoutGeneration;
    }
    /**
     * @brief Validate a write and convert its values into rows grouped by stored layout.
     * @param[in] paths Paths of the write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] query Query whose path list is @p paths, or null. Its paths are checked once: a step write is
     *            prepared when it is checked and again when it is published.
     */
    PreparedWrite prepareWrite(const std::vector<std::string>& paths,
                               std::string_view attribute,
                               const interfaces::Values& values,
                               const interfaces::Query* query = nullptr) const;
    /**
     * @brief Store prepared rows natively at an ordinal above the floor and remember their layouts and type facts.
     * @param[in] paths Query of the write, whose cached native selection serves a group covering every path.
     * @param[in] list Paths of the write.
     * @param[in] name Attribute name.
     * @param[in] prepared Rows grouped by stored layout.
     * @param[in] ordinal Ordinal to store at.
     * @param[in,out] mutationStarted Set once native rows may exist.
     */
    void commitWrite(const interfaces::Query& paths,
                     const std::vector<std::string>& list,
                     const std::string& name,
                     PreparedWrite& prepared,
                     uint64_t ordinal,
                     bool& mutationStarted);
};

interfaces::Values WorldState::Impl::readChildren(const std::vector<std::string>& paths) const
{
    interfaces::Values::NestedStringList children;
    children.reserve(paths.size());
    for (const auto& path : paths)
    {
        try
        {
            children.push_back(getChildren(stageId, path));
        }
        catch (const std::exception&)
        {
            throw interfaces::details::makeAbsent(
                path, interfaces::details::Absence::ePrim, "No prim at path '" + path + "'");
        }
    }
    return interfaces::Values(std::move(children));
}

std::vector<uint64_t> WorldState::Impl::resolveRowOrdinals(ovstage_query_handle_t query,
                                                           const std::vector<ovx_token_t>& attributes,
                                                           uint64_t end,
                                                           const std::vector<const ReadRow*>& rows,
                                                           uint64_t floor) const
{
    std::vector<ovx_primpath_t> prims;
    prims.reserve(rows.size());
    for (const auto* row : rows)
    {
        prims.push_back(row->prim);
    }
    std::sort(prims.begin(), prims.end());
    prims.erase(std::unique(prims.begin(), prims.end()), prims.end());
    const auto top = static_cast<int64_t>(end);
    const auto first = static_cast<int64_t>(readOldestPreserved());
    buffers->ledger.observeFloor(floor);
    const auto missable = buffers->ledger.newestMissable(first, top);
    std::vector<int64_t> newest;
    if (first <= top)
    {
        const auto changedSince =
            [&](const std::vector<ovx_primpath_t>& span, int64_t start, std::vector<ovx_primpath_t>& changed)
        { readChanged(query, attributes, end, prims.size(), span, start, changed); };
        std::vector<int64_t> recent;
        for (const auto ordinal : buffers->recentOrdinals.within(static_cast<uint64_t>(first), end))
        {
            recent.push_back(static_cast<int64_t>(ordinal));
        }
        newest = details::findNewestChanges(
            prims, first, top, static_cast<int64_t>(rows.front()->ordinal), recent, changedSince);
    }
    // Seals move the frontier during the resolution, so a read may have started below it, where the native history may
    // be coalesced or discarded. Only the prims changed at or after the frontier as it is now were told apart for sure,
    // and only the others can have changed before it. Those get the earlier of the ordinal below the frontier and
    // their column's ordinal, which OVStage reports as the column's newest change at or below the read
    // (ovstage_read_column_t::ordinal), as checkReadOrdinal() also takes it: both are at or after their change.
    const auto frontier = std::max(first, static_cast<int64_t>(readOldestPreserved()));
    const auto below = std::min(top, frontier - 1);
    std::vector<uint64_t> ordinals(rows.size());
    for (size_t index = 0; index < rows.size(); ++index)
    {
        const auto* row = rows[index];
        const auto ordinal =
            newest.empty() ? below : newest[std::lower_bound(prims.begin(), prims.end(), row->prim) - prims.begin()];
        ordinals[index] = ordinal >= frontier ?
                              isaacsim::common::ovstage::timelineOrdinal(ordinal) :
                              std::min(isaacsim::common::ovstage::timelineOrdinal(below), row->ordinal);
        // A write the reads may have missed may be newer than the change found.
        ordinals[index] =
            std::max(ordinals[index], std::min(isaacsim::common::ovstage::timelineOrdinal(missable), row->ordinal));
    }
    return ordinals;
}

void WorldState::Impl::readChanged(ovstage_query_handle_t query,
                                   const std::vector<ovx_token_t>& attributes,
                                   uint64_t end,
                                   size_t count,
                                   const std::vector<ovx_primpath_t>& span,
                                   int64_t start,
                                   std::vector<ovx_primpath_t>& changed) const
{
    std::optional<details::NativePathQuery> subset;
    if (span.size() < count)
    {
        subset.emplace(instance, span);
    }
    ovstage_ordinal_range_t range{};
    range.has_start_ordinal = true;
    range.start_ordinal = static_cast<ovstage_ordinal_t>(start);
    range.end_ordinal = static_cast<ovstage_ordinal_t>(end);
    details::RetainedRead read(instance);
    details::complete(instance,
                      ovstage_read_attributes(instance, subset ? subset->handle() : query, attributes.data(),
                                              attributes.size(), range, read.getHandleSlot()),
                      "Read world-state changes", true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    changed.clear();
    // native column: change presence
    while (const auto* group = read.next())
    {
        // A removal is a change too; a prim whose newest change removed its value has no row here.
        for (size_t row = 0; row < group->prims.count; ++row)
        {
            if (details::rowPresent(*group, row))
            {
                changed.push_back(details::primPathAt(dictionary, group->prims, row));
            }
        }
    }
    std::sort(changed.begin(), changed.end());
}

namespace
{
// Untracked ranges within the retained history beyond which reads of publication ordinals place prims with change reads
// alone.
constexpr size_t g_kMaxReadRanges = 64;
} // namespace

std::vector<uint64_t> WorldState::Impl::resolveLedgerOrdinals(ovstage_query_handle_t query,
                                                              const std::vector<ovx_token_t>& attributes,
                                                              const std::vector<uint64_t>& columns,
                                                              uint64_t floor,
                                                              uint64_t end,
                                                              const std::vector<const ReadRow*>& rows) const
{
    // The prims, sorted and each once, with their paths.
    std::vector<std::pair<ovx_primpath_t, const std::string*>> byPrim;
    byPrim.reserve(rows.size());
    for (const auto* row : rows)
    {
        byPrim.emplace_back(row->prim, &row->path);
    }
    std::sort(byPrim.begin(), byPrim.end(), [](const auto& left, const auto& right) { return left.first < right.first; });
    byPrim.erase(std::unique(byPrim.begin(), byPrim.end(),
                             [](const auto& left, const auto& right) { return left.first == right.first; }),
                 byPrim.end());
    std::vector<ovx_primpath_t> prims;
    std::vector<uint64_t> ids;
    std::vector<std::string> paths;
    prims.reserve(byPrim.size());
    ids.reserve(byPrim.size());
    paths.reserve(byPrim.size());
    for (const auto& [prim, path] : byPrim)
    {
        prims.push_back(prim);
        ids.push_back(prim.raw_id);
        paths.push_back(*path);
    }
    const auto indexOf = [&](ovx_primpath_t prim)
    { return static_cast<size_t>(std::lower_bound(prims.begin(), prims.end(), prim) - prims.begin()); };

    buffers->ledger.observeFloor(floor);
    const auto top = static_cast<int64_t>(end);
    const auto first = static_cast<int64_t>(readOldestPreserved());
    std::vector<details::UntrackedWrites> ranges;
    const auto answers = buffers->ledger.lookup(columns, ids, paths, first, top, ranges);
    // Each range costs a read, so where seals by any writer left many of them between WorldState writes, the change
    // reads alone place the prims faster, exact within the retained history unless writes they may miss lie there.
    if (ranges.size() > g_kMaxReadRanges)
    {
        return resolveRowOrdinals(query, attributes, end, rows, floor);
    }

    std::vector<int64_t> result(prims.size());
    std::vector<bool> resolved(prims.size(), false);
    std::vector<bool> bounded(prims.size(), false);
    // The oldest start of a read that found the prim unchanged: such a read is trusted only from the frontier on.
    std::vector<int64_t> missedFrom(prims.size(), std::numeric_limits<int64_t>::max());
    std::vector<ovx_primpath_t> changed;
    const auto changedSince =
        [&](const std::vector<ovx_primpath_t>& span, int64_t start, std::vector<ovx_primpath_t>& found)
    {
        readChanged(query, attributes, end, prims.size(), span, start, found);
        for (const auto prim : span)
        {
            if (!std::binary_search(found.begin(), found.end(), prim))
            {
                auto& from = missedFrom[indexOf(prim)];
                from = std::min(from, start);
            }
        }
    };
    for (size_t index = 0; index < ranges.size(); ++index)
    {
        const auto& range = ranges[index];
        // The unresolved prims that may have changed in the range after their recorded write. One read from the
        // range's start, or the frontier, finds them; a prim recorded within the range is found too, by its own write,
        // and the bisection below places its newest change.
        std::vector<ovx_primpath_t> span;
        for (size_t prim = 0; prim < prims.size(); ++prim)
        {
            if (!resolved[prim] && answers[prim].newer > index)
            {
                span.push_back(prims[prim]);
            }
        }
        if (span.empty())
        {
            continue;
        }
        const auto start = std::max(range.low, first);
        // A range before the retained history, as read at an ordinal before it, holds writes reads no longer tell;
        // one whose writes reads may miss may hold a write after any change a read finds. Either bounds the value at
        // its newest ordinal, which a change at that ordinal equals.
        if (start > range.high || range.withoutRangeHistory)
        {
            for (const auto prim : span)
            {
                const auto at = indexOf(prim);
                resolved[at] = true;
                bounded[at] = true;
                result[at] = range.high;
            }
            continue;
        }
        changedSince(span, start, changed);
        std::vector<ovx_primpath_t> hits;
        for (const auto prim : span)
        {
            const auto at = indexOf(prim);
            if (std::binary_search(changed.begin(), changed.end(), prim))
            {
                hits.push_back(prim);
                continue;
            }
            const auto after = answers[at].tracked == std::numeric_limits<int64_t>::min() ?
                                   range.low :
                                   std::max(range.low, answers[at].tracked + 1);
            // Writes before the frontier may still be the newest.
            if (after < first)
            {
                resolved[at] = true;
                bounded[at] = true;
                result[at] = first - 1;
            }
        }
        if (hits.empty())
        {
            continue;
        }
        // The newest change of each hit lies in [start, range.high].
        std::vector<int64_t> newest(hits.size(), range.high);
        if (start < range.high)
        {
            std::vector<int64_t> recent;
            for (const auto ordinal :
                 buffers->recentOrdinals.within(static_cast<uint64_t>(start), static_cast<uint64_t>(range.high)))
            {
                recent.push_back(static_cast<int64_t>(ordinal));
            }
            newest = details::findNewestChanges(hits, start, range.high, range.high, recent, changedSince);
        }
        for (size_t hit = 0; hit < hits.size(); ++hit)
        {
            const auto at = indexOf(hits[hit]);
            resolved[at] = true;
            result[at] = newest[hit];
        }
    }
    for (size_t prim = 0; prim < prims.size(); ++prim)
    {
        if (resolved[prim])
        {
            continue;
        }
        const auto& answer = answers[prim];
        if (answer.below)
        {
            bounded[prim] = true;
            result[prim] = *answer.below;
        }
        else if (answer.tracked != std::numeric_limits<int64_t>::min())
        {
            result[prim] = answer.tracked;
        }
        else
        {
            // Every value is covered once the ledger started; without an answer, only the read's ordinal bounds it.
            bounded[prim] = true;
            result[prim] = top;
        }
    }
    // Seals move the frontier during the resolution, so a read may have started below it, where the native history may
    // be coalesced or discarded; a prim found unchanged there may have changed since that start, before the frontier.
    const auto frontier = std::max(first, static_cast<int64_t>(readOldestPreserved()));
    std::vector<uint64_t> ordinals(rows.size());
    for (size_t index = 0; index < rows.size(); ++index)
    {
        const auto* row = rows[index];
        const auto prim = indexOf(row->prim);
        auto ordinal = result[prim];
        bool bound = bounded[prim];
        if (missedFrom[prim] < frontier && ordinal < frontier)
        {
            ordinal = frontier - 1;
            bound = true;
        }
        // A bound is also at most the read's ordinal and the column ordinal, which OVStage reports as the column's
        // newest change at or below the read (ovstage_read_column_t::ordinal).
        ordinals[index] = bound ? std::min({ isaacsim::common::ovstage::timelineOrdinal(ordinal),
                                             static_cast<uint64_t>(end), row->ordinal }) :
                                  isaacsim::common::ovstage::timelineOrdinal(ordinal);
    }
    return ordinals;
}

void WorldState::Impl::appendRows(const isaacsim::common::ovstage::ReadColumnView& group,
                                  std::string_view attribute,
                                  details::ReadGroupPaths& paths,
                                  std::vector<ReadRow>& rows,
                                  bool stringIds,
                                  bool withPrims) const
{
    if ((group.data.cuda_sync.stream || group.data.cuda_sync.wait_event) && group.data.tensors && group.data.tensor_count)
    {
        // Device values may still be in flight; wait for the native producer before copying them.
        auto ready = readiness.wait(group.data.tensors[0].device.device_id, group.data.cuda_sync);
        if (!ready.hasValue())
        {
            throw std::move(ready.getError());
        }
    }
    if (!details::isNumeric(group.semantic) && !details::isText(group.semantic))
    {
        throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                  "Unsupported value type for '" + std::string(attribute) + "'",
                                  { { "attribute", std::string(attribute) } } };
    }
    std::optional<DLDataType> element;
    for (size_t row = 0; row < group.prims.count; ++row)
    {
        if (!details::rowPresent(group, row))
        {
            continue;
        }
        // valueRow() validates the group's tensors before the first one is inspected.
        const auto value = details::valueRow(group, row);
        if (!element)
        {
            element = details::getElementDataType(group.data.tensors[0]);
        }
        // Prim types and applied schemas are stored as dictionary ids without a semantic.
        const bool structural = attribute == details::g_kPrimTypeAttribute || attribute == details::g_kSchemasAttribute;
        rows.push_back({ paths.copy(row), value, structural ? OVSTAGE_SEMANTIC_TOKEN_ID : group.semantic,
                         group.is_array, isaacsim::common::ovstage::timelineOrdinal(group.ordinal), *element,
                         withPrims ? paths.id(row) : OVX_INVALID_PRIMPATH, stringIds });
    }
}

std::optional<ValueLayout> WorldState::Impl::findLayout(const std::string& path, const std::string& attribute) const
{
    const auto key = std::make_pair(path, attribute);
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (const auto found = layouts.find(key); found != layouts.end())
        {
            return found->second;
        }
    }
    // Inspect the latest sealed value. Pairs written through this object are cached on write; a newer unsealed value
    // written by anyone else fails the probe, which reports a write conflict rather than guessing the layout. A value
    // found holds as of the presence generation read before the probe.
    const auto presence = buffers->ledger.presenceGeneration();
    details::NativePathQuery query(instance, buffers->names, std::vector<std::string>{ path });
    std::shared_lock<details::WriterPreferringMutex> nativeRead(buffers->nativeAccess);
    details::RetainedRead read(instance);
    const auto token = buffers->names.token(ovstage_get_path_dictionary(instance), attribute);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    try
    {
        details::complete(instance,
                          ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot()),
                          "Inspect world-state layout", true);
    }
    catch (const interfaces::Status& error)
    {
        if (error.code != interfaces::StatusCode::eOutOfRange)
        {
            throw;
        }
        throw interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                  "Attribute '" + attribute + "' at '" + path + "' has an unsealed value",
                                  { { "path", path }, { "attribute", attribute } } };
    }
    std::optional<ValueLayout> layout;
    // native column: writes lay values out by the stored layout
    while (const auto* group = read.next())
    {
        if (group->is_delete || !group->data.tensors || !group->data.tensor_count)
        {
            continue;
        }
        layout = ValueLayout{ details::getElementDataType(group->data.tensors[0]), group->semantic, group->is_array,
                              presence };
    }
    if (!layout)
    {
        // An attribute declared without a value takes the layout a value of its declared type is stored in; native
        // byte strings are byte arrays whether they hold a string or a string array.
        std::optional<details::ValueType> declared;
        try
        {
            declared = details::readDeclaredType(instance, query.handle(), attribute);
        }
        catch (const interfaces::Status& error)
        {
            if (error.code != interfaces::StatusCode::eOutOfRange)
            {
                throw;
            }
            throw interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                      "The type of attribute '" + attribute + "' at '" + path + "' is unsealed",
                                      { { "path", path }, { "attribute", attribute } } };
        }
        if (declared)
        {
            layout = ValueLayout{ declared->dtype, declared->semantic,
                                  declared->array || declared->semantic == OVSTAGE_SEMANTIC_STRING };
        }
    }
    if (layout)
    {
        std::lock_guard<std::mutex> lock(mutex);
        layoutGeneration += layouts.emplace(key, *layout).second ? 1 : 0;
    }
    return layout;
}

WorldState::Impl::CachedLayouts WorldState::Impl::cachedLayouts(CachedPaths* query,
                                                                const std::vector<std::string>& paths,
                                                                std::string_view attribute) const
{
    std::lock_guard<std::mutex> lock(mutex);
    std::optional<uint64_t> written;
    if (query)
    {
        if (const auto found = query->written.find(attribute); found != query->written.end())
        {
            written = found->second;
        }
        // A query's paths look up the same layouts until a layout changes.
        if (const auto kept = query->layouts.find(attribute);
            kept != query->layouts.end() && kept->second.first == layoutGeneration)
        {
            return { kept->second.second, written };
        }
    }
    auto found = std::make_shared<LayoutRows>(paths.size());
    for (size_t row = 0; row < paths.size(); ++row)
    {
        const auto entry = layouts.find(std::pair<std::string_view, std::string_view>(paths[row], attribute));
        if (entry != layouts.end())
        {
            (*found)[row] = entry->second;
        }
    }
    if (query)
    {
        query->layouts.insert_or_assign(std::string(attribute), std::make_pair(layoutGeneration, found));
    }
    return { found, written };
}

WorldState::WorldState(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

WorldState::~WorldState()
{
    // A simulation's run access ends with the world state it runs through.
    details::unregisterRunAccessOwner(m_impl->stageId, this);
    m_impl->clearQueries();
    if (m_impl->exclusive)
    {
        details::releaseExclusive(m_impl->stageId);
    }
}

PreparedWrite WorldState::Impl::prepareWrite(const std::vector<std::string>& list,
                                             std::string_view attribute,
                                             const interfaces::Values& values,
                                             const interfaces::Query* query) const
{
    if (attribute.empty() || attribute == details::g_kPathAttribute || attribute == s_kChildrenAttribute ||
        attribute == details::g_kParentAttribute)
    {
        throw invalid("Write attribute '" + std::string(attribute) + "' is empty or read-only");
    }
    refuseStageInputRecord({}, attribute);
    // The paths of a query never change, so what they are checked for here is checked once per query.
    auto selection = query ? findQuery(*query) : QuerySelection{};
    if (!selection.cached || !selection.cached->checked.load())
    {
        validatePaths(list);
        refuseStageInputRecord(list);
        std::vector<std::string_view> sorted(list.begin(), list.end());
        std::sort(sorted.begin(), sorted.end());
        if (std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end())
        {
            // Name the first path that repeats, in list order.
            std::set<std::string_view> unique;
            for (const auto& path : list)
            {
                if (unique.insert(path).second)
                {
                    continue;
                }
                throw interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                          "Repeated write to '" + path + "'",
                                          { { "path", path }, { "attribute", std::string(attribute) } } };
            }
        }
        if (query)
        {
            // Created only now that the paths are valid, as a native path list requires.
            selection = getQuery(*query);
            selection.cached->checked.store(true);
        }
    }
    // A single string, or a list of one string, is broadcast to every path. String-array values are not broadcast.
    // Without paths, a single string stays one row, so the row count check below rejects it.
    if (const auto* single = std::get_if<std::string>(&values.getStorage()))
    {
        return prepareWrite(
            list, attribute,
            withStorage(interfaces::Values::StringList(std::max<size_t>(list.size(), 1), *single), values), query);
    }
    if (const auto* one = std::get_if<interfaces::Values::StringList>(&values.getStorage());
        one && one->size() == 1 && list.size() > 1)
    {
        return prepareWrite(
            list, attribute, withStorage(interfaces::Values::StringList(list.size(), one->front()), values), query);
    }
    const auto declared = declaredType(values, attribute);
    if (std::holds_alternative<interfaces::Values::ArrayList>(values.getStorage()))
    {
        throw invalid("Write attribute '" + std::string(attribute) + "' does not take multi-array values");
    }
    const auto* input = std::get_if<common::array::Array>(&values.getStorage());
    // Broadcast a single value, or split flat values, to one row per path of a stored non-array numeric layout.
    // Array layouts and new attributes are not broadcast, nor is a pinned extent, which takes the float3[] points USD
    // reads.
    std::optional<common::array::Array> broadcast;
    if (input && !list.empty())
    {
        if (const auto layout = findLayout(list.front(), std::string(attribute));
            layout && !layout->array && details::isNumeric(layout->semantic) && layout->dtype.lanes &&
            !details::isPinnedExtent(attribute, { layout->dtype, layout->semantic, layout->array }))
        {
            const auto lanes = static_cast<int64_t>(layout->dtype.lanes);
            const auto count = static_cast<int64_t>(list.size());
            const auto size = static_cast<int64_t>(input->size());
            if (size == lanes)
            {
                broadcast = input->reshape(common::array::Shape{ int64_t{ 1 }, lanes })
                                .broadcastTo(common::array::Shape{ count, lanes });
            }
            else if (size == count * lanes)
            {
                broadcast = input->reshape(common::array::Shape{ count, lanes });
            }
            if (broadcast)
            {
                input = &*broadcast;
            }
        }
    }
    const auto* strings = std::get_if<interfaces::Values::StringList>(&values.getStorage());
    const auto* arrays = std::get_if<interfaces::Values::NestedStringList>(&values.getStorage());
    // Rows that are all empty carry no element type: for an existing numeric array they are zero-length rows.
    if (arrays && !list.empty() &&
        std::all_of(arrays->begin(), arrays->end(), [](const auto& row) { return row.empty(); }))
    {
        if (const auto layout = findLayout(list.front(), std::string(attribute));
            layout && layout->array && details::isNumeric(layout->semantic))
        {
            // An element type the array library cannot hold falls through to the type check below.
            if (const auto dtype = toDtype(layout->dtype))
            {
                return prepareWrite(
                    list, attribute,
                    withStorage(common::array::empty(
                                    common::array::Shape{ static_cast<int64_t>(arrays->size()), int64_t{ 0 } }, *dtype),
                                values),
                    query);
            }
        }
    }
    const size_t rowCount = input ? (input->ndim() ? static_cast<size_t>(input->shape()[0]) : 1) :
                                    (strings ? strings->size() : arrays->size());
    if (rowCount != list.size())
    {
        throw invalid("Write has " + std::to_string(rowCount) + " rows for " + std::to_string(list.size()) + " paths");
    }
    PreparedWrite prepared;
    if (list.empty())
    {
        return prepared;
    }
    {
        std::shared_lock<details::WriterPreferringMutex> nativeRead(buffers->nativeAccess);
        // Prims may be removed between a check and its write, so presence is read every time. The paths were
        // validated above, or when the query was first checked.
        const auto present = details::primsPresent(instance, buffers->names, list, selection.native.get(), true);
        for (size_t row = 0; row < list.size(); ++row)
        {
            // A write either creates a missing prim or refuses it as unsupported; this one does not create prims.
            if (!present[row])
            {
                throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                          "Creating prims by a write is not supported: no prim at path '" + list[row] +
                                              "'",
                                          {} };
            }
        }
    }
    // Group rows by their stored layout so each native write sees one layout; new pairs share one group.
    std::optional<common::array::Array> staged;
    if (input)
    {
        staged = input->toDevice(common::array::Device::Cpu()).contiguous();
        prepared.numbers = staged;
    }
    const auto inputType = staged ? common::array::toDLPackBorrowed(*staged).dtype : DLDataType{};
    const std::string name(attribute);
    // Read before the layouts, so a change of presence after it counts against this write.
    prepared.presence = buffers->ledger.presenceGeneration();
    prepared.query = selection.cached;
    const auto lookup = cachedLayouts(selection.cached.get(), list, name);
    const auto& cached = *lookup.rows;
    // This object wrote every path of the query before; if since the last change of presence, every pair holds a value.
    const auto& written = lookup.written;
    const bool queryWritten = written == prepared.presence;
    // A layout of a pair not known to hold a value is remembered again once the write gives it one. A query written
    // before keeps that its pairs hold values itself, also across this object's own clones and removals that keep
    // them (confirmPresence()), so a change of presence does not make each of its writes remember every pair again.
    prepared.layoutsKnown = std::all_of(cached.begin(), cached.end(),
                                        [&](const auto& layout)
                                        {
                                            return layout.has_value() && layout->presence != g_kUnconfirmedPresence &&
                                                   (written || layout->presence == prepared.presence);
                                        });
    for (size_t row = 0; row < list.size(); ++row)
    {
        // An uncached layout is probed here, in row order, so an earlier row's error is reported first.
        const auto layout = cached[row] ? cached[row] : findLayout(list[row], name);
        // Neither a sealed value nor a write through this object since the last change of presence shows the pair
        // holds a value: the write may add one.
        prepared.newPair = prepared.newPair || !layout || (!queryWritten && layout->presence != prepared.presence);
        if (layout && details::isNumeric(layout->semantic) != static_cast<bool>(input))
        {
            throw invalid("Write of '" + name + "' at '" + list[row] + "' does not match its stored value type");
        }
        // A pinned extent takes the float points USD reads, converted to its stored doubles below.
        const bool pinned =
            layout && input && details::isPinnedExtent(name, { layout->dtype, layout->semantic, layout->array });
        // A pinned extent takes floating-point points of either precision; other layouts keep their element type.
        if (layout && input && (pinned ? inputType.code != kDLFloat : !sameElementType(layout->dtype, inputType)))
        {
            throw invalid("Write of '" + name + "' at '" + list[row] + "' does not match its stored element type");
        }
        if (layout && !input && !details::isText(layout->semantic))
        {
            throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                      "Unsupported value type for '" + name + "' at '" + list[row] + "'",
                                      { { "path", list[row] }, { "attribute", name } } };
        }
        if (layout && declared)
        {
            const details::ValueType stored = pinned ?
                                                  details::pinnedExtentType() :
                                                  details::ValueType{ layout->dtype, layout->semantic, layout->array };
            if (!acceptsDeclared(stored, *declared))
            {
                throw invalid("Write of '" + name + "' at '" + list[row] + "' declares type '" + *values.getTypeName() +
                              "', which does not match its stored type");
            }
        }
        // A new attribute takes its declared type; otherwise text stores byte strings and numbers keep their shape.
        // Existing attributes keep their semantic.
        const auto semantic =
            layout ? layout->semantic :
                     (declared ? declared->semantic : (input ? OVSTAGE_SEMANTIC_NONE : OVSTAGE_SEMANTIC_STRING));
        const bool arrayValue =
            !input && (semantic == OVSTAGE_SEMANTIC_STRING ? arrays != nullptr :
                                                             (layout ? layout->array : declared && declared->array));
        const std::tuple<bool, uint16_t, bool, int, bool, bool> key{ layout.has_value(),
                                                                     layout ? layout->dtype.lanes : uint16_t{ 0 },
                                                                     layout ? layout->array : false,
                                                                     static_cast<int>(semantic),
                                                                     arrayValue,
                                                                     pinned };
        auto& group = prepared.groups[key];
        group.indices.push_back(static_cast<uint32_t>(row));
        group.semantic = semantic;
        group.arrayValue = arrayValue;
        group.pinnedExtent = pinned;
        if (layout && input)
        {
            group.layout = details::NumericWriteLayout{ layout->dtype.lanes, layout->array, layout->semantic };
        }
        else if (declared && input)
        {
            group.layout = details::NumericWriteLayout{ declared->dtype.lanes, declared->array, declared->semantic };
        }
    }
    std::optional<common::array::Array> pinnedRows;
    for (auto& [key, group] : prepared.groups)
    {
        if (group.indices.size() != list.size())
        {
            group.paths.reserve(group.indices.size());
            for (const auto index : group.indices)
            {
                group.paths.push_back(list[index]);
            }
        }
        if (!input)
        {
            auto text = details::TextWriteRows::create(
                ovstage_get_path_dictionary(instance), values, group.indices, group.semantic, group.arrayValue);
            if (!text.hasValue())
            {
                throw std::move(text.getError());
            }
            group.text = std::move(text.getValue());
            continue;
        }
        if (group.pinnedExtent && !pinnedRows)
        {
            pinnedRows = details::storePinnedExtent(*staged, list.size());
        }
        auto rows =
            details::NumericWriteRows::create(group.pinnedExtent ? *pinnedRows : *staged, list.size(), group.layout);
        if (!rows.hasValue())
        {
            throw std::move(rows.getError());
        }
        group.rows = std::move(rows.getValue());
        if (group.indices.size() != list.size())
        {
            auto selected = group.rows->selectRows(group.indices);
            if (!selected.hasValue())
            {
                throw std::move(selected.getError());
            }
        }
    }
    return prepared;
}

void WorldState::Impl::commitWrite(const interfaces::Query& paths,
                                   const std::vector<std::string>& list,
                                   const std::string& name,
                                   PreparedWrite& prepared,
                                   uint64_t ordinal,
                                   bool& mutationStarted)
{
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const ovx_token_or_string_t nameArgument{ buffers->names.token(dictionary, name), {} };
    const auto stored = details::storedAttributeName(name);
    const auto column = buffers->names.token(dictionary, stored).raw_id;
    // Recorded before any native row may exist, so a seal covering a partial write still counts it.
    buffers->ledger.recordClassifiedBreaks(ordinal, writeBreaks(stored, prepared.newPair), prepared.presence);
    const auto& schemaColumns = isaacsim::common::ovstage::g_kAppliedSchemaAttributes;
    if (stored == details::g_kPrimTypeAttribute ||
        std::find(schemaColumns.begin(), schemaColumns.end(), stored) != schemaColumns.end())
    {
        // A prim's type or applied schemas may change.
        details::raiseStructureWatermark(*buffers, ordinal);
    }
    std::unique_lock<details::WriterPreferringMutex> nativeWrite(buffers->nativeAccess);
    for (auto& [key, group] : prepared.groups)
    {
        const bool whole = group.indices.size() == list.size();
        const auto native = whole ? getQuery(paths).native : nullptr;
        auto subset = native ? std::unique_ptr<details::NativePathQuery>{} :
                               std::make_unique<details::NativePathQuery>(instance, buffers->names, group.paths);
        const auto handle = native ? native->handle() : subset->handle();
        const auto operation =
            ovstage_write_attribute(instance, handle, nameArgument, ordinal,
                                    group.rows ? group.rows->data() : group.text->data(), OVSTAGE_PRIM_MODE_UPSERT);
        details::check(operation.status, "Submit world-state write");
        // Native rows may exist from here on, even if a later step fails, so they are recorded before it completes.
        mutationStarted = true;
        const auto& written = native ? native->ids() : subset->ids();
        std::vector<uint64_t> prims;
        prims.reserve(written.size());
        for (const auto prim : written)
        {
            prims.push_back(prim.raw_id);
        }
        buffers->ledger.recordWrites(column, prims, ordinal);
        details::complete(instance, operation, "Complete world-state write");
    }
    buffers->recentOrdinals.record(ordinal);
    nativeWrite.unlock();
    {
        std::lock_guard<std::mutex> lock(mutex);
        std::lock_guard<std::mutex> typeLock(buffers->typeMutex);
        for (const auto& [key, group] : prepared.groups)
        {
            // Remember the written layout, so a later write before the floor is advanced needs no probe.
            const auto data = group.rows ? group.rows->data() : group.text->data();
            // Match what findLayout() would probe, so cached and probed paths group together.
            const ValueLayout layout{ data.tensors[0].dtype, data.semantic, data.is_array, prepared.presence };
            const bool textArray = group.semantic == OVSTAGE_SEMANTIC_STRING && group.arrayValue;
            // Rows whose layout is remembered keep it, and no row of a value other than a string array is recorded as
            // one while none is.
            if (prepared.layoutsKnown && !textArray && buffers->textArrays.empty())
            {
                continue;
            }
            for (const auto index : group.indices)
            {
                const auto& path = list[index];
                auto [entry, added] = layouts.emplace(std::make_pair(path, name), layout);
                if (!added && entry->second.presence != prepared.presence)
                {
                    // The pair holds a value now, so a later write of it is no first value.
                    entry->second = layout;
                    added = true;
                }
                layoutGeneration += added ? 1 : 0;
                if (textArray)
                {
                    buffers->textArrays.insert_or_assign({ path, name }, ordinal);
                }
                else
                {
                    buffers->textArrays.erase({ path, name });
                }
            }
        }
        if (prepared.query)
        {
            // Every path holds a value now, until the presence generation changes.
            prepared.query->written.insert_or_assign(name, prepared.presence);
        }
    }
    // A later start-time population keeps what this wrote: see details::noteWritten() and noteSchemaEdits().
    details::noteWritten(stageId, list, name);
    if (std::find(schemaColumns.begin(), schemaColumns.end(), name) != schemaColumns.end())
    {
        details::noteSchemaEdits(stageId, list);
    }
    // Recorded after the locks above: publishJournals() holds the journal mutex while it writes natively.
    if (journal && prepared.numbers && (stored == g_kStoredLocalMatrix || stored == g_kStoredResetXformStack))
    {
        recordJournal(list, stored, *prepared.numbers, ordinal);
    }
}

void WorldState::Impl::recordJournal(const std::vector<std::string>& list,
                                     std::string_view stored,
                                     const common::array::Array& numbers,
                                     uint64_t ordinal)
{
    const auto ids = buffers->names.paths(ovstage_get_path_dictionary(instance), list);
    const DLTensor tensor = common::array::toDLPackBorrowed(numbers);
    size_t count = tensor.dtype.lanes;
    for (int32_t axis = 0; axis < tensor.ndim; ++axis)
    {
        count *= static_cast<size_t>(tensor.shape[axis]);
    }
    const auto* bytes = static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset;
    std::lock_guard<std::mutex> lock(journalMutex);
    auto& written = journal->pending[ordinal];
    if (stored == g_kStoredResetXformStack)
    {
        // One flag per prim, stored as a byte; the flags take effect when their ordinal is sealed.
        if (tensor.dtype.bits != 8 || count != ids.size())
        {
            written.poses.invalidate();
            return;
        }
        for (size_t row = 0; row < ids.size(); ++row)
        {
            written.resets.emplace_back(std::in_place_index<0>, ids[row], bytes[row] != 0);
        }
        return;
    }
    // A transform is a row-major 4-by-4 double matrix per prim.
    if (tensor.dtype.code != kDLFloat || tensor.dtype.bits != 64 || count != ids.size() * 16)
    {
        written.poses.invalidate();
        return;
    }
    written.poses.add(ids.data(), reinterpret_cast<const double*>(bytes), ids.size());
}

void WorldState::Impl::publishJournals(uint64_t ordinal)
{
    std::lock_guard<std::mutex> lock(journalMutex);
    if (journal->pending.empty() || journal->pending.begin()->first > ordinal)
    {
        return;
    }
    // Ordinals another writer has sealed are past journaling; their resets still apply.
    auto floor = readFloor();
    for (auto entry = journal->pending.begin(); entry != journal->pending.end() && entry->first <= ordinal;
         entry = journal->pending.erase(entry))
    {
        const uint64_t at = entry->first;
        auto& written = entry->second;
        for (const auto& change : written.resets)
        {
            if (const auto* reset = std::get_if<0>(&change))
            {
                if (reset->second)
                {
                    journal->resets.insert_or_assign(reset->first, at);
                }
                else
                {
                    journal->resets.erase(reset->first);
                }
                continue;
            }
            // A prim defined again at a removed path does not reset its stack until this object writes that again.
            const auto& root = std::get<1>(change);
            auto* dictionary = ovstage_get_path_dictionary(instance);
            for (auto reset = journal->resets.begin(); reset != journal->resets.end();)
            {
                const auto path = buffers->names.path(dictionary, reset->first);
                const bool removed =
                    path.compare(0, root.size(), root) == 0 && (path.size() == root.size() || path[root.size()] == '/');
                reset = removed ? journal->resets.erase(reset) : std::next(reset);
            }
        }
        // A renderer takes a journal's poses as each prim's local transform under a reset stack, so a journal lists
        // the written prims for which this object last wrote a true reset, unless any WorldState object wrote that
        // reset since: it may have cleared it, and the pose is then no world. Other written transforms stay ordinary
        // writes, which a renderer takes from the stage.
        std::vector<uint64_t> writtenPrims;
        writtenPrims.reserve(written.poses.entries.size());
        for (const auto& pose : written.poses.entries)
        {
            writtenPrims.push_back(pose.primPath);
        }
        const auto resetWrites = buffers->ledger.readNewestWrites(
            buffers->names.token(ovstage_get_path_dictionary(instance), g_kStoredResetXformStack).raw_id, writtenPrims);
        std::vector<size_t> kept;
        kept.reserve(writtenPrims.size());
        for (size_t row = 0; row < writtenPrims.size(); ++row)
        {
            const auto reset = journal->resets.find(ovx_primpath_t{ writtenPrims[row] });
            if (reset != journal->resets.end() && resetWrites[row] <= static_cast<int64_t>(reset->second))
            {
                kept.push_back(row);
            }
        }
        // A journal of every written prim takes the recorded batch as it is.
        const bool complete = kept.size() == writtenPrims.size();
        common::ovstage::TransformJournalBatch batch;
        batch.valid = written.poses.valid;
        std::vector<uint64_t> prims;
        if (complete)
        {
            batch.entries = std::move(written.poses.entries);
        }
        else
        {
            batch.entries.reserve(kept.size());
            prims.reserve(kept.size());
            for (const auto row : kept)
            {
                batch.entries.push_back(written.poses.entries[row]);
                prims.push_back(writtenPrims[row]);
            }
            std::sort(prims.begin(), prims.end());
        }
        std::sort(writtenPrims.begin(), writtenPrims.end());
        if (complete)
        {
            prims = writtenPrims;
        }
        // An ordinal that wrote a prim twice gets no journal, whether or not the journal would list the prim.
        const bool valid = at > floor && batch.valid && !prims.empty() &&
                           std::adjacent_find(writtenPrims.begin(), writtenPrims.end()) == writtenPrims.end();
        if (!valid)
        {
            journal->writer.breakChain();
            continue;
        }
        // A renderer may skip the journals of a chain, so every journal of one names the same prims.
        if (prims != journal->lastPrims)
        {
            journal->writer.breakChain();
        }
        std::string failure;
        bool published = false;
        // A journal replaces poses; one written while the journal prim may be missing, as before this object's first
        // or after anything may have removed it, creates the prim. The pose break is recorded for every journal: one
        // that leaves out a written transform must keep it, since that transform is in no journal.
        const auto presence = buffers->ledger.presenceGeneration();
        buffers->ledger.recordClassifiedBreaks(
            at, journal->presence == presence ? details::g_kPoseBreaks : details::g_kStructureBreaks, presence);
        {
            std::unique_lock<details::WriterPreferringMutex> nativeWrite(buffers->nativeAccess);
            published = journal->writer.publish(instance, batch, at - 1, at, &failure);
        }
        if (!published)
        {
            journal->writer.breakChain();
            // Another writer may have sealed the ordinal since the floor was read.
            floor = readFloor();
            if (at <= floor)
            {
                continue;
            }
            journal->pending.erase(entry);
            throw interfaces::Status{ interfaces::StatusCode::eInternalError,
                                      "Writing the transform journal at ordinal " + std::to_string(at) +
                                          " failed: " + failure,
                                      {} };
        }
        journal->writer.advance(at - 1, at);
        journal->presence = presence;
        buffers->recentOrdinals.record(at);
        auto* dictionary = ovstage_get_path_dictionary(instance);
        buffers->ledger.recordWrites(
            buffers->names.token(dictionary, isaacsim::common::ovstage::g_kTransformJournalAttribute).raw_id,
            { buffers->names.paths(dictionary, { isaacsim::common::ovstage::g_kTransformJournalPrimPath }).front().raw_id },
            at);
        journal->lastPrims = std::move(prims);
    }
}

std::vector<const ReadRow*> WorldState::Impl::changeOrder(const std::string& attribute,
                                                          const std::vector<ReadRow>& rows) const
{
    std::vector<ovx_primpath_t> prims;
    prims.reserve(rows.size());
    for (const auto& row : rows)
    {
        prims.push_back(row.prim);
    }
    std::vector<uint32_t> order;
    {
        std::lock_guard<std::mutex> lock(changeOrderMutex);
        if (const auto kept = changeOrders.find(attribute); kept != changeOrders.end() && kept->second.first == prims)
        {
            order = kept->second.second;
        }
    }
    if (order.size() != rows.size())
    {
        order.resize(rows.size());
        for (uint32_t index = 0; index < order.size(); ++index)
        {
            order[index] = index;
        }
        std::stable_sort(order.begin(), order.end(),
                         [&](uint32_t left, uint32_t right) { return rows[left].path < rows[right].path; });
        std::lock_guard<std::mutex> lock(changeOrderMutex);
        changeOrders.insert_or_assign(attribute, std::make_pair(std::move(prims), order));
    }
    std::vector<const ReadRow*> ordered;
    ordered.reserve(order.size());
    for (const auto index : order)
    {
        ordered.push_back(&rows[index]);
    }
    return ordered;
}

interfaces::Result<std::unique_ptr<WorldState>> WorldState::create(int64_t stageId)
{
    ovstage_instance_t* instance = nullptr;
    auto buffers = details::getArrayStore(stageId, &instance);
    if (!instance || !buffers)
    {
        return interfaces::Unexpected(invalid("Stage " + std::to_string(stageId) + " is not open"));
    }
    auto impl = std::make_unique<Impl>();
    impl->stageId = stageId;
    impl->buffers = std::move(buffers);
    impl->instance = instance;
    return std::unique_ptr<WorldState>(new WorldState(std::move(impl)));
}

int64_t WorldState::getStageId() const noexcept
{
    return m_impl->stageId;
}

namespace
{
const details::ArrayStore::Entry& sealedArraySample(const std::vector<details::ArrayStore::Entry>& history,
                                                    uint64_t ordinal)
{
    const auto sample = std::find_if(history.rbegin(), history.rend(),
                                     [&](const auto& entry) { return !entry.canceled && entry.ordinal <= ordinal; });
    if (sample == history.rend())
    {
        throw interfaces::Status{ interfaces::StatusCode::eOutOfRange, "No retained buffer at the requested ordinal", {} };
    }
    if (!sample->value)
    {
        throw interfaces::Status{ interfaces::StatusCode::eNotFound, "Runtime buffer publication was released", {} };
    }
    return *sample;
}

/** @brief Drop histories of removed prims once their removal is sealed; the caller holds the store mutex. */
void pruneRemovals(details::ArrayStore& store, uint64_t floor, std::vector<interfaces::Values::ArrayList>& released)
{
    for (auto removal = store.removals.begin(); removal != store.removals.end();)
    {
        if (removal->second > floor)
        {
            ++removal;
            continue;
        }
        for (auto it = store.entries.lower_bound({ removal->first, std::string() });
             it != store.entries.end() && it->first.first == removal->first;)
        {
            auto& history = it->second;
            for (auto entry = history.begin(); entry != history.end();)
            {
                if (entry->ordinal >= removal->second)
                {
                    ++entry;
                    continue;
                }
                if (entry->value)
                {
                    released.push_back(std::move(*entry->value));
                }
                entry = history.erase(entry);
            }
            it = history.empty() ? store.entries.erase(it) : std::next(it);
        }
        removal = store.removals.erase(removal);
    }
}

interfaces::Values combineArrays(const std::vector<interfaces::Values::ArrayList>& rows)
{
    if (rows.empty())
    {
        return interfaces::Values(interfaces::Values::ArrayList{});
    }
    if (rows.size() == 1)
    {
        return interfaces::Values(rows.front());
    }
    interfaces::Values::ArrayList result;
    for (size_t column = 0; column < rows.front().size(); ++column)
    {
        const auto& first = rows.front()[column];
        auto shape = first.shape().shape();
        shape[0] = static_cast<int64_t>(rows.size());
        auto combined = common::array::empty(common::array::Shape(shape), first.dtype(), first.device());
        for (size_t index = 0; index < rows.size(); ++index)
        {
            if (rows[index].size() != rows.front().size() || rows[index][column].shape() != first.shape() ||
                rows[index][column].dtype() != first.dtype() || rows[index][column].device() != first.device())
            {
                throw invalid("Read mixes incompatible multi-array values");
            }
            combined.at(static_cast<int64_t>(index)).set(rows[index][column].reshape(first.shape()).at(0));
        }
        result.push_back(combined.asReadOnly());
    }
    return interfaces::Values(std::move(result));
}
}

interfaces::Result<interfaces::Values> WorldState::read(const interfaces::Query& paths,
                                                        std::string_view attribute,
                                                        uint64_t ordinal,
                                                        std::vector<uint64_t>* publicationOrdinals) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.read");

    m_impl->refreshLayouts();
    if (publicationOrdinals)
    {
        publicationOrdinals->clear();
    }
    try
    {
        using interfaces::details::QueryAccess;
        auto valid = QueryAccess::validateStructure(paths);
        if (!valid)
        {
            return interfaces::Unexpected(valid.getError());
        }
        for (const auto& predicate : QueryAccess::predicates(paths))
        {
            if (predicate.operation == interfaces::details::QueryOperation::eIn &&
                predicate.attribute == details::g_kPathAttribute)
            {
                validatePaths(std::get<std::vector<std::string>>(predicate.operand));
            }
        }
        const auto* explicitPaths = QueryAccess::pathList(paths);
        if (!explicitPaths && attribute != details::g_kPathAttribute)
        {
            auto selected = read(paths, details::g_kPathAttribute, ordinal);
            if (!selected)
            {
                return interfaces::Unexpected(selected.getError());
            }
            const auto& selectedPaths = std::get<interfaces::Values::StringList>(selected.getValue().getStorage());
            return read(interfaces::PrimPaths(selectedPaths), attribute, ordinal, publicationOrdinals);
        }
        std::vector<std::string> list = explicitPaths ? *explicitPaths : std::vector<std::string>{};
        if (attribute.empty())
        {
            throw invalid("Read attribute must not be empty");
        }
        validatePaths(list);
        auto floor = getWriteFloor();
        if (!floor.hasValue())
        {
            return interfaces::Unexpected(std::move(floor.getError()));
        }
        if (ordinal > floor.getValue())
        {
            throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                      "Read ordinal " + std::to_string(ordinal) + " is above the write floor " +
                                          std::to_string(floor.getValue()),
                                      { { "ordinal", static_cast<int64_t>(ordinal) } } };
        }
        if (explicitPaths && attribute == s_kChildrenAttribute)
        {
            if (publicationOrdinals)
            {
                publicationOrdinals->assign(list.size(), ordinal);
            }
            std::shared_lock<details::WriterPreferringMutex> nativeRead(m_impl->buffers->nativeAccess);
            return m_impl->readChildren(list);
        }
        if (explicitPaths && list.empty())
        {
            return attribute == details::g_kPathAttribute ?
                       interfaces::Values(interfaces::Values::StringList{}) :
                       interfaces::Values(common::array::empty(common::array::Shape{ 0 }));
        }

        // Protect the token snapshot and its retained storage together. Ordinary
        // attributes never acquire this lock. Pruned arrays are released after the lock.
        details::ReleasedArrays pruned;
        std::unique_lock<std::mutex> bufferLock(m_impl->buffers->mutex, std::defer_lock);
        const auto attributes = std::atomic_load(&m_impl->buffers->attributes);
        if (attributes->find(attribute) != attributes->end())
        {
            bufferLock.lock();
            pruneRemovals(*m_impl->buffers, floor.getValue(), pruned);
            bool retained = false;
            for (const auto& path : list)
            {
                retained |= m_impl->buffers->entries.count({ path, std::string(attribute) }) != 0;
            }
            if (!retained)
            {
                bufferLock.unlock();
            }
        }
        auto* instance = m_impl->instance;
        auto* dictionary = ovstage_get_path_dictionary(instance);
        const auto native = explicitPaths ? m_impl->getQuery(paths).native : nullptr;
        auto predicate = native ? std::unique_ptr<details::NativePathQuery>{} :
                                  std::make_unique<details::NativePathQuery>(instance, paths);
        const auto handle = native ? native->handle() : predicate->handle();
        std::shared_lock<details::WriterPreferringMutex> nativeRead(m_impl->buffers->nativeAccess);
        // Prim types of a selection by applied schemas are read through this query; the read that borrows it is
        // declared after it, so the read is released first.
        std::unique_ptr<details::NativePathQuery> candidateQuery;
        std::optional<details::RetainedRead> read(std::in_place, instance);
        const auto token = m_impl->buffers->names.token(
            dictionary, attribute == details::g_kPathAttribute || attribute == s_kChildrenAttribute ?
                            details::g_kPrimTypeAttribute :
                            attribute);
        ovstage_ordinal_range_t range{};
        uint64_t tokenOrdinal = ordinal;
        if (bufferLock.owns_lock())
        {
            for (const auto& path : list)
            {
                const auto found = m_impl->buffers->entries.find({ path, std::string(attribute) });
                if (found != m_impl->buffers->entries.end())
                {
                    for (const auto& entry : found->second)
                    {
                        tokenOrdinal = std::max(tokenOrdinal, entry.ordinal);
                    }
                }
                // An unsealed removal hides the native token just like an unsealed publication.
                if (const auto removal = m_impl->buffers->removals.find(path); removal != m_impl->buffers->removals.end())
                {
                    tokenOrdinal = std::max(tokenOrdinal, removal->second);
                }
            }
        }
        if (tokenOrdinal > floor.getValue())
        {
            // A pending native token makes the attribute unreadable in OVStage.
            // Its sealed predecessor is still available in our retained history.
            std::vector<interfaces::Values::ArrayList> result;
            if (publicationOrdinals)
            {
                publicationOrdinals->clear();
            }
            for (const auto& path : list)
            {
                const auto found = m_impl->buffers->entries.find({ path, std::string(attribute) });
                if (found == m_impl->buffers->entries.end())
                {
                    return interfaces::Unexpected(absentValue(instance, m_impl->buffers->names, list, native.get(),
                                                              path, attribute, "Runtime buffer has no publication"));
                }
                const auto& sample = sealedArraySample(found->second, ordinal);
                result.push_back(*sample.value);
                if (publicationOrdinals)
                {
                    publicationOrdinals->push_back(sample.ordinal);
                }
            }
            // The rows share their retained storage; copying them must not block publishers.
            read.reset();
            nativeRead.unlock();
            bufferLock.unlock();
            return combineArrays(result);
        }
        std::vector<ReadRow> rows;
        // Applied schemas merge two native columns, so their rows own their tokens; the rows borrow them.
        std::map<std::string, AppliedSchemaRow> applied;
        const auto schemas = explicitPaths ? SchemaPredicates{} : schemaPredicates(instance, paths);
        std::vector<std::string> candidates;
        if (attribute == details::g_kSchemasAttribute)
        {
            applied = readAppliedSchemas(instance, handle, tokenOrdinal);
            for (const auto& [path, schemas] : applied)
            {
                rows.push_back(schemaRow(path, schemas));
            }
        }
        else
        {
            // A selection by applied schemas reads prim types only for the prims it selects, and only for type
            // predicates.
            auto typeHandle = handle;
            bool readTypes = true;
            if (schemas.present)
            {
                candidates = selectBySchemas(instance, handle, schemas.operands);
                readTypes = schemas.types && !candidates.empty();
                if (readTypes)
                {
                    candidateQuery = std::make_unique<details::NativePathQuery>(instance, candidates);
                    typeHandle = candidateQuery->handle();
                }
            }
            if (readTypes)
            {
                // OVStage retains only the latest native token. Validate that token, then
                // resolve the requested sealed sample from the buffer history below.
                range.end_ordinal = tokenOrdinal;
                details::complete(instance,
                                  ovstage_read_attributes(instance, typeHandle, &token, 1, range, read->getHandleSlot()),
                                  "Read world-state values", true);
                details::DeclaredNames declaredNames(dictionary);
                // presented column: rows go through appendRows()
                while (const auto* group = read->next())
                {
                    details::checkReadOrdinal(group->ordinal, tokenOrdinal, attribute);
                    if (group->is_delete)
                    {
                        continue;
                    }
                    details::ReadGroupPaths groupPaths(dictionary, m_impl->buffers->names, group->prims, false);
                    m_impl->appendRows(*group, attribute, groupPaths, rows,
                                       details::presentedView(*group, declaredNames).stringIds,
                                       publicationOrdinals != nullptr);
                }
            }
        }
        std::unordered_map<std::string_view, size_t> byPath;
        for (size_t index = 0; index < rows.size(); ++index)
        {
            byPath.emplace(rows[index].path, index);
        }
        if (!explicitPaths)
        {
            using interfaces::details::QueryOperation;
            const auto& predicates = QueryAccess::predicates(paths);
            // Prims without a type, which the prim type read omits, can still hold applied schemas.
            if (!schemas.present)
            {
                for (const auto& row : rows)
                {
                    candidates.push_back(row.path);
                }
            }
            for (auto& path : candidates)
            {
                const auto found = byPath.find(path);
                bool matched = true;
                for (const auto& predicate : predicates)
                {
                    const auto& name = predicate.attribute;
                    if (predicate.operation != QueryOperation::eContains ||
                        (name != details::g_kPrimTypeAttribute && name != details::g_kPrimTypeHierarchyAttribute))
                    {
                        continue;
                    }
                    // A prim without a type, or with the untyped prim type, matches no type predicate.
                    if (found == byPath.end())
                    {
                        matched = false;
                        break;
                    }
                    const auto& row = rows[found->second];
                    const auto& operand = std::get<std::vector<std::string>>(predicate.operand).front();
                    const auto type = std::get<std::string>(
                        details::decodeTextRow(dictionary, row.tensor, OVSTAGE_SEMANTIC_TOKEN_ID, false, row.path));
                    if (type == details::g_kUntypedSentinel)
                    {
                        matched = false;
                        break;
                    }
                    if (name == details::g_kPrimTypeAttribute)
                    {
                        matched = type.find(operand) != std::string::npos;
                    }
                    else
                    {
                        matched = isA(m_impl->stageId, row.path, operand);
                    }
                    if (!matched)
                    {
                        break;
                    }
                }
                if (matched)
                {
                    list.push_back(std::move(path));
                }
            }
            // A selection reports paths, which need no attribute row.
            if (publicationOrdinals)
            {
                publicationOrdinals->assign(list.size(), ordinal);
            }
            return interfaces::Values(list);
        }
        std::vector<const ReadRow*> ordered;
        ordered.reserve(list.size());
        for (const auto& path : list)
        {
            const auto found = byPath.find(path);
            // The root always exists, though it holds no prim type.
            if (found == byPath.end() && attribute == details::g_kPathAttribute && path == "/")
            {
                ordered.push_back(nullptr);
                continue;
            }
            if (found == byPath.end())
            {
                return interfaces::Unexpected(
                    absentValue(instance, m_impl->buffers->names, list, native.get(), path, attribute,
                                "No value for attribute '" + std::string(attribute) + "' at path '" + path + "'"));
            }
            ordered.push_back(&rows[found->second]);
        }
        if (publicationOrdinals)
        {
            if (attribute == details::g_kPathAttribute || attribute == s_kChildrenAttribute ||
                attribute == details::g_kParentAttribute)
            {
                // OVStage derives these attributes on demand and records no changes of them.
                publicationOrdinals->assign(ordered.size(), ordinal);
            }
            else if (bufferLock.owns_lock())
            {
                // Retained multi-arrays report the ordinal of the sample read below.
                for (const auto* row : ordered)
                {
                    publicationOrdinals->push_back(row->ordinal);
                }
            }
            else
            {
                // A native column reports one ordinal for all its rows; find each prim's own.
                std::vector<ovx_token_t> columns{ token };
                if (attribute == details::g_kSchemasAttribute)
                {
                    std::array<ovx_token_t, 2> schemaColumns{};
                    details::checkDictionary(
                        dictionary, isaacsim::common::ovstage::internAppliedSchemaAttributes(dictionary, schemaColumns));
                    columns.assign(schemaColumns.begin(), schemaColumns.end());
                }
                // OVStage derives some columns at seals, which no writer's record covers.
                const auto stored = details::storedAttributeName(attribute);
                if (details::isDerivedColumn(stored))
                {
                    *publicationOrdinals =
                        m_impl->resolveRowOrdinals(handle, columns, ordinal, ordered, floor.getValue());
                }
                else
                {
                    std::vector<uint64_t> ledgerColumns;
                    for (const auto column : columns)
                    {
                        ledgerColumns.push_back(column.raw_id);
                    }
                    if (attribute != details::g_kSchemasAttribute)
                    {
                        ledgerColumns = { m_impl->buffers->names.token(dictionary, stored).raw_id };
                    }
                    std::sort(ledgerColumns.begin(), ledgerColumns.end());
                    *publicationOrdinals = m_impl->resolveLedgerOrdinals(
                        handle, columns, ledgerColumns, floor.getValue(), ordinal, ordered);
                }
            }
        }
        if (attribute == details::g_kPathAttribute)
        {
            return interfaces::Values(list);
        }
        if (attribute == s_kChildrenAttribute)
        {
            return m_impl->readChildren(list);
        }
        if (list.empty())
        {
            return interfaces::Values(interfaces::Values::StringList{});
        }
        const std::string name(attribute);
        if (details::isNumeric(ordered.front()->semantic) && bufferLock.owns_lock())
        {
            std::vector<DLTensor> tensors;
            tensors.reserve(ordered.size());
            for (const auto* row : ordered)
            {
                tensors.push_back(row->tensor);
            }
            bool anyBuffer = false;
            for (const auto& path : list)
            {
                anyBuffer |= m_impl->buffers->entries.count({ path, name }) != 0;
            }
            if (anyBuffer)
            {
                for (const auto& tensor : tensors)
                {
                    if (tensor.dtype.code != kDLInt || tensor.dtype.bits != 64 || tensor.dtype.lanes != 1)
                    {
                        throw invalid("Runtime buffer token must use int64 storage");
                    }
                }
                const auto tokens = details::copyNumericRows(tensors, attribute)
                                        .reshape({ static_cast<int64_t>(list.size()) })
                                        .get<std::vector<int64_t>>();
                if (tokens.size() != list.size())
                {
                    throw invalid("Invalid runtime buffer attribute");
                }
                std::vector<interfaces::Values::ArrayList> result;
                for (size_t index = 0; index < list.size(); ++index)
                {
                    const auto found = m_impl->buffers->entries.find({ list[index], name });
                    if (found == m_impl->buffers->entries.end())
                    {
                        return interfaces::Unexpected(absentValue(instance, m_impl->buffers->names, list, native.get(),
                                                                  list[index], name, "Runtime buffer has no publication"));
                    }
                    const auto& history = found->second;
                    const auto sample = std::find_if(history.begin(), history.end(),
                                                     [&](const auto& entry)
                                                     { return entry.sequence == static_cast<uint64_t>(tokens[index]); });
                    if (sample == history.end())
                    {
                        if (!history.empty() && static_cast<uint64_t>(tokens[index]) < history.front().sequence)
                        {
                            throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                                      "Runtime buffer publication was replaced",
                                                      {} };
                        }
                        throw invalid("Runtime buffer token does not match its attribute");
                    }
                    if (!sample->value && !sample->canceled)
                    {
                        return interfaces::Unexpected(absentValue(instance, m_impl->buffers->names, list, native.get(),
                                                                  list[index], name,
                                                                  "Runtime buffer publication was released"));
                    }
                    const auto& sealed = sealedArraySample(history, ordinal);
                    result.push_back(*sealed.value);
                    if (publicationOrdinals)
                    {
                        (*publicationOrdinals)[index] = sealed.ordinal;
                    }
                }
                // The rows share their retained storage; copying them must not block publishers. Release the
                // native read first: OVStage rejects a write that overlaps an outstanding read.
                read.reset();
                nativeRead.unlock();
                bufferLock.unlock();
                return combineArrays(result);
            }
        }
        return convertRows(ordered, name, textArrayRows(ordered, name, *m_impl->buffers), dictionary);
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure());
    }
}

interfaces::Result<std::vector<AttributeRows>> WorldState::readAttributes(const std::vector<std::string>& paths,
                                                                          const std::vector<std::string>& attributes,
                                                                          uint64_t ordinal,
                                                                          std::optional<uint64_t> changedAfter) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.readAttributes");
    return _readAttributes(paths, attributes, ordinal, changedAfter, nullptr);
}

namespace
{
/**
 * @brief The prims a read selects: explicit paths as given; filters select their prims as read() does, by current
 * membership for HAS and applied-schema predicates, so only the values, not that membership, come from the sealed state
 * at the ordinal.
 */
interfaces::Result<std::vector<std::string>> selectPaths(const WorldState& state,
                                                         const interfaces::Query& paths,
                                                         uint64_t ordinal)
{
    if (const auto* explicitPaths = interfaces::details::QueryAccess::pathList(paths))
    {
        return *explicitPaths;
    }
    auto listed = state.read(paths, details::g_kPathAttribute, ordinal);
    if (!listed)
    {
        if (interfaces::details::isAbsent(listed.getError()))
        {
            return std::vector<std::string>{}; // the filters select no prim
        }
        return interfaces::Unexpected(listed.getError());
    }
    return std::move(std::get<interfaces::Values::StringList>(listed.getValue().getStorage()));
}
} // namespace

interfaces::Result<std::vector<AttributeArrays>> WorldState::readAttributeArrays(
    const interfaces::Query& paths, const std::vector<std::string>& attributes, uint64_t ordinal) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.readAttributeArrays");
    auto selected = selectPaths(*this, paths, ordinal);
    if (!selected)
    {
        return interfaces::Unexpected(std::move(selected.getError()));
    }
    std::vector<AttributeArrays> arrays;
    if (auto done = _readAttributes(selected.getValue(), attributes, ordinal, std::nullopt, &arrays); !done)
    {
        return interfaces::Unexpected(done.getError());
    }
    return arrays;
}

interfaces::Result<interfaces::AttributeTable> WorldState::readTable(const interfaces::Query& paths,
                                                                     const std::vector<std::string>& attributes,
                                                                     uint64_t ordinal) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.readTable");
    auto selection = selectPaths(*this, paths, ordinal);
    if (!selection)
    {
        return interfaces::Unexpected(std::move(selection.getError()));
    }
    auto& selected = selection.getValue();
    std::vector<AttributeArrays> arrays;
    if (auto done = _readAttributes(selected, attributes, ordinal, std::nullopt, &arrays); !done)
    {
        return interfaces::Unexpected(done.getError());
    }
    // Each column lists its rows in selection order, so one forward pass places them; a column that does not falls
    // back to a lookup by path.
    std::unordered_map<std::string_view, size_t> rowOf;
    const auto rowIndex = [&](const std::string& path) -> std::optional<size_t>
    {
        if (rowOf.empty())
        {
            for (size_t row = 0; row < selected.size(); ++row)
            {
                rowOf.emplace(selected[row], row);
            }
        }
        const auto found = rowOf.find(path);
        return found == rowOf.end() ? std::nullopt : std::optional<size_t>(found->second);
    };
    interfaces::AttributeTable table;
    table.columns.reserve(arrays.size());
    for (auto& column : arrays)
    {
        interfaces::AttributeColumn out{ std::move(column.attribute),
                                         std::vector<std::optional<common::array::Array>>(selected.size()),
                                         std::move(column.typeName) };
        size_t next = 0;
        for (size_t index = 0; index < column.paths.size(); ++index)
        {
            while (next < selected.size() && selected[next] != column.paths[index])
            {
                ++next;
            }
            const auto row = next < selected.size() ? std::optional<size_t>(next++) : rowIndex(column.paths[index]);
            if (!row)
            {
                return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                                                  "The read returned prim '" + column.paths[index] +
                                                                      "', which it was not asked for",
                                                                  {} });
            }
            out.rows[*row] = std::move(column.rows[index]);
        }
        table.columns.push_back(std::move(out));
    }
    table.paths = std::move(selected);
    return table;
}


namespace
{
/** @brief Elements a copy of a row holds: the extents of its tensor, with lanes as a trailing axis. */
int64_t rowElements(const DLTensor& tensor)
{
    int64_t elements = tensor.dtype.lanes;
    for (int32_t axis = 0; axis < tensor.ndim; ++axis)
    {
        elements *= tensor.shape[axis];
    }
    return elements;
}

/**
 * @brief Read the types and applied schemas of explicit prims in one native read, as getTypeName() and
 * getAppliedSchemas() give them for each prim alone.
 * @details A prim's applied schemas are those its `usd-schemas` row lists, then those its authored-name row lists that
 * the first does not, each once, the order a read of the prim alone gives them in. A prim with two rows in one column,
 * a row of an unexpected layout or prim, and a name the dictionary cannot resolve give no value, so the caller asks the
 * stage functions instead.
 * @param[in] instance Native stage instance.
 * @param[in] names Name table of the stage.
 * @param[in] query Native query of the prims.
 * @param[in] position Row of each prim path.
 * @return The prims' structure, or no value.
 * @throws interfaces::Status If the native read fails.
 */
std::optional<PrimStructure> readPrimStructure(ovstage_instance_t* instance,
                                               details::NameTable& names,
                                               const details::NativePathQuery& query,
                                               const std::unordered_map<std::string_view, size_t>& position)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.readPrimStructure");
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const auto& schemaColumns = isaacsim::common::ovstage::g_kAppliedSchemaAttributes;
    const std::array<ovx_token_t, 3> tokens{ names.token(dictionary, details::g_kPrimTypeAttribute),
                                             names.token(dictionary, schemaColumns[0]),
                                             names.token(dictionary, schemaColumns[1]) };
    std::vector<std::optional<ovx_token_t>> types(position.size());
    std::vector<std::array<std::optional<std::vector<ovx_token_t>>, 2>> schemas(position.size());
    {
        details::RetainedRead read(instance);
        ovstage_ordinal_range_t range{};
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        details::complete(
            instance,
            ovstage_read_attributes(instance, query.handle(), tokens.data(), tokens.size(), range, read.getHandleSlot()),
            "Read current prim structure", true);
        // native column: prim structure
        while (const auto* nativeGroup = read.nextGroup())
        {
            details::ReadGroupPaths groupPaths(dictionary, names, nativeGroup->prims, nativeGroup->column_count > 1);
            for (size_t column = 0; column < nativeGroup->column_count; ++column)
            {
                // native column: prim structure
                const auto group = isaacsim::common::ovstage::readColumnView(*nativeGroup, nativeGroup->columns[column]);
                const auto role =
                    static_cast<size_t>(std::find(tokens.begin(), tokens.end(), group.attribute) - tokens.begin());
                if (role == tokens.size())
                {
                    return std::nullopt;
                }
                for (size_t row = 0; row < group.prims.count; ++row)
                {
                    if (!details::rowPresent(group, row))
                    {
                        continue;
                    }
                    const auto at = position.find(groupPaths.get(row));
                    if (at == position.end())
                    {
                        return std::nullopt;
                    }
                    if (role != 0)
                    {
                        // A removed set lists no schema, as the getter merges it.
                        auto& listed = schemas[at->second][role - 1];
                        if (listed)
                        {
                            return std::nullopt;
                        }
                        listed.emplace();
                        isaacsim::common::ovstage::forEachAppliedSchema(
                            group, row, [&](ovx_token_t schema) { listed->push_back(schema); });
                        continue;
                    }
                    // The getter skips a removed type, as a prim without one.
                    if (group.is_delete)
                    {
                        continue;
                    }
                    // The layout the getter reads a type from: one id, or an array of ids whose first it reads.
                    const auto value = details::valueRow(group, row);
                    if (types[at->second] || value.dtype.code != kDLUInt || value.dtype.bits != 64 ||
                        value.dtype.lanes != 1 || !value.data ||
                        (group.is_array ? value.ndim != 1 || value.shape[0] < 1 : value.ndim != 0))
                    {
                        return std::nullopt;
                    }
                    types[at->second] = ovx_token_t{ *static_cast<const uint64_t*>(value.data) };
                }
            }
        }
    }
    // Names are resolved once each, after the read's groups are released.
    std::unordered_map<ovx_token_t, std::optional<std::string>> resolved;
    const auto resolve = [&](ovx_token_t token) -> const std::optional<std::string>&
    {
        auto [entry, inserted] = resolved.emplace(token, std::nullopt);
        if (inserted)
        {
            ovx_string_t text{};
            if (token.raw_id != 0)
            {
                const auto result = path_dictionary_get_strings_from_tokens(dictionary, &token, 1, &text);
                if (result.status != OVX_API_SUCCESS)
                {
                    path_dictionary_release_error(dictionary, result.error);
                }
                else if (text.ptr)
                {
                    entry->second.emplace(text.ptr, text.length);
                }
            }
        }
        return entry->second;
    };
    // A read of several prims returns the two schema columns in groups of their own, in no promised order, so the
    // columns are kept apart and merged as getAppliedSchemas() merges its read of one prim: that read returns both in
    // one group, in the order asked, `usd-schemas` first (test "A prim's two applied-schema columns read alone come in
    // one group in the order asked, which the table's structure merges as the getter does" in CurrentColumns.cpp).
    const auto merge =
        [](const std::optional<std::vector<ovx_token_t>>& first, const std::optional<std::vector<ovx_token_t>>& second)
    {
        std::vector<ovx_token_t> merged;
        for (const auto* listed : { &first, &second })
        {
            if (!*listed)
            {
                continue;
            }
            for (const auto schema : **listed)
            {
                if (std::find(merged.begin(), merged.end(), schema) == merged.end())
                {
                    merged.push_back(schema);
                }
            }
        }
        return merged;
    };
    PrimStructure structure;
    structure.types.resize(position.size());
    structure.applied.resize(position.size());
    for (size_t prim = 0; prim < position.size(); ++prim)
    {
        if (types[prim])
        {
            const auto& type = resolve(*types[prim]);
            if (!type)
            {
                return std::nullopt;
            }
            structure.types[prim] = *type == details::g_kUntypedSentinel ? std::string() : *type;
        }
        for (const auto schema : merge(schemas[prim][0], schemas[prim][1]))
        {
            const auto& name = resolve(schema);
            if (!name)
            {
                return std::nullopt;
            }
            structure.applied[prim].push_back(*name);
        }
    }
    return structure;
}
} // namespace

std::optional<CurrentTable> WorldState::readCurrentColumns(const std::vector<std::string>& paths,
                                                           const std::vector<std::string>& attributes,
                                                           bool structure) const
{
    return _readCurrentColumns(paths, attributes, structure, true, nullptr);
}

std::optional<CurrentTable> WorldState::_readCurrentColumns(const std::vector<std::string>& paths,
                                                            const std::vector<std::string>& attributes,
                                                            bool structure,
                                                            bool keepSelection,
                                                            size_t* copiedColumns) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.readCurrentColumns");
    if (paths.empty() || attributes.empty())
    {
        return std::nullopt;
    }
    try
    {
        validatePaths(paths);
        std::unordered_map<std::string_view, size_t> position;
        for (size_t index = 0; index < paths.size(); ++index)
        {
            if (paths[index] == "/" || !position.emplace(paths[index], index).second)
            {
                return std::nullopt;
            }
        }
        std::unordered_map<std::string_view, size_t> byName;
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            const std::string_view name = attributes[index];
            // Structural names are generated or merged from several native columns, and `*` selects names.
            if (name.empty() || name.substr(0, 4) == "usd-" || name.find('*') != std::string_view::npos ||
                !byName.emplace(name, index).second)
            {
                return std::nullopt;
            }
        }
        // Each value is read with its type record, which declares the type of a prim that holds no value yet; a
        // requested name that is another's record would be read in two roles. The paths tell the prims that exist.
        auto* instance = m_impl->instance;
        auto* dictionary = ovstage_get_path_dictionary(instance);
        auto& names = m_impl->buffers->names;
        enum class Role
        {
            eValue,
            eRecord,
            ePresence
        };
        std::vector<ovx_token_t> tokens;
        std::unordered_map<ovx_token_t, std::pair<size_t, Role>> byToken;
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            tokens.push_back(names.token(dictionary, attributes[index]));
            byToken.emplace(tokens.back(), std::make_pair(index, Role::eValue));
        }
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            if (!details::hasTypeRecord(attributes[index]))
            {
                continue;
            }
            const auto record = details::typeRecordName(attributes[index]);
            if (byName.count(record))
            {
                return std::nullopt;
            }
            tokens.push_back(names.token(dictionary, record));
            byToken.emplace(tokens.back(), std::make_pair(index, Role::eRecord));
        }
        tokens.push_back(names.token(dictionary, details::g_kPathAttribute));
        byToken.emplace(tokens.back(), std::make_pair(size_t{ 0 }, Role::ePresence));
        // The native selection of a list read before is reused. Declared before the native access, so that a query
        // this read evicts, or holds last, is released after it.
        auto& selections = m_impl->buffers->selections;
        std::vector<std::shared_ptr<const details::NativePathQuery>> evicted;
        auto selection = keepSelection ? selections.find(paths) : nullptr;
        if (!selection)
        {
            selection = std::make_shared<const details::NativePathQuery>(instance, names, paths);
            if (keepSelection)
            {
                evicted = selections.insert(paths, selection);
            }
        }
        const auto& native = *selection;
        std::shared_lock<details::WriterPreferringMutex> nativeRead(m_impl->buffers->nativeAccess);
        // Checked under native access: a first multi-array publication names its attribute before it stores the
        // native sequence token, which would otherwise read as a number.
        const auto retained = std::atomic_load(&m_impl->buffers->attributes);
        if (std::any_of(
                attributes.begin(), attributes.end(), [&](const std::string& name) { return retained->count(name); }))
        {
            return std::nullopt;
        }
        details::RetainedRead read(instance);
        ovstage_ordinal_range_t range{};
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        details::complete(instance,
                          ovstage_read_attributes(
                              instance, native.handle(), tokens.data(), tokens.size(), range, read.getHandleSlot()),
                          "Read current attributes", true);
        std::vector<std::vector<ReadRow>> rows(attributes.size());
        std::vector<std::vector<bool>> declared(attributes.size(), std::vector<bool>(paths.size(), false));
        std::vector<bool> present(paths.size(), false);
        details::DeclaredNames declaredNames(dictionary);
        // presented column: the fast path declines declared strings
        while (const auto* nativeGroup = read.nextGroup())
        {
            details::ReadGroupPaths groupPaths(dictionary, names, nativeGroup->prims, nativeGroup->column_count > 1);
            for (size_t column = 0; column < nativeGroup->column_count; ++column)
            {
                // presented column: rows go through appendRows()
                const auto group = isaacsim::common::ovstage::readColumnView(*nativeGroup, nativeGroup->columns[column]);
                const auto found = byToken.find(group.attribute);
                if (found == byToken.end())
                {
                    return std::nullopt;
                }
                const auto [index, role] = found->second;
                if (group.is_delete)
                {
                    continue; // a removed value or record, as a stage read finds none
                }
                if (role != Role::eValue)
                {
                    // Each existing prim has one path row; a record row marks a declared type.
                    for (size_t row = 0; row < group.prims.count; ++row)
                    {
                        if (details::rowPresent(group, row))
                        {
                            const auto at = position.find(groupPaths.get(row));
                            if (at == position.end())
                            {
                                return std::nullopt;
                            }
                            if (role == Role::ePresence)
                            {
                                present[at->second] = true;
                            }
                            else
                            {
                                declared[index][at->second] = true;
                            }
                        }
                    }
                    continue;
                }
                // A declared string's ids are text, which the slower route refuses as a table holds no text.
                if (!details::readsAsStored(group) || details::presentedView(group, declaredNames).stringIds)
                {
                    return std::nullopt;
                }
                m_impl->appendRows(group, attributes[index], groupPaths, rows[index], false);
            }
        }
        if (std::find(present.begin(), present.end(), false) != present.end())
        {
            return std::nullopt;
        }
        // Every decline the read's layout tells is decided before any value is copied: the rows' prims, declared
        // types without a value, and each row's element count.
        std::vector<std::vector<const ReadRow*>> ordered(attributes.size(), std::vector<const ReadRow*>(paths.size()));
        bool emptyRow = false;
        std::map<std::vector<std::string>, std::unique_ptr<const details::NativePathQuery>> aloneQueries;
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            for (const auto& row : rows[index])
            {
                const auto at = position.find(row.path);
                if (at == position.end() || ordered[index][at->second])
                {
                    return std::nullopt;
                }
                const auto elements = rowElements(row.tensor);
                const int64_t lanes = row.element.lanes;
                // A pinned extent, six doubles presented as two points, is a fixed value of six lanes.
                if (row.array ? elements % lanes != 0 : elements != lanes)
                {
                    return std::nullopt;
                }
                ordered[index][at->second] = &row;
            }
            std::vector<std::string> rowless;
            for (size_t path = 0; path < paths.size(); ++path)
            {
                // A prim that only declares the type reads as that type with no value.
                if (!ordered[index][path] && declared[index][path])
                {
                    return std::nullopt;
                }
                if (!ordered[index][path])
                {
                    rowless.push_back(paths[path]);
                }
            }
            // A native read that returns several layouts can leave a stored row out. Read alone, the prims without a
            // row give it, so the read declines if any does; otherwise they hold no value, as a stage read finds.
            if (!rowless.empty())
            {
                emptyRow = true;
                // Columns with the same prims without a row share one native query, and the selection when it is all.
                const details::NativePathQuery* alone = &native;
                if (rowless.size() != paths.size())
                {
                    auto& query = aloneQueries[rowless];
                    if (!query)
                    {
                        query = std::make_unique<const details::NativePathQuery>(instance, names, rowless);
                    }
                    alone = query.get();
                }
                details::RetainedRead again(instance);
                ovstage_ordinal_range_t range{};
                range.end_ordinal = OVSTAGE_ORDINAL_MAX;
                details::complete(
                    instance,
                    ovstage_read_attributes(instance, alone->handle(), &tokens[index], 1, range, again.getHandleSlot()),
                    "Read current attributes", true);
                // native column: prim presence
                while (const auto* group = again.nextGroup())
                {
                    for (size_t column = 0; column < group->column_count; ++column)
                    {
                        // native column: prim presence
                        const auto view = isaacsim::common::ovstage::readColumnView(*group, group->columns[column]);
                        for (size_t row = 0; !view.is_delete && row < view.prims.count; ++row)
                        {
                            if (details::rowPresent(view, row))
                            {
                                return std::nullopt;
                            }
                        }
                    }
                }
            }
        }
        CurrentTable table;
        if (structure && emptyRow)
        {
            table.structure = readPrimStructure(instance, names, native, position);
        }
        table.columns.resize(attributes.size());
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            auto& output = table.columns[index];
            output.attribute = attributes[index];
            output.rows.resize(paths.size());
            output.typeNames.resize(paths.size());
            std::vector<size_t> held;
            std::vector<const ReadRow*> stored;
            for (size_t path = 0; path < paths.size(); ++path)
            {
                if (ordered[index][path])
                {
                    held.push_back(path);
                    stored.push_back(ordered[index][path]);
                }
            }
            if (stored.empty())
            {
                continue;
            }
            const PresentedRows presented(stored, attributes[index]);
            std::vector<DLTensor> tensors;
            tensors.reserve(stored.size());
            for (const auto* row : presented.rows())
            {
                tensors.push_back(row->tensor);
            }
            auto arrays = details::copyNumericRowArrays(tensors, attributes[index]);
            if (copiedColumns)
            {
                ++*copiedColumns;
            }
            for (size_t row = 0; row < held.size(); ++row)
            {
                const auto* presentedRow = presented.rows()[row];
                const int64_t lanes = presentedRow->element.lanes;
                const auto size = static_cast<int64_t>(arrays[row].size());
                // A stage read gives a fixed value as one element of its components, and an array as rows of them.
                output.rows[held[row]] =
                    arrays[row].reshape(presentedRow->array ? common::array::Shape({ size / lanes, lanes }) :
                                                              common::array::Shape({ lanes }));
                output.typeNames[held[row]] =
                    details::usdValueTypeName({ presentedRow->element, presentedRow->semantic, presentedRow->array })
                        .value_or("");
            }
        }
        return table;
    }
    catch (...)
    {
        return std::nullopt;
    }
}

interfaces::Result<std::vector<AttributeRows>> WorldState::_readAttributes(const std::vector<std::string>& paths,
                                                                           const std::vector<std::string>& attributes,
                                                                           uint64_t ordinal,
                                                                           std::optional<uint64_t> changedAfter,
                                                                           std::vector<AttributeArrays>* arrays) const
{
    m_impl->refreshLayouts();
    try
    {
        validatePaths(paths);
        std::unordered_map<std::string_view, size_t> position;
        for (size_t index = 0; index < paths.size(); ++index)
        {
            if (!position.emplace(paths[index], index).second)
            {
                throw invalid("Path '" + paths[index] + "' is repeated");
            }
        }
        const auto retained = std::atomic_load(&m_impl->buffers->attributes);
        std::unordered_map<std::string_view, size_t> byName;
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            const auto& name = attributes[index];
            if (name.empty() || !byName.emplace(name, index).second)
            {
                throw invalid("Attribute '" + name + "' is empty or repeated");
            }
            if (name == details::g_kPathAttribute || name == s_kChildrenAttribute || retained->count(name))
            {
                throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                          "Multi-attribute reads do not support attribute '" + name + "'",
                                          { { "attribute", name } } };
            }
        }
        auto floor = getWriteFloor();
        if (!floor)
        {
            return interfaces::Unexpected(std::move(floor.getError()));
        }
        if (ordinal > floor.getValue())
        {
            throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                      "Read ordinal " + std::to_string(ordinal) + " is above the write floor " +
                                          std::to_string(floor.getValue()),
                                      { { "ordinal", static_cast<int64_t>(ordinal) } } };
        }
        if (changedAfter && *changedAfter >= ordinal)
        {
            throw invalid("A change range must end above its start");
        }
        // Named reads below the retention frontier can succeed while omitting removals, so refuse them instead.
        const auto checkRetained = [&]
        {
            if (changedAfter && *changedAfter + 1 < m_impl->readOldestPreserved())
            {
                throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                          "Changes after ordinal " + std::to_string(*changedAfter) +
                                              " are no longer retained",
                                          { { "ordinal", static_cast<int64_t>(*changedAfter) } } };
            }
        };
        checkRetained();
        std::vector<AttributeRows> results(attributes.size());
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            results[index].attribute = attributes[index];
        }
        if (arrays)
        {
            arrays->assign(attributes.size(), AttributeArrays{});
            for (size_t index = 0; index < attributes.size(); ++index)
            {
                (*arrays)[index].attribute = attributes[index];
            }
        }
        if (paths.empty() || attributes.empty())
        {
            return results;
        }
        auto* instance = m_impl->instance;
        auto* dictionary = ovstage_get_path_dictionary(instance);
        const interfaces::Query query(paths);
        const auto native = m_impl->getQuery(query).native;
        // Applied schemas merge two native columns, which their own reader does.
        const auto schemaIndex = byName.find(details::g_kSchemasAttribute);
        const bool mergeSchemas = schemaIndex != byName.end();
        std::vector<ovx_token_t> tokens;
        std::unordered_map<ovx_token_t, size_t> byToken;
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            if (mergeSchemas && index == schemaIndex->second)
            {
                continue;
            }
            tokens.push_back(m_impl->buffers->names.token(dictionary, attributes[index]));
            byToken.emplace(tokens.back(), index);
        }
        ovstage_ordinal_range_t range{};
        range.end_ordinal = ordinal;
        if (changedAfter)
        {
            range.has_start_ordinal = true;
            range.start_ordinal = *changedAfter + 1;
        }
        std::shared_lock<details::WriterPreferringMutex> nativeRead(m_impl->buffers->nativeAccess);
        std::vector<std::vector<ReadRow>> rows(attributes.size());
        // The schema rows borrow their tokens from these sets.
        std::map<std::string, AppliedSchemaRow> applied;
        if (mergeSchemas)
        {
            if (changedAfter)
            {
                // A change of either column changes the union, which is read whole for the changed prims.
                const auto changed = changedSchemaPrims(instance, native->handle(), range);
                if (!changed.empty())
                {
                    const details::NativePathQuery changedQuery(instance, changed);
                    applied = readAppliedSchemas(instance, changedQuery.handle(), ordinal);
                }
                for (const auto& path : changed)
                {
                    if (!applied.count(path))
                    {
                        results[schemaIndex->second].removedFrom.push_back(path);
                    }
                }
            }
            else
            {
                applied = readAppliedSchemas(instance, native->handle(), ordinal);
            }
            for (const auto& [path, schemas] : applied)
            {
                rows[schemaIndex->second].push_back(schemaRow(path, schemas));
            }
        }
        details::RetainedRead read(instance);
        if (!tokens.empty())
        {
            details::complete(instance,
                              ovstage_read_attributes(instance, native->handle(), tokens.data(), tokens.size(), range,
                                                      read.getHandleSlot()),
                              "Read world-state attributes", true);
        }
        details::DeclaredNames declaredNames(dictionary);
        // presented column: rows go through appendRows()
        while (const auto* nativeGroup = tokens.empty() ? nullptr : read.nextGroup())
        {
            details::ReadGroupPaths groupPaths(
                dictionary, m_impl->buffers->names, nativeGroup->prims, nativeGroup->column_count > 1);
            for (size_t column = 0; column < nativeGroup->column_count; ++column)
            {
                // presented column: rows go through appendRows()
                const auto group = isaacsim::common::ovstage::readColumnView(*nativeGroup, nativeGroup->columns[column]);
                const auto found = byToken.find(group.attribute);
                if (found == byToken.end())
                {
                    throw interfaces::Status{ interfaces::StatusCode::eInternalError,
                                              "A multi-attribute read returned an attribute it did not request",
                                              {} };
                }
                const auto index = found->second;
                details::checkReadOrdinal(group.ordinal, ordinal, attributes[index]);
                if (group.is_delete)
                {
                    for (size_t row = 0; row < group.prims.count; ++row)
                    {
                        results[index].removedFrom.push_back(groupPaths.get(row));
                    }
                    continue;
                }
                m_impl->appendRows(group, attributes[index], groupPaths, rows[index],
                                   details::presentedView(group, declaredNames).stringIds);
            }
        }
        // The frontier may have passed the range while the read ran. Retention advancing after the read completed
        // also refuses it, which is conservative.
        checkRetained();
        // Order each attribute's rows as the paths selected them.
        for (size_t index = 0; index < attributes.size(); ++index)
        {
            std::vector<const ReadRow*> ordered;
            ordered.reserve(rows[index].size());
            for (const auto& row : rows[index])
            {
                ordered.push_back(&row);
            }
            std::sort(ordered.begin(), ordered.end(),
                      [&](const ReadRow* a, const ReadRow* b) { return position.at(a->path) < position.at(b->path); });
            auto& result = results[index];
            if (arrays)
            {
                // Each row keeps its own shape: copied alone, it is one array with a leading axis of one.
                auto& output = (*arrays)[index];
                if (!ordered.empty())
                {
                    PresentedRows presented(ordered, attributes[index]);
                    std::vector<DLTensor> tensors;
                    tensors.reserve(presented.rows().size());
                    output.paths.reserve(presented.rows().size());
                    output.publicationOrdinals.reserve(presented.rows().size());
                    for (const auto* row : presented.rows())
                    {
                        if (!details::isNumeric(row->semantic) || row->stringIds)
                        {
                            throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                                      "Array reads do not support text attribute '" +
                                                          attributes[index] + "'",
                                                      { { "attribute", attributes[index] } } };
                        }
                        tensors.push_back(row->tensor);
                        output.paths.push_back(row->path);
                        output.publicationOrdinals.push_back(row->ordinal);
                    }
                    // Rows of one shape share one copy; a scalar row is one element, as read() returns for a scalar.
                    output.rows = details::copyNumericRowArrays(tensors, attributes[index]);
                    output.typeName = sharedTypeName(presented.rows(), std::vector<bool>(ordered.size(), false));
                }
                continue;
            }
            for (const auto* row : ordered)
            {
                result.paths.push_back(row->path);
                result.publicationOrdinals.push_back(row->ordinal);
            }
            result.values = ordered.empty() ?
                                interfaces::Values(interfaces::Values::StringList{}) :
                                convertRows(ordered, attributes[index],
                                            textArrayRows(ordered, attributes[index], *m_impl->buffers), dictionary);
            // A replaced attribute reports the end of its old value and the new value; it still exists.
            auto& removed = result.removedFrom;
            std::sort(removed.begin(), removed.end(),
                      [&](const std::string& a, const std::string& b) { return position.at(a) < position.at(b); });
            removed.erase(std::unique(removed.begin(), removed.end()), removed.end());
            if (!removed.empty())
            {
                const std::set<std::string_view> present(result.paths.begin(), result.paths.end());
                removed.erase(std::remove_if(removed.begin(), removed.end(),
                                             [&](const std::string& path) { return present.count(path) != 0; }),
                              removed.end());
            }
        }
        return results;
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure());
    }
}

interfaces::Result<std::vector<std::string>> readPhysicsBodyPaths(const WorldState& state, uint64_t ordinal)
{
    interfaces::Query bodies;
    bodies.contains(details::g_kSchemasAttribute, "PhysicsRigidBodyAPI");
    auto listed = state.read(bodies, details::g_kPathAttribute, ordinal);
    if (!listed)
    {
        return interfaces::Unexpected(listed.getError());
    }
    auto paths = std::move(std::get<interfaces::Values::StringList>(listed.getValue().getStorage()));
    std::sort(paths.begin(), paths.end());
    return paths;
}

interfaces::Result<std::vector<std::string>> readEnabledPhysicsBodyPaths(const WorldState& state, uint64_t ordinal)
{
    auto bodies = readPhysicsBodyPaths(state, ordinal);
    if (!bodies || bodies.getValue().empty())
    {
        return bodies;
    }
    const auto everyBody = [&](const std::string& reason)
    {
        static const common::logging::Logger s_kLogger("isaacsim.usd.ovstage");
        ISAACSIM_LOG_WARNING(
            s_kLogger, "Every physics body counts as enabled, as their physics:rigidBodyEnabled {}", reason);
        return bodies;
    };
    auto flags = state.readAttributes(bodies.getValue(), { "physics:rigidBodyEnabled" }, ordinal);
    if (!flags)
    {
        return everyBody("cannot be read: " + flags.getError().message);
    }
    const auto& rows = flags.getValue().front();
    if (rows.paths.empty())
    {
        return bodies; // no body holds the flag, so every body is enabled
    }
    const auto* values = std::get_if<array::Array>(&rows.values.getStorage());
    if (!values || values->dtype() != array::Dtype::Bool())
    {
        return everyBody("is not boolean");
    }
    // An array flag reads as more than one value per body.
    if (values->shape() != array::Shape{ static_cast<int64_t>(rows.paths.size()) })
    {
        return everyBody("is not one value per body");
    }
    const auto enabled = values->get<std::vector<bool>>();
    std::set<std::string> disabled;
    for (std::size_t row = 0; row < rows.paths.size(); ++row)
    {
        if (!enabled[row])
        {
            disabled.insert(rows.paths[row]);
        }
    }
    auto& paths = bodies.getValue();
    paths.erase(
        std::remove_if(paths.begin(), paths.end(), [&](const std::string& path) { return disabled.count(path) > 0; }),
        paths.end());
    return bodies;
}

interfaces::Result<std::vector<AttributeRows>> WorldState::readChanges(
    uint64_t after,
    uint64_t through,
    const std::vector<std::string>& skip,
    const std::optional<std::vector<std::string>>& attributes) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.readChanges");
    m_impl->refreshLayouts();
    try
    {
        if (after >= through)
        {
            throw invalid("A change range must end above its start");
        }
        auto floor = getWriteFloor();
        if (!floor)
        {
            return interfaces::Unexpected(std::move(floor.getError()));
        }
        if (through > floor.getValue())
        {
            throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                      "Read ordinal " + std::to_string(through) + " is above the write floor " +
                                          std::to_string(floor.getValue()),
                                      { { "ordinal", static_cast<int64_t>(through) } } };
        }
        const auto checkRetained = [&]
        {
            if (after + 1 < m_impl->readOldestPreserved())
            {
                throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                          "Changes after ordinal " + std::to_string(after) + " are no longer retained",
                                          { { "ordinal", static_cast<int64_t>(after) } } };
            }
        };
        checkRetained();
        auto* instance = m_impl->instance;
        auto* dictionary = ovstage_get_path_dictionary(instance);
        // A query without predicates selects every prim; the `*` selector every attribute that is not hidden, or the
        // caller names the attributes that can have changed.
        const details::NativePathQuery everyPrim(instance, interfaces::Query());
        std::vector<ovx_token_t> selectors;
        if (attributes)
        {
            selectors.reserve(attributes->size());
            for (const auto& name : *attributes)
            {
                if (name.empty() || name.find('*') != std::string::npos)
                {
                    throw invalid("Attribute name '" + name + "' is empty or selects by pattern");
                }
                selectors.push_back(m_impl->buffers->names.token(dictionary, name));
            }
            if (selectors.empty())
            {
                return std::vector<AttributeRows>{};
            }
        }
        else
        {
            selectors.push_back(details::internToken(instance, "*"));
        }
        ovstage_ordinal_range_t range{};
        range.end_ordinal = through;
        range.has_start_ordinal = true;
        range.start_ordinal = after + 1;
        const auto retained = std::atomic_load(&m_impl->buffers->attributes);
        // Skipped attributes are told apart by token, before a group's name or values are converted.
        std::set<ovx_token_t> skipped;
        for (const auto& name : skip)
        {
            skipped.insert(m_impl->buffers->names.token(dictionary, name));
        }
        std::map<std::string, std::vector<ReadRow>> rows;
        std::map<std::string, std::vector<std::string>> removed;
        // The rows borrow the read's native values, so the read stays open until they are converted.
        std::shared_lock<details::WriterPreferringMutex> nativeRead(m_impl->buffers->nativeAccess);
        details::RetainedRead read(instance);
        details::complete(instance,
                          ovstage_read_attributes(instance, everyPrim.handle(), selectors.data(), selectors.size(),
                                                  range, read.getHandleSlot()),
                          "Read world-state changes", true);
        details::DeclaredNames declaredNames(dictionary);
        // presented column: change rows go through appendRows()
        while (const auto* nativeGroup = read.nextGroup())
        {
            details::ReadGroupPaths groupPaths(
                dictionary, m_impl->buffers->names, nativeGroup->prims, nativeGroup->column_count > 1);
            for (size_t column = 0; column < nativeGroup->column_count; ++column)
            {
                // presented column: change rows go through appendRows()
                const auto group = isaacsim::common::ovstage::readColumnView(*nativeGroup, nativeGroup->columns[column]);
                if (skipped.count(group.attribute))
                {
                    continue;
                }
                auto name = details::resolveToken(dictionary, group.attribute);
                if (retained->count(name))
                {
                    continue;
                }
                details::checkReadOrdinal(group.ordinal, through, name);
                if (group.is_delete)
                {
                    for (size_t row = 0; row < group.prims.count; ++row)
                    {
                        removed[name].push_back(groupPaths.get(row));
                    }
                    continue;
                }
                m_impl->appendRows(
                    group, name, groupPaths, rows[name], details::presentedView(group, declaredNames).stringIds, true);
            }
        }
        // The frontier may have passed the range while the read ran, so the read may have missed removals.
        checkRetained();
        std::set<std::string> names;
        for (const auto& [name, unused] : rows)
        {
            names.insert(name);
        }
        for (const auto& [name, unused] : removed)
        {
            names.insert(name);
        }
        std::vector<AttributeRows> results;
        for (const auto& name : names)
        {
            AttributeRows result;
            result.attribute = name;
            const auto ordered = m_impl->changeOrder(name, rows[name]);
            for (const auto* row : ordered)
            {
                result.paths.push_back(row->path);
                result.publicationOrdinals.push_back(row->ordinal);
            }
            result.values = ordered.empty() ?
                                interfaces::Values(interfaces::Values::StringList{}) :
                                convertRows(ordered, name, textArrayRows(ordered, name, *m_impl->buffers), dictionary);
            // A replaced attribute reports the end of its old value and the new value; it still exists.
            if (auto& removedHere = removed[name]; !removedHere.empty())
            {
                const std::set<std::string_view> present(result.paths.begin(), result.paths.end());
                for (auto& path : removedHere)
                {
                    if (present.count(path) == 0)
                    {
                        result.removedFrom.push_back(std::move(path));
                    }
                }
            }
            std::sort(result.removedFrom.begin(), result.removedFrom.end());
            result.removedFrom.erase(
                std::unique(result.removedFrom.begin(), result.removedFrom.end()), result.removedFrom.end());
            results.push_back(std::move(result));
        }
        return results;
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure());
    }
}

std::string_view WorldState::getStoredAttributeName(std::string_view attribute) noexcept
{
    return details::storedAttributeName(attribute);
}

interfaces::Result<void> WorldState::writeAttributes(const std::vector<AttributeWrite>& writes, uint64_t ordinal)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.writeAttributes");

    m_impl->refreshLayouts();
    bool mutationStarted = false;
    try
    {
        const auto retained = std::atomic_load(&m_impl->buffers->attributes);
        const auto checkedSelection = m_impl->matchingWriteSelection(writes);
        std::set<std::pair<std::string_view, std::string_view>> pairs;
        for (const auto& entry : writes)
        {
            if (std::holds_alternative<interfaces::Values::ArrayList>(entry.values.getStorage()) ||
                retained->count(entry.attribute))
            {
                throw interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                          "Multi-attribute writes do not support multi-array attribute '" +
                                              entry.attribute + "'",
                                          { { "attribute", entry.attribute } } };
            }
            // Pair uniqueness depends only on the ordered selection. Current values and layouts are checked below.
            if (!checkedSelection)
            {
                for (const auto& path : entry.paths)
                {
                    if (!pairs.emplace(path, getStoredAttributeName(entry.attribute)).second)
                    {
                        throw interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                                  "Repeated write of '" + entry.attribute + "' at '" + path + "'",
                                                  { { "path", path }, { "attribute", entry.attribute } } };
                    }
                }
            }
        }
        // Validate and convert every write before storing any.
        std::vector<PreparedWrite> prepared;
        std::vector<interfaces::Query> writeQueries;
        prepared.reserve(writes.size());
        writeQueries.reserve(writes.size());
        for (const auto& entry : writes)
        {
            writeQueries.push_back(checkedSelection ? checkedSelection->entries[writeQueries.size()].second :
                                                      m_impl->writePathQuery(entry.paths, entry.attribute));
            prepared.push_back(m_impl->prepareWrite(
                entry.paths, entry.attribute, entry.values, entry.paths.empty() ? nullptr : &writeQueries.back()));
        }
        // Like write(), a request that stores no rows succeeds without an ordinal check.
        if (std::all_of(prepared.begin(), prepared.end(), [](const auto& write) { return write.groups.empty(); }))
        {
            return {};
        }
        auto floor = getWriteFloor();
        if (!floor.hasValue())
        {
            return interfaces::Unexpected(std::move(floor.getError()));
        }
        if (ordinal <= floor.getValue())
        {
            throw interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                      "Write ordinal " + std::to_string(ordinal) + " is not above the write floor " +
                                          std::to_string(floor.getValue()),
                                      { { "ordinal", static_cast<int64_t>(ordinal) } } };
        }
        const auto checkedPlan = checkedSelection ? std::shared_ptr<const Impl::WriteSelection>{} :
                                                    m_impl->prepareWriteSelection(writes, writeQueries);
        for (size_t index = 0; index < writes.size(); ++index)
        {
            if (!prepared[index].groups.empty())
            {
                m_impl->commitWrite(writeQueries[index], writes[index].paths, writes[index].attribute, prepared[index],
                                    ordinal, mutationStarted);
            }
        }
        if (checkedPlan)
        {
            m_impl->keepWriteSelection(checkedPlan);
        }
        return {};
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure(mutationStarted));
    }
}

std::shared_ptr<const std::set<std::string, std::less<>>> WorldState::arrayAttributes(const ovstage_instance_t* stage)
{
    const auto store = details::getArrayStore(stage);
    static const auto s_kEmpty = std::make_shared<const std::set<std::string, std::less<>>>();
    return store ? std::atomic_load(&store->attributes) : s_kEmpty;
}

std::optional<std::map<std::string, std::array<double, 16>>> WorldState::readAuthoredTransforms(
    const ovstage_instance_t* stage, uint64_t after, uint64_t through)
{
    const auto store = details::getArrayStore(stage);
    if (!store || through <= after || through - after > 64)
    {
        return std::nullopt;
    }
    // This reads owned journal metadata, not native rows. Renderer workers may need it while their publishing
    // caller waits for them, so only the journal's own mutex is acquired here.
    std::lock_guard<std::mutex> guard(store->mutex);
    std::map<std::string, std::array<double, 16>> transforms;
    for (auto ordinal = after; ordinal != through;)
    {
        const auto found = store->authoredTransforms.find(++ordinal);
        if (found == store->authoredTransforms.end())
        {
            return std::nullopt;
        }
        for (const auto& entry : found->second)
        {
            transforms[entry.first] = entry.second;
        }
    }
    return transforms;
}

bool WorldState::hasArrayValues(const std::vector<std::string>& paths, std::string_view attribute) const
{
    const auto attributes = std::atomic_load(&m_impl->buffers->attributes);
    if (attributes->find(attribute) == attributes->end())
    {
        return false;
    }
    details::ReleasedArrays pruned;
    std::unique_lock<std::mutex> lock(m_impl->buffers->mutex);
    if (!m_impl->buffers->removals.empty())
    {
        lock.unlock();
        const auto floor = getWriteFloor();
        lock.lock();
        if (floor)
        {
            pruneRemovals(*m_impl->buffers, floor.getValue(), pruned);
        }
    }
    return std::any_of(paths.begin(), paths.end(),
                       [&](const auto& path) {
                           return m_impl->buffers->entries.count({ path, std::string(attribute) }) != 0;
                       });
}

interfaces::Result<void> WorldState::publishExclusive(const std::function<interfaces::Result<void>(uint64_t)>& publish,
                                                      SealedWrites writes)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.publishExclusive");

    // Other authors of the stage stay out from before the floor is read until the publication seals it, so none
    // reserves an ordinal this publication then takes; beginExclusiveUse() takes the same scope again.
    const details::AuthoringScope authoring(m_impl->stageId);
    auto acquired = beginExclusiveUse();
    if (!acquired)
    {
        return acquired;
    }
    const auto release = [](WorldState* world) { world->endExclusiveUse(); };
    const std::unique_ptr<WorldState, decltype(release)> exclusive(this, release);
    auto floor = getWriteFloor();
    if (!floor)
    {
        return interfaces::Unexpected(floor.getError());
    }
    const auto ordinal = floor.getValue() + 1;
    // The publisher may write anything at the ordinal, reported or not.
    details::raiseStructureWatermark(*m_impl->buffers, ordinal);
    // A failed publication cancels this writer's arrays at the ordinal; its native rows stay unsealed until a later
    // publication seals or replaces them.
    const auto abandon = [this, ordinal] { cancelArrays({}, {}, ordinal); };
    try
    {
        auto result = publish(ordinal);
        if (result)
        {
            result = advanceWriteFloor(ordinal, writes);
        }
        if (!result)
        {
            abandon();
        }
        return result;
    }
    catch (...)
    {
        abandon();
        throw;
    }
}

void WorldState::cancelArrays(const std::string& path, const std::string& attribute, uint64_t ordinal)
{
    // Released after the locks below, since buffer deleters may wait for threads that need them.
    details::ReleasedArrays released;
    const auto floor = getWriteFloor();
    if (!floor || ordinal <= floor.getValue())
    {
        return; // A committed publication cannot be canceled.
    }
    std::lock_guard<std::mutex> writeLock(m_impl->buffers->writeMutex);
    std::lock_guard<std::mutex> lock(m_impl->buffers->mutex);
    std::vector<std::pair<std::string, std::string>> cancelled;
    for (auto& [key, history] : m_impl->buffers->entries)
    {
        if ((path.empty() || key.first == path) && (attribute.empty() || key.second == attribute))
        {
            for (auto& entry : history)
            {
                if (entry.ordinal == ordinal && entry.writer.lock() == m_impl->arrayWriter)
                {
                    if (entry.value)
                    {
                        released.push_back(std::move(*entry.value));
                    }
                    entry.value.reset();
                    entry.canceled = true;
                    cancelled.push_back(key);
                }
            }
        }
    }
    if (cancelled.empty())
    {
        return;
    }
    // A later sample of a pair this cancelled one gave its first value was classified as rewriting it; it gives the
    // pair its first value now, so its waiting pose break becomes a structure break. Writes of names that hold no
    // scene input raise no break, so cancelling only such samples changes nothing a renderer reads.
    if (std::any_of(cancelled.begin(), cancelled.end(),
                    [](const auto& key)
                    { return !isaacsim::common::ovstage::isNonSceneStoredName(getStoredAttributeName(key.second)); }))
    {
        m_impl->buffers->ledger.recordPresenceChange(ordinal);
    }
    // A cancelled value is no value, though the write remembered its pair as holding one: the pair is not known to
    // hold a value until written again, through this pair's layout or any query that wrote the attribute.
    std::lock_guard<std::mutex> layoutLock(m_impl->mutex);
    for (const auto& [prim, name] : cancelled)
    {
        if (const auto layout = m_impl->layouts.find(std::make_pair(prim, name)); layout != m_impl->layouts.end())
        {
            layout->second.presence = g_kUnconfirmedPresence;
        }
        for (const auto& weak : m_impl->queries)
        {
            if (const auto query = weak.lock())
            {
                query->written.erase(name);
            }
        }
    }
    ++m_impl->layoutGeneration;
}

void WorldState::discardArrays(const std::vector<std::string>& paths, const std::string& attribute)
{
    // Released after the locks below, since buffer deleters may wait for threads that need them.
    details::ReleasedArrays released;
    std::lock_guard<std::mutex> writeLock(m_impl->buffers->writeMutex);
    std::lock_guard<std::mutex> lock(m_impl->buffers->mutex);
    for (const auto& path : paths)
    {
        if (attribute.empty())
        {
            m_impl->buffers->removals.erase(path);
        }
        for (auto it = m_impl->buffers->entries.lower_bound({ path, std::string() });
             it != m_impl->buffers->entries.end() && it->first.first == path;)
        {
            if (!attribute.empty() && it->first.second != attribute)
            {
                ++it;
                continue;
            }
            for (auto& entry : it->second)
            {
                if (entry.value)
                {
                    released.push_back(std::move(*entry.value));
                }
            }
            it = m_impl->buffers->entries.erase(it);
        }
    }
}

std::vector<interfaces::Values::ArrayList> WorldState::releaseArrays(const std::string& path, const std::string& attribute)
{
    // Returned after Impl::releaseArrays() unlocked the buffers, since buffer deleters may wait for threads that need
    // them.
    return m_impl->releaseArrays(path.empty() ? nullptr : &path, attribute.empty() ? nullptr : &attribute);
}

interfaces::Result<void> WorldState::checkWrite(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                const interfaces::Values& values) const
{
    m_impl->refreshLayouts();
    try
    {
        if (const auto* buffers = std::get_if<interfaces::Values::ArrayList>(&values.getStorage()))
        {
            const auto& list = toList(paths);
            if (buffers->empty())
            {
                throw invalid("Multi-array values must contain at least one array");
            }
            for (const auto& buffer : *buffers)
            {
                if (buffer.ndim() == 0 || buffer.shape()[0] != static_cast<int64_t>(list.size()))
                {
                    throw invalid("Array batch size does not match paths");
                }
            }
            // Retained attributes already have a fixed native token layout. Probing it
            // again can fail while an aborted token is above the sealed floor.
            if (!list.empty() && std::all_of(list.begin(), list.end(),
                                             [&](const auto& path) { return hasArrayValues({ path }, attribute); }))
            {
                std::shared_lock<details::WriterPreferringMutex> nativeRead(m_impl->buffers->nativeAccess);
                const auto present = details::primsPresent(m_impl->instance, m_impl->buffers->names, list);
                if (std::all_of(present.begin(), present.end(), [](bool found) { return found; }))
                {
                    return {};
                }
            }
            (void)m_impl->prepareWrite(
                list, attribute,
                interfaces::Values(common::array::Array(std::vector<int64_t>(list.size(), 1))
                                       .reshape(common::array::Shape{ static_cast<int64_t>(list.size()), int64_t{ 1 } })));
            return {};
        }
        if (hasArrayValues(toList(paths), attribute))
        {
            throw invalid("Cannot overwrite a multi-array attribute with a scalar array");
        }
        (void)m_impl->prepareWrite(toList(paths), attribute, values, &paths);
        return {};
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure());
    }
}

interfaces::Result<void> WorldState::write(const interfaces::Query& paths,
                                           std::string_view attribute,
                                           const interfaces::Values& values,
                                           uint64_t ordinal)
{
    m_impl->refreshLayouts();
    std::unique_lock<std::mutex> writeLock(m_impl->buffers->writeMutex, std::defer_lock);
    const auto attributes = std::atomic_load(&m_impl->buffers->attributes);
    if (std::holds_alternative<interfaces::Values::ArrayList>(values.getStorage()) ||
        attributes->find(attribute) != attributes->end())
    {
        writeLock.lock();
    }
    return _writeImpl(paths, attribute, values, ordinal);
}

interfaces::Result<void> WorldState::_writeImpl(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                const interfaces::Values& values,
                                                uint64_t ordinal,
                                                bool token)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState._writeImpl");

    bool mutationStarted = false;
    try
    {
        const auto& list = toList(paths);
        if (const auto* buffers = std::get_if<interfaces::Values::ArrayList>(&values.getStorage()))
        {
            auto valid = checkWrite(paths, attribute, values);
            if (!valid)
            {
                return valid;
            }
            auto floor = getWriteFloor();
            if (!floor)
            {
                return interfaces::Unexpected(std::move(floor.getError()));
            }
            if (ordinal <= floor.getValue())
            {
                return interfaces::Unexpected(interfaces::Status{
                    interfaces::StatusCode::eWriteConflict, "Publication ordinal must be above the write floor", {} });
            }
            std::vector<interfaces::Values::ArrayList> rows;
            for (size_t index = 0; index < list.size(); ++index)
            {
                interfaces::Values::ArrayList row;
                for (auto array : *buffers)
                {
                    auto shape = array.shape().shape();
                    shape[0] = 1;
                    row.push_back(array.at(static_cast<int64_t>(index)).reshape(common::array::Shape(shape)).asReadOnly());
                }
                rows.push_back(std::move(row));
            }
            std::vector<int64_t> retryTokens;
            {
                std::lock_guard<std::mutex> lock(m_impl->buffers->mutex);
                std::vector<details::ArrayStore::Entry*> retries;
                for (const auto& path : list)
                {
                    auto found = m_impl->buffers->entries.find({ path, std::string(attribute) });
                    if (found != m_impl->buffers->entries.end())
                    {
                        for (auto& entry : found->second)
                        {
                            if (entry.ordinal == ordinal && entry.canceled && entry.writer.lock() == m_impl->arrayWriter)
                            {
                                retries.push_back(&entry);
                                break;
                            }
                        }
                    }
                }
                if (!list.empty() && retries.size() == list.size())
                {
                    for (size_t index = 0; index < retries.size(); ++index)
                    {
                        retries[index]->value = std::move(rows[index]);
                        retries[index]->canceled = false;
                        retryTokens.push_back(static_cast<int64_t>(retries[index]->sequence));
                    }
                }
            }
            if (!retryTokens.empty())
            {
                // The canceled attempt may have installed only some native tokens. Rewriting every token at the
                // same unsealed ordinal is idempotent for installed ones and completes the rest.
                auto rewritten = _writeImpl(
                    paths, attribute,
                    interfaces::Values(
                        common::array::Array(retryTokens)
                            .reshape(common::array::Shape{ static_cast<int64_t>(retryTokens.size()), int64_t{ 1 } })),
                    ordinal, true);
                if (rewritten)
                {
                    return rewritten;
                }
                details::ReleasedArrays released;
                {
                    std::lock_guard<std::mutex> lock(m_impl->buffers->mutex);
                    for (const auto& path : list)
                    {
                        const auto found = m_impl->buffers->entries.find({ path, std::string(attribute) });
                        if (found == m_impl->buffers->entries.end())
                        {
                            continue;
                        }
                        for (auto& entry : found->second)
                        {
                            if (entry.ordinal == ordinal && entry.writer.lock() == m_impl->arrayWriter)
                            {
                                if (entry.value)
                                {
                                    released.push_back(std::move(*entry.value));
                                }
                                entry.value.reset();
                                entry.canceled = true;
                            }
                        }
                    }
                }
                // Earlier native tokens may remain at this ordinal, so the caller must still cancel or retry.
                auto status = rewritten.getError();
                status.details.emplace("mutation_started", true);
                return interfaces::Unexpected(std::move(status));
            }
            std::vector<int64_t> tokens;
            details::ReleasedArrays pruned;
            {
                std::lock_guard<std::mutex> lock(m_impl->buffers->mutex);
                pruneRemovals(*m_impl->buffers, floor.getValue(), pruned);
                for (const auto& path : list)
                {
                    const auto found = m_impl->buffers->entries.find({ path, std::string(attribute) });
                    // This writer's own sample at the same ordinal is replaced, so it does not count.
                    const auto pending = [&](const auto& entry)
                    {
                        return !entry.canceled && entry.ordinal > floor.getValue() &&
                               !(entry.ordinal == ordinal && entry.writer.lock() == m_impl->arrayWriter);
                    };
                    if (found != m_impl->buffers->entries.end() &&
                        static_cast<size_t>(std::count_if(found->second.begin(), found->second.end(), pending)) >=
                            s_kPublicationLimit)
                    {
                        return interfaces::Unexpected(
                            interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                                "Seal pending multi-array publications before writing more",
                                                {} });
                    }
                }
                const auto attributes = std::atomic_load(&m_impl->buffers->attributes);
                if (attributes->find(attribute) == attributes->end())
                {
                    auto updated = std::make_shared<std::set<std::string, std::less<>>>(*attributes);
                    updated->insert(std::string(attribute));
                    std::atomic_store(&m_impl->buffers->attributes,
                                      std::shared_ptr<const std::set<std::string, std::less<>>>(std::move(updated)));
                }
                // Install retained storage before publishing its token. Readers can continue
                // resolving the previous token while the native write is in progress.
                for (size_t index = 0; index < list.size(); ++index)
                {
                    tokens.push_back(static_cast<int64_t>(m_impl->buffers->nextSequence++));
                    auto& history = m_impl->buffers->entries[{ list[index], std::string(attribute) }];
                    history.push_back({ static_cast<uint64_t>(tokens.back()), ordinal, false, m_impl->arrayWriter,
                                        std::move(rows[index]) });
                    std::stable_sort(history.begin(), history.end(),
                                     [](const auto& a, const auto& b) { return a.ordinal < b.ordinal; });
                }
            }
            auto written = _writeImpl(paths, attribute,
                                      interfaces::Values(common::array::Array(tokens).reshape(
                                          common::array::Shape{ static_cast<int64_t>(tokens.size()), int64_t{ 1 } })),
                                      ordinal, true);
            details::ReleasedArrays released;
            {
                std::lock_guard<std::mutex> lock(m_impl->buffers->mutex);
                for (size_t index = 0; index < list.size(); ++index)
                {
                    const auto key = std::make_pair(list[index], std::string(attribute));
                    auto& history = m_impl->buffers->entries.at(key);
                    if (!written && !written.getError().details.count("mutation_started"))
                    {
                        auto entry = std::find_if(history.begin(), history.end(),
                                                  [&](const auto& value)
                                                  { return value.sequence == static_cast<uint64_t>(tokens[index]); });
                        if (entry->value)
                        {
                            released.push_back(std::move(*entry->value));
                        }
                        history.erase(entry);
                    }
                    if (written)
                    {
                        // A repeated write at the same ordinal replaced this writer's earlier native token there, so
                        // its earlier sample no longer occupies a pending slot.
                        for (auto entry = history.begin(); entry != history.end();)
                        {
                            if (entry->ordinal != ordinal || entry->canceled ||
                                entry->sequence == static_cast<uint64_t>(tokens[index]) ||
                                entry->writer.lock() != m_impl->arrayWriter)
                            {
                                ++entry;
                                continue;
                            }
                            if (entry->value)
                            {
                                released.push_back(std::move(*entry->value));
                            }
                            entry = history.erase(entry);
                        }
                    }
                    // Keep the newest sealed live sample, which reads at the floor resolve to, and everything after
                    // it; canceled entries after it may still back the sealed native token.
                    const auto sealedLive = std::find_if(
                        history.rbegin(), history.rend(),
                        [&](const auto& entry) { return !entry.canceled && entry.ordinal <= floor.getValue(); });
                    auto keepFrom = sealedLive == history.rend() ? 0 : std::distance(sealedLive, history.rend()) - 1;
                    while (history.size() > s_kPublicationLimit && keepFrom > 0)
                    {
                        if (history.front().value)
                        {
                            released.push_back(std::move(*history.front().value));
                        }
                        history.erase(history.begin());
                        --keepFrom;
                    }
                    if (history.empty())
                    {
                        m_impl->buffers->entries.erase(key);
                    }
                }
            }
            if (written)
            {
                details::noteWritten(m_impl->stageId, list, std::string(attribute));
            }
            return written;
        }
        if (!token && hasArrayValues(list, attribute))
        {
            throw invalid("Cannot overwrite a multi-array attribute with a scalar array");
        }
        auto prepared = m_impl->prepareWrite(list, attribute, values, &paths);
        if (prepared.groups.empty())
        {
            return {};
        }
        auto floor = getWriteFloor();
        if (!floor.hasValue())
        {
            return interfaces::Unexpected(std::move(floor.getError()));
        }
        if (ordinal <= floor.getValue())
        {
            throw interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                      "Write ordinal " + std::to_string(ordinal) + " is not above the write floor " +
                                          std::to_string(floor.getValue()),
                                      { { "ordinal", static_cast<int64_t>(ordinal) } } };
        }
        m_impl->commitWrite(paths, list, std::string(attribute), prepared, ordinal, mutationStarted);
        return {};
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure(mutationStarted));
    }
}

interfaces::Result<void> WorldState::clone(const std::string& source,
                                           const std::vector<std::string>& targets,
                                           uint64_t ordinal)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.clone");

    m_impl->refreshLayouts();
    try
    {
        std::lock_guard<std::mutex> writeLock(m_impl->buffers->writeMutex);
        std::lock_guard<std::mutex> bufferLock(m_impl->buffers->mutex);
        validatePaths(targets);
        validatePaths({ source });
        refuseStageInputRecord(targets);
        refuseStageInputRecord({ source });
        std::vector<ovx_string_t> native;
        for (const auto& target : targets)
        {
            native.push_back({ target.data(), target.size() });
        }
        // Recorded before the clone is submitted, so a seal covering a partial clone still counts it. Its publication
        // ordinals are recorded only once it completes.
        const auto presence = m_impl->buffers->ledger.recordPresenceChange(ordinal);
        details::raiseStructureWatermark(*m_impl->buffers, ordinal);
        std::unique_lock<details::WriterPreferringMutex> nativeWrite(m_impl->buffers->nativeAccess);
        details::complete(
            m_impl->instance,
            ovstage_clone(m_impl->instance, { source.data(), source.size() }, native.data(), native.size(), ordinal),
            "Clone runtime prims");
        m_impl->buffers->recentOrdinals.record(ordinal);
        m_impl->buffers->ledger.recordClones(targets, ordinal);
        nativeWrite.unlock();
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        std::lock_guard<std::mutex> typeLock(m_impl->buffers->typeMutex);
        // A clone merges into existing prims and removes no value, so the pairs this object knew hold one still do.
        m_impl->confirmPresence(presence);
        // Carry logical value layouts with the rebased native attributes.
        const auto layouts = m_impl->layouts;
        const auto textArrays = m_impl->buffers->textArrays;
        const auto belongs = [&](const std::string& path)
        { return path == source || path.compare(0, source.size() + 1, source + "/") == 0; };
        // A clone publishes the source's current value at the clone ordinal; it inherits no earlier history, so
        // the target stays unreadable until the clone is sealed. Copy only the source subtree; targets may insert
        // into the same map.
        std::vector<std::pair<std::pair<std::string, std::string>, std::vector<details::ArrayStore::Entry>>> arrays;
        for (auto it = m_impl->buffers->entries.lower_bound({ source, std::string() });
             it != m_impl->buffers->entries.end() && it->first.first.compare(0, source.size(), source) == 0; ++it)
        {
            if (!belongs(it->first.first))
            {
                continue;
            }
            // The native clone copies the newest token at or below the clone ordinal. Carry that entry, and the
            // newest live sample before it when it was canceled, since reads resolve a canceled token to it.
            const auto& history = it->second;
            const auto token = std::find_if(
                history.rbegin(), history.rend(), [&](const auto& entry) { return entry.ordinal <= ordinal; });
            if (token == history.rend())
            {
                continue;
            }
            std::vector<details::ArrayStore::Entry> carried{ *token };
            if (token->canceled)
            {
                const auto live = std::find_if(token, history.rend(), [](const auto& entry) { return !entry.canceled; });
                if (live != history.rend())
                {
                    carried.insert(carried.begin(), *live);
                }
            }
            for (auto& entry : carried)
            {
                entry.ordinal = ordinal;
            }
            arrays.push_back({ it->first, std::move(carried) });
        }
        for (const auto& target : targets)
        {
            for (const auto& [key, history] : arrays)
            {
                auto& cloned = m_impl->buffers->entries[{ target + key.first.substr(source.size()), key.second }];
                cloned = history;
                for (auto& entry : cloned)
                {
                    entry.writer = m_impl->arrayWriter;
                }
            }
            for (const auto& entry : layouts)
            {
                if (belongs(entry.first.first))
                {
                    // A source value written at a later ordinal than the clone's reaches the target only there, so
                    // the target may lack it at the ordinal of its next write.
                    auto carried = entry.second;
                    carried.presence = g_kUnconfirmedPresence;
                    m_impl->layouts[{ target + entry.first.first.substr(source.size()), entry.first.second }] = carried;
                    ++m_impl->layoutGeneration;
                }
            }
            for (const auto& entry : textArrays)
            {
                if (belongs(entry.first.first))
                {
                    m_impl->buffers->textArrays[{ target + entry.first.first.substr(source.size()), entry.first.second }] =
                        ordinal;
                }
            }
        }
        // The clones exist, so a later start-time population must not remove them as prims removed earlier.
        details::noteWritten(m_impl->stageId, targets, {});
        return {};
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure());
    }
}

interfaces::Result<void> WorldState::removePrims(const std::vector<std::string>& paths, uint64_t ordinal)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.removePrims");

    try
    {
        std::lock_guard<std::mutex> writeLock(m_impl->buffers->writeMutex);
        std::lock_guard<std::mutex> bufferLock(m_impl->buffers->mutex);
        validatePaths(paths);
        refuseStageInputRecord(paths);
        std::unique_lock<details::WriterPreferringMutex> nativeWrite(m_impl->buffers->nativeAccess);
        // Removing a prim that does not exist is a no-op, as the OV Sim Data API defines it.
        const auto found = details::primsPresent(m_impl->instance, m_impl->buffers->names, paths);
        std::vector<std::string> present;
        for (size_t row = 0; row < paths.size(); ++row)
        {
            if (found[row])
            {
                present.push_back(paths[row]);
            }
        }
        if (present.empty())
        {
            return {};
        }
        details::NativePathQuery query(m_impl->instance, m_impl->buffers->names, present);
        // Recorded before the removal is submitted, so a seal covering a partial removal still counts it. Its
        // publication ordinals are recorded only once it completes.
        const auto presence = m_impl->buffers->ledger.recordPresenceChange(ordinal);
        details::raiseStructureWatermark(*m_impl->buffers, ordinal);
        details::complete(m_impl->instance,
                          ovstage_delete_attributes(m_impl->instance, query.handle(), nullptr, 0, ordinal),
                          "Remove runtime prims");
        m_impl->buffers->recentOrdinals.record(ordinal);
        std::vector<uint64_t> removed;
        for (const auto prim : query.ids())
        {
            removed.push_back(prim.raw_id);
        }
        m_impl->buffers->ledger.recordRemovals(removed);
        nativeWrite.unlock();
        if (m_impl->journal)
        {
            std::lock_guard<std::mutex> journalLock(m_impl->journalMutex);
            auto& changes = m_impl->journal->pending[ordinal].resets;
            for (const auto& path : present)
            {
                changes.emplace_back(std::in_place_index<1>, path);
            }
        }
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        for (const auto& path : present)
        {
            // The delete is unsealed: keep the retained history until the floor reaches it.
            const auto retained = m_impl->buffers->entries.lower_bound({ path, std::string() });
            if (retained != m_impl->buffers->entries.end() && retained->first.first == path)
            {
                auto& removal = m_impl->buffers->removals[path];
                removal = std::max(removal, ordinal);
            }
            for (auto it = m_impl->layouts.begin(); it != m_impl->layouts.end();)
            {
                it = it->first.first == path ? m_impl->layouts.erase(it) : std::next(it);
            }
            ++m_impl->layoutGeneration;
        }
        // Pairs of the prims left hold their values; the transform journal's prim may be among those removed, so its
        // next journal counts as creating it.
        m_impl->confirmPresence(presence, removed);
        // Other access objects must not serve cached layouts or type facts of the removed prims.
        details::noteLayoutChanges(*m_impl->buffers, {}, present);
        // A later start-time population rewrites the prims from USD, then removes them again.
        details::notePrimsRemoved(m_impl->stageId, present);
        return {};
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure());
    }
}

interfaces::Result<std::vector<std::string>> WorldState::listAttributes(const std::string& path,
                                                                        std::string_view prefix,
                                                                        uint64_t ordinal) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.listAttributes");

    try
    {
        validatePaths({ path });
        if (prefix.find('*') != std::string_view::npos)
        {
            throw invalid("Attribute prefix '" + std::string(prefix) + "' contains a read selector");
        }
        auto floor = getWriteFloor();
        if (!floor)
        {
            return interfaces::Unexpected(std::move(floor.getError()));
        }
        if (ordinal > floor.getValue())
        {
            throw interfaces::Status{ interfaces::StatusCode::eOutOfRange,
                                      "List ordinal " + std::to_string(ordinal) + " is above the write floor " +
                                          std::to_string(floor.getValue()),
                                      { { "ordinal", static_cast<int64_t>(ordinal) } } };
        }
        auto* instance = m_impl->instance;
        std::shared_lock<details::WriterPreferringMutex> nativeRead(m_impl->buffers->nativeAccess);
        if (!details::primsPresent(instance, m_impl->buffers->names, { path }).front())
        {
            return std::vector<std::string>{};
        }
        // With one prim, a group has a column for exactly the selected names that the prim holds.
        const details::NativePathQuery query(instance, m_impl->buffers->names, std::vector<std::string>{ path });
        std::vector<std::string> names;
        for (const auto& entry : details::listAttributeNames(instance, query.handle(), prefix, ordinal))
        {
            names.push_back(entry.first);
        }
        return names;
    }
    catch (...)
    {
        return interfaces::Unexpected(currentFailure());
    }
}

interfaces::Result<void> WorldState::beginExclusiveUse()
{
    // An author of the stage in progress seals its ordinal before exclusive use begins.
    const details::AuthoringScope authoring(m_impl->stageId);
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (m_impl->buffers->publicationBlocked.load())
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                                          "The stage must be reloaded after a failed batch publication",
                                                          {} });
    }
    if (m_impl->exclusive)
    {
        return {};
    }
    if (!details::getInstance(m_impl->stageId))
    {
        return interfaces::Unexpected(invalid("Stage " + std::to_string(m_impl->stageId) + " is not open"));
    }
    if (!details::acquireExclusive(m_impl->stageId, this))
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::ePreconditionFailed, "The stage is already in exclusive use", {} });
    }
    m_impl->exclusive = true;
    // Layouts probed before exclusive use may have been re-authored since.
    m_impl->dropAuthoredLayouts();
    // Anything may have written the stage before; the next seal says so in the stage input record.
    m_impl->buffers->ledger.markUncertain();
    return {};
}

interfaces::Result<void> WorldState::holdStageOpen()
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (m_impl->holdsStage)
    {
        return {};
    }
    if (!details::acquireBorrow(m_impl->stageId))
    {
        return interfaces::Unexpected(invalid("Stage " + std::to_string(m_impl->stageId) + " is not open"));
    }
    m_impl->holdsStage = true;
    return {};
}

void WorldState::endExclusiveUse()
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    m_impl->clearQueries();
    if (!m_impl->exclusive)
    {
        return;
    }
    details::releaseExclusive(m_impl->stageId);
    m_impl->exclusive = false;
    // Others may author the stage now, so cached layouts can go stale; the shared text-array facts stay.
    m_impl->dropAuthoredLayouts();
}

interfaces::Result<uint64_t> WorldState::getWriteFloor() const
{
    try
    {
        return m_impl->readFloor();
    }
    catch (const interfaces::Status& error)
    {
        return interfaces::Unexpected(error);
    }
}

void WorldState::recordTransformJournal()
{
    std::lock_guard<std::mutex> lock(m_impl->journalMutex);
    if (!m_impl->journal)
    {
        m_impl->journal = std::make_unique<Impl::TransformJournal>();
    }
}

void WorldState::blockPublication() noexcept
{
    m_impl->buffers->publicationBlocked.store(true);
}

interfaces::Result<void> WorldState::advanceWriteFloor(uint64_t ordinal)
{
    return advanceWriteFloor(ordinal, SealedWrites::eUnknown);
}

void WorldState::recordForeignWrites(uint64_t ordinal, bool withoutRangeHistory, common::ovstage::ForeignWriteKind kind)
{
    m_impl->buffers->ledger.recordUntracked(ordinal, withoutRangeHistory, kind);
    // Even a writer that changed only existing values may have rewritten a prim's type or applied schemas, which a read
    // of an older state then no longer finds; one that wrote no scene input or only continued the transform journal
    // wrote neither.
    if (withoutRangeHistory || (kind != common::ovstage::ForeignWriteKind::eNoSceneInput &&
                                kind != common::ovstage::ForeignWriteKind::eContinuedTransformJournal))
    {
        details::raiseStructureWatermark(*m_impl->buffers, ordinal);
    }
}

bool WorldState::hasPresenceChangeSince(uint64_t ordinal) const
{
    return m_impl->buffers->ledger.hasPresenceChangeSince(ordinal);
}

void WorldState::recordStageInputs()
{
    m_impl->stageInputs.store(true);
}

void WorldState::Impl::writeStageInputRecord(uint64_t ordinal, const std::array<int64_t, 5>& values)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "WorldState.writeStageInputRecord");

    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::unique_lock<details::WriterPreferringMutex> nativeWrite(buffers->nativeAccess);
    if (!buffers->stageInputQuery)
    {
        buffers->stageInputQuery = std::make_shared<details::NativePathQuery>(
            instance, buffers->names,
            std::vector<std::string>{ isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath });
    }
    const auto& query = *buffers->stageInputQuery;
    // One row of five int64 values, which the stage keeps alive until the write completes below.
    int64_t shape[2] = { 1, static_cast<int64_t>(values.size()) };
    DLTensor tensor{};
    tensor.data = const_cast<int64_t*>(values.data());
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 2;
    tensor.dtype = { kDLInt, 64, 1 };
    tensor.shape = shape;
    ovstage_write_data_t data{};
    data.tensors = &tensor;
    data.tensor_count = 1;
    data.semantic = OVSTAGE_SEMANTIC_NONE;
    data.is_array = true;
    const auto name = buffers->names.token(dictionary, isaacsim::common::ovstage::g_kStageInputWatermarksAttribute);
    const auto operation =
        ovstage_write_attribute(instance, query.handle(), { name, {} }, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT);
    details::check(operation.status, "Submit stage input record");
    // Bookkeeping for reads of publication ordinals, as of any WorldState write; it raises no watermark.
    buffers->ledger.recordWrites(name.raw_id, { query.ids().front().raw_id }, ordinal);
    details::complete(instance, operation, "Complete stage input record");
}

interfaces::Result<void> WorldState::advanceWriteFloor(uint64_t ordinal, SealedWrites writes)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "WorldState.advanceWriteFloor");

    try
    {
        auto& buffers = *m_impl->buffers;
        // Journal, record and advance of one seal follow each other, whichever WorldState of the stage seals. The host
        // serializes seals already; this lock is defense in depth on top of that.
        std::lock_guard<std::mutex> sealLock(buffers.sealMutex);
        // Checked under the lock, so a seal queued behind one that blocked publication does not expose its record.
        if (buffers.publicationBlocked.load())
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                                              "The stage must be reloaded after a failed batch publication",
                                                              {} });
        }
        if (m_impl->journal)
        {
            m_impl->publishJournals(ordinal);
        }
        const auto nativeFloor = m_impl->readFloor();
        // A seal at or below the floor leaves it unchanged, and no write at a sealed ordinal is admitted.
        const bool writesRecord = m_impl->stageInputs.load() && ordinal > nativeFloor;
        if (writesRecord && !buffers.stageInputWritten)
        {
            // The record's prim appears with its first record; the record itself is no scene input.
            buffers.ledger.recordBreaks(ordinal, details::g_kStructureOnlyBreaks);
        }
        const auto seal = buffers.ledger.sealing(nativeFloor, ordinal, writes);
        const auto advance = [&]
        {
            ovstage_write_floor_desc_t description{};
            description.ordinal = ordinal;
            description.scope = OVSTAGE_SCOPE_ALL;
            details::complete(
                m_impl->instance, ovstage_advance_write_floor(m_impl->instance, &description), "Advance write floor");
        };
        try
        {
            if (writesRecord)
            {
                const bool rewrite = buffers.stageInputOrdinal == ordinal;
                buffers.stageInputOrdinal = ordinal;
                const bool written = details::sealWithStageInputRecord(
                    seal.record, rewrite,
                    [&](const std::array<int64_t, 5>& values) { m_impl->writeStageInputRecord(ordinal, values); },
                    advance, [this] { blockPublication(); });
                buffers.stageInputWritten = buffers.stageInputWritten || written;
            }
            else
            {
                advance();
            }
        }
        catch (const interfaces::Status&)
        {
            buffers.ledger.sealFailed(seal);
            throw;
        }
        buffers.recentOrdinals.record(ordinal);
        return {};
    }
    catch (const interfaces::Status& error)
    {
        return interfaces::Unexpected(error);
    }
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
