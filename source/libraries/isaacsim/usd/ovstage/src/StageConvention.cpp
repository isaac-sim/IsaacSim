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

#include "details/StageConventionWrite.hpp"
#include "details/UsdHelpers.hpp"
#include "details/WorldStateNative.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace
{

namespace interfaces = common::interfaces;

const common::logging::Logger g_kLogger("isaacsim.usd.ovstage");

/** @brief Largest difference from 1 that the metersPerUnit and kilogramsPerUnit of a simulation stage may have. */
constexpr double g_kUnitTolerance = 1e-6;

/** @brief A value of the convention's metadata or parameters: a token, or a unit. */
using ConventionValue = std::variant<std::string, double>;

/** @brief One rule of the simulation stage convention. */
struct ConventionRule
{
    /** @brief Stage metadata field, as USD names it and the root prim's `usd-metadata:` attribute holds it. */
    std::string_view field;
    /** @brief Stage parameter of the USD contexts that authors the field. */
    std::string_view parameter;
    /** @brief Value of every simulation stage: a token, or a unit that may differ from it by g_kUnitTolerance. */
    std::variant<std::string_view, double> required;
    /** @brief USD's fallback for the field, which a stage that does not author it reads. */
    std::variant<std::string_view, double> fallback;
    /** @brief What simulation stages are by this rule, completing "simulation stages are ...". */
    std::string_view wording;
};

/** @brief The simulation stage convention, one rule per stage metadata field. */
constexpr std::array<ConventionRule, 3> g_kConvention{ {
    { "upAxis", "up-axis", std::string_view("Z"), std::string_view("Y"), "Z-up" },
    { "metersPerUnit", "meters-per-unit", 1.0, 0.01, "in meters" },
    { "kilogramsPerUnit", "kilograms-per-unit", 1.0, 1.0, "in kilograms" },
} };

/**
 * @brief One metadata field as the root prim holds it.
 * @details Without @c authored, the root prim does not hold the attribute, which USD reads as the field's fallback.
 * With @c authored and without @c value, the attribute holds a value of another shape or type, which is unreadable.
 */
struct RootField
{
    bool authored = false;
    std::optional<ConventionValue> value;
    /** @brief Whether the attribute stores the value in single precision, as a native stage's writer may. */
    bool singlePrecision = false;
};

/**
 * @brief Writes a number in its shortest form that reads back as the same value at its precision, such as "2", "0.01"
 * or "1e-06"; a float written in single precision, so that a stored 0.01f reads "0.01".
 */
template <typename T>
std::string formatNumber(T value)
{
    std::array<char, 32> text{};
    const auto written = std::to_chars(text.data(), text.data() + text.size(), value);
    return std::string(text.data(), written.ptr);
}

std::string formatValue(const ConventionValue& value)
{
    if (const auto* token = std::get_if<std::string>(&value))
    {
        return "\"" + *token + "\"";
    }
    return formatNumber(std::get<double>(value));
}

ConventionValue toValue(const std::variant<std::string_view, double>& value)
{
    if (const auto* token = std::get_if<std::string_view>(&value))
    {
        return std::string(*token);
    }
    return std::get<double>(value);
}

/** @brief Writes a rule's field with a value, such as `upAxis = "Z"`. */
std::string formatField(const ConventionRule& rule, const std::variant<std::string_view, double>& value)
{
    return std::string(rule.field) + " = " + formatValue(toValue(value));
}

/**
 * @brief Joins parts with ", ", or with @p last before the last part, such as " and " for "a, b and c".
 */
std::string joinParts(const std::vector<std::string>& parts, std::string_view last = ", ")
{
    std::string text;
    for (size_t index = 0; index < parts.size(); ++index)
    {
        text += std::string(index == 0 ? "" : index + 1 == parts.size() ? last : ", ") + parts[index];
    }
    return text;
}

/**
 * @brief Tells whether a value, as stored, follows a rule: the required token, or a finite unit within
 * g_kUnitTolerance of the required one.
 */
bool follows(const ConventionRule& rule, const ConventionValue& value)
{
    if (const auto* token = std::get_if<std::string_view>(&rule.required))
    {
        const auto* text = std::get_if<std::string>(&value);
        return text && *text == *token;
    }
    const auto* unit = std::get_if<double>(&value);
    return unit && std::isfinite(*unit) && std::abs(*unit - std::get<double>(rule.required)) <= g_kUnitTolerance;
}

/** @brief Reads a rule's `usd-metadata:` attribute of the root prim, as the root prim holds it. */
RootField readRootField(int64_t stageId, const ConventionRule& rule)
{
    RootField result;
    const std::string attribute = "usd-metadata:" + std::string(rule.field);
    if (!hasPrimAttributeValue(stageId, "/", attribute))
    {
        return result;
    }
    result.authored = true;
    const auto values = getPrimAttributeValues(stageId, { "/" }, attribute);
    if (std::holds_alternative<std::string_view>(rule.required))
    {
        const auto* text = std::get_if<std::vector<std::string>>(&values);
        if (text && text->size() == 1)
        {
            result.value = text->front();
        }
    }
    else if (const auto* number = std::get_if<common::array::Array>(&values); number && number->size() == 1)
    {
        result.value = number->item<double>();
        result.singlePrecision = number->dtype() == common::array::Dtype::Float32();
    }
    return result;
}

/** @brief Describes a field as the stage holds it, such as `upAxis = "Y"` or `metersPerUnit unauthored`. */
std::string describeField(const ConventionRule& rule, const RootField& found)
{
    const std::string field(rule.field);
    if (!found.authored)
    {
        return field + " unauthored";
    }
    if (!found.value)
    {
        return field + " unreadable (its root prim attribute usd-metadata:" + field + " does not hold one " +
               (std::holds_alternative<std::string_view>(rule.required) ? "token" : "number") + ")";
    }
    if (const auto* number = std::get_if<double>(&*found.value); number && found.singlePrecision)
    {
        return field + " = " + formatNumber(static_cast<float>(*number));
    }
    return field + " = " + formatValue(*found.value);
}

/** @brief Tells how to author the rules that a stage departs from. */
using Remedy = std::string (*)(const std::vector<const ConventionRule*>& departing);

/**
 * @brief Checks the metadata that a stage holds against the convention, and logs a departure as an error.
 * @param[in] remedy How to author the rules that the stage departs from.
 */
interfaces::Result<void> checkConvention(const std::array<RootField, g_kConvention.size()>& metadata,
                                         const std::string& stageName,
                                         Remedy remedy)
{
    std::vector<std::string> found;
    std::vector<std::string> required;
    std::vector<const ConventionRule*> departing;
    for (size_t index = 0; index < g_kConvention.size(); ++index)
    {
        const auto& rule = g_kConvention[index];
        const auto& field = metadata[index];
        found.push_back(describeField(rule, field));
        required.push_back(formatField(rule, rule.required));
        // An unauthored field reads as USD's fallback; an unreadable one departs from the convention.
        const auto value = field.authored ? field.value : std::optional<ConventionValue>(toValue(rule.fallback));
        if (!value || !follows(rule, *value))
        {
            departing.push_back(&rule);
        }
    }
    if (departing.empty())
    {
        return {};
    }
    const std::string message = stageName + " is not a simulation stage: it has " + joinParts(found) +
                                ", and simulation stages require " + joinParts(required) + " (within " +
                                formatNumber(g_kUnitTolerance) + "). " + remedy(departing);
    ISAACSIM_LOG_ERROR(g_kLogger, "{}", message);
    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, message, {} });
}

/** @brief The remedy for a stage populated from USD, naming the fallbacks that depart from the convention. */
std::string usdRemedy(const std::vector<const ConventionRule*>& departing)
{
    std::vector<std::string> toAuthor;
    for (const auto* rule : departing)
    {
        toAuthor.push_back(formatField(*rule, rule->required));
    }
    std::vector<std::string> fallbacks;
    for (const auto& rule : g_kConvention)
    {
        if (!follows(rule, toValue(rule.fallback)))
        {
            fallbacks.push_back(formatField(rule, rule.fallback));
        }
    }
    return "Author " + joinParts(toAuthor) + " in the stage's root layer metadata; USD reads unauthored metadata as " +
           joinParts(fallbacks, " and ") +
           ", and does not apply the metadata of sublayers, references and payloads to the stage.";
}

/** @brief The remedy for a native stage, pairing each departing field's value with its root prim attribute. */
std::string nativeRemedy(const std::vector<const ConventionRule*>& departing)
{
    std::vector<std::string> writes;
    for (const auto* rule : departing)
    {
        writes.push_back(formatValue(toValue(rule->required)) + " to usd-metadata:" + std::string(rule->field));
    }
    return "Create the stage with createSimulationStage() in C++ or make_usd_context(Backend.OVSTAGE).create() "
           "without a source in Python, or write " +
           joinParts(writes, " and ") + " on its root prim.";
}

} // namespace

void details::writeStageConvention(ovstage_instance_t* instance, ovstage_ordinal_t ordinal)
{
    constexpr size_t count = g_kConvention.size();
    const NativePathQuery query(instance, std::vector<std::string>{ "/" });
    // One value, tensor, name and write per rule; the arrays keep each alive until the writes complete.
    std::array<uint64_t, count> tokens{};
    std::array<double, count> units{};
    std::array<std::string, count> names;
    std::array<DLTensor, count> tensors{};
    std::array<ovstage_write_data_t, count> data{};
    std::array<ovstage_attribute_write_t, count> writes{};
    int64_t one = 1;
    for (size_t index = 0; index < count; ++index)
    {
        const auto& rule = g_kConvention[index];
        auto& tensor = tensors[index];
        tensor.device = { kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.shape = &one;
        if (const auto* token = std::get_if<std::string_view>(&rule.required))
        {
            tokens[index] =
                internIdentifiers(ovstage_get_path_dictionary(instance), { std::string(*token) }, false).front();
            tensor.data = &tokens[index];
            tensor.dtype = { kDLUInt, 64, 1 };
            data[index].semantic = OVSTAGE_SEMANTIC_TOKEN_ID;
        }
        else
        {
            units[index] = std::get<double>(rule.required);
            tensor.data = &units[index];
            tensor.dtype = { kDLFloat, 64, 1 };
            data[index].semantic = OVSTAGE_SEMANTIC_NONE;
        }
        data[index].tensors = &tensor;
        data[index].tensor_count = 1;
        names[index] = "usd-metadata:" + std::string(rule.field);
        writes[index] = { { OVX_INVALID_TOKEN, { names[index].data(), names[index].size() } }, data[index] };
    }
    complete(instance,
             ovstage_write_attributes(
                 instance, query.handle(), writes.data(), writes.size(), ordinal, OVSTAGE_PRIM_MODE_UPSERT),
             "Write the stage convention");
}

std::vector<std::string_view> details::stageConventionFields()
{
    std::vector<std::string_view> fields;
    for (const auto& rule : g_kConvention)
    {
        fields.push_back(rule.field);
    }
    return fields;
}

interfaces::Result<void> checkStageParameter(std::string_view name, const interfaces::Parameter& value)
{
    const auto rule = std::find_if(g_kConvention.begin(), g_kConvention.end(),
                                   [&](const ConventionRule& candidate) { return candidate.parameter == name; });
    if (rule == g_kConvention.end())
    {
        return {};
    }
    // The value is compared as a context stores it: the up axis in upper case, so "z" is accepted, and a unit in
    // single precision, so a value within the tolerance that single precision moves outside it is refused. The message
    // gives the value as given.
    std::optional<ConventionValue> stored;
    std::string given;
    if (const auto* text = std::get_if<std::string>(&value))
    {
        std::string upper = *text;
        std::transform(upper.begin(), upper.end(), upper.begin(),
                       [](unsigned char character) { return static_cast<char>(std::toupper(character)); });
        stored = std::move(upper);
        given = "\"" + *text + "\"";
    }
    else if (const auto* real = std::get_if<double>(&value))
    {
        stored = static_cast<double>(static_cast<float>(*real));
        given = formatNumber(*real);
    }
    else if (const auto* integer = std::get_if<std::int64_t>(&value))
    {
        stored = static_cast<double>(static_cast<float>(*integer));
        given = std::to_string(*integer);
    }
    else
    {
        given = std::get<bool>(value) ? "true" : "false";
    }
    if (stored && follows(*rule, *stored))
    {
        return {};
    }
    return interfaces::Unexpected(
        interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                            "Parameter '" + std::string(name) + "' must be " + formatValue(toValue(rule->required)) +
                                " (simulation stages are " + std::string(rule->wording) + "); got " + given,
                            {} });
}

interfaces::Result<void> checkSimulationStage(int64_t stageId, const std::string& stageName)
{
    std::array<RootField, g_kConvention.size()> metadata;
    try
    {
        if (!isStageValid(stageId))
        {
            throw std::invalid_argument("No open stage has the identifier " + std::to_string(stageId));
        }
        for (size_t index = 0; index < g_kConvention.size(); ++index)
        {
            metadata[index] = readRootField(stageId, g_kConvention[index]);
        }
    }
    catch (const interfaces::StatusError& error)
    {
        return interfaces::Unexpected(error.getStatus());
    }
    catch (const interfaces::Status& error)
    {
        return interfaces::Unexpected(error);
    }
    catch (const std::invalid_argument& error)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, error.what(), {} });
    }
    catch (const std::exception& error)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, error.what(), {} });
    }
    const auto population = details::getPopulationState(stageId);
    const bool fromUsd = population && population->usdSource;
    return checkConvention(metadata, stageName, fromUsd ? usdRemedy : nativeRemedy);
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
