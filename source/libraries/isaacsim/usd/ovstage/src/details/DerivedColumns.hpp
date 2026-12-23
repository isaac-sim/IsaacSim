// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "Population.hpp"

#include <ovstage/ovstage_population_expression.h>

#include <algorithm>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{
// How registrations' derived columns are combined in one population call, which OVStage rejects when two descriptions
// derive one column.

inline std::string_view view(ovx_string_t text)
{
    return std::string_view(text.ptr ? text.ptr : "", text.ptr ? text.length : 0);
}

inline bool sameStrings(const ovx_string_t* left, const ovx_string_t* right, size_t count)
{
    for (size_t index = 0; index < count; ++index)
    {
        if (view(left[index]) != view(right[index]))
        {
            return false;
        }
    }
    return true;
}

inline bool samePrim(const ovstage_population_prim_predicate_t* left, const ovstage_population_prim_predicate_t* right);

inline bool sameProperty(const ovstage_population_property_predicate_t* left,
                         const ovstage_population_property_predicate_t* right)
{
    if (!left || !right)
    {
        return left == right;
    }
    if (left->kind != right->kind || left->value_count != right->value_count)
    {
        return false;
    }
    switch (left->kind)
    {
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_NONE:
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_ALL:
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_IS_ATTRIBUTE:
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_IS_RELATIONSHIP:
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_IS_CUSTOM:
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_IS_AUTHORED:
        return true;
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_AND:
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_OR:
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_NOT:
        for (size_t index = 0; index < left->value_count; ++index)
        {
            if (!sameProperty(&left->values.subpredicates[index], &right->values.subpredicates[index]))
            {
                return false;
            }
        }
        return true;
    case OVSTAGE_POPULATION_PROPERTY_PREDICATE_TARGETS:
        return samePrim(left->values.prim_predicate, right->values.prim_predicate);
    default:
        return sameStrings(left->values.strings, right->values.strings, left->value_count);
    }
}

inline bool samePrim(const ovstage_population_prim_predicate_t* left, const ovstage_population_prim_predicate_t* right)
{
    if (!left || !right)
    {
        return left == right;
    }
    if (left->kind != right->kind || left->value_count != right->value_count)
    {
        return false;
    }
    switch (left->kind)
    {
    case OVSTAGE_POPULATION_PRIM_PREDICATE_NONE:
    case OVSTAGE_POPULATION_PRIM_PREDICATE_ALL:
    case OVSTAGE_POPULATION_PRIM_PREDICATE_IS_INSTANCE:
        return true;
    case OVSTAGE_POPULATION_PRIM_PREDICATE_AND:
    case OVSTAGE_POPULATION_PRIM_PREDICATE_OR:
    case OVSTAGE_POPULATION_PRIM_PREDICATE_NOT:
    case OVSTAGE_POPULATION_PRIM_PREDICATE_HAS_PARENT:
    case OVSTAGE_POPULATION_PRIM_PREDICATE_HAS_ANCESTOR:
    case OVSTAGE_POPULATION_PRIM_PREDICATE_HAS_DESCENDANT:
        for (size_t index = 0; index < left->value_count; ++index)
        {
            if (!samePrim(&left->values.subpredicates[index], &right->values.subpredicates[index]))
            {
                return false;
            }
        }
        return true;
    case OVSTAGE_POPULATION_PRIM_PREDICATE_HAS_PROPERTY:
        return sameProperty(left->values.property_predicate, right->values.property_predicate);
    case OVSTAGE_POPULATION_PRIM_PREDICATE_IS_TARGETED_BY:
        return samePrim(left->values.targeted_by.prim_predicate, right->values.targeted_by.prim_predicate) &&
               sameProperty(left->values.targeted_by.property_predicate, right->values.targeted_by.property_predicate);
    default:
        return sameStrings(left->values.strings, right->values.strings, left->value_count);
    }
}

inline bool sameExpression(const ovstage_population_expression_t* left, const ovstage_population_expression_t* right)
{
    if (!left || !right)
    {
        return left == right;
    }
    if (left->kind != right->kind || left->value_count != right->value_count)
    {
        return false;
    }
    switch (left->kind)
    {
    case OVSTAGE_POPULATION_EXPRESSION_NUMBER:
        return left->values.number == right->values.number;
    case OVSTAGE_POPULATION_EXPRESSION_BOOL:
        return left->values.boolean == right->values.boolean;
    case OVSTAGE_POPULATION_EXPRESSION_STAGE_METADATA:
        return view(left->values.name) == view(right->values.name);
    case OVSTAGE_POPULATION_EXPRESSION_ADD:
    case OVSTAGE_POPULATION_EXPRESSION_SUBTRACT:
    case OVSTAGE_POPULATION_EXPRESSION_MULTIPLY:
    case OVSTAGE_POPULATION_EXPRESSION_DIVIDE:
        return sameExpression(left->values.operands[0], right->values.operands[0]) &&
               sameExpression(left->values.operands[1], right->values.operands[1]);
    case OVSTAGE_POPULATION_EXPRESSION_RESOLVED_BOUND_MATERIAL:
    case OVSTAGE_POPULATION_EXPRESSION_RESOLVED_MATERIAL_BINDING_STRENGTH:
    case OVSTAGE_POPULATION_EXPRESSION_RESOLVED_MATERIAL_BINDING_PURPOSE:
        return view(left->values.resolved.name) == view(right->values.resolved.name) &&
               samePrim(left->values.resolved.prim_predicate, right->values.resolved.prim_predicate);
    case OVSTAGE_POPULATION_EXPRESSION_RESOLVED_COLLECTION_MEMBERS:
        // Only this kind reads the property predicate.
        return view(left->values.resolved.name) == view(right->values.resolved.name) &&
               samePrim(left->values.resolved.prim_predicate, right->values.resolved.prim_predicate) &&
               sameProperty(left->values.resolved.property_predicate, right->values.resolved.property_predicate);
    default:
        return true;
    }
}

/** @brief One rule deriving a column, with the selector whose prims it applies to. */
struct ColumnRule
{
    const ovstage_population_selector_t* selector;
    const ovstage_population_derived_property_t* rule;
};

inline bool sameRule(const ColumnRule& left, const ColumnRule& right)
{
    const auto& a = *left.rule;
    const auto& b = *right.rule;
    return view(a.name) == view(b.name) && view(a.multi_apply_schema_family) == view(b.multi_apply_schema_family) &&
           a.when == b.when && a.dtype.code == b.dtype.code && a.dtype.bits == b.dtype.bits &&
           a.dtype.lanes == b.dtype.lanes && a.semantic == b.semantic && a.is_array == b.is_array &&
           samePrim(&left.selector->prim_predicate, &right.selector->prim_predicate) &&
           samePrim(a.prim_predicate, b.prim_predicate) && sameExpression(a.value, b.value);
}

inline constexpr std::string_view g_kInstanceName = "__INSTANCE_NAME__";

/**
 * @brief Whether two derived column names can name the same column, as OVStage judges a conflict: equal names, or a
 * name with __INSTANCE_NAME__ that some instance name expands to the other.
 */
inline bool collide(std::string_view left, std::string_view right)
{
    const auto leftAt = left.find(g_kInstanceName);
    const auto rightAt = right.find(g_kInstanceName);
    if (leftAt == std::string_view::npos && rightAt == std::string_view::npos)
    {
        return left == right;
    }
    if (leftAt == std::string_view::npos)
    {
        return collide(right, left);
    }
    const auto prefix = left.substr(0, leftAt);
    const auto suffix = left.substr(leftAt + g_kInstanceName.size());
    if (rightAt == std::string_view::npos)
    {
        return right.size() > prefix.size() + suffix.size() && right.substr(0, prefix.size()) == prefix &&
               right.substr(right.size() - suffix.size()) == suffix;
    }
    // Two templates collide when some pair of instance names fills both alike, which needs compatible ends.
    const auto otherPrefix = right.substr(0, rightAt);
    const auto otherSuffix = right.substr(rightAt + g_kInstanceName.size());
    const auto startsWith = [](std::string_view text, std::string_view start)
    { return text.substr(0, start.size()) == start; };
    const auto endsWith = [](std::string_view text, std::string_view end)
    { return text.size() >= end.size() && text.substr(text.size() - end.size()) == end; };
    return (startsWith(prefix, otherPrefix) || startsWith(otherPrefix, prefix)) &&
           (endsWith(suffix, otherSuffix) || endsWith(otherSuffix, suffix));
}

/** @brief The rules of each column a registration derives, by name. */
inline std::map<std::string_view, std::vector<ColumnRule>> getColumns(const RegisteredPopulation& population)
{
    std::map<std::string_view, std::vector<ColumnRule>> columns;
    for (const auto& description : population.descriptions)
    {
        for (size_t selector = 0; selector < description.selector_count; ++selector)
        {
            const auto& entry = description.selectors[selector];
            for (size_t rule = 0; rule < entry.derived_property_count; ++rule)
            {
                columns[view(entry.derived_properties[rule].name)].push_back({ &entry, &entry.derived_properties[rule] });
            }
        }
    }
    return columns;
}

inline bool sameRules(const std::vector<ColumnRule>& left, const std::vector<ColumnRule>& right)
{
    return left.size() == right.size() && std::equal(left.begin(), left.end(), right.begin(),
                                                     [](const auto& a, const auto& b) { return sameRule(a, b); });
}

/** @brief A column a later registration derives that an earlier one already derives, as OVStage judges a conflict. */
struct ColumnConflict
{
    /** @brief The later registration's column name. */
    std::string column;
    /** @brief The registration that derives it. */
    std::string kept;
    /** @brief The later registration, whose rules for it are dropped. */
    std::string dropped;
    /** @brief Whether the dropped rules derive what the kept ones do. */
    bool equivalent = false;
};

/**
 * @brief Decide which derived columns each registration keeps when they are populated together, in order.
 * @param[in] registered Registrations in registration order.
 * @param[out] conflicts Each column a later registration drops.
 * @return Per registration, the names of the columns it drops.
 */
inline std::vector<std::set<std::string_view>> planDerivedColumns(const std::vector<const RegisteredPopulation*>& registered,
                                                                  std::vector<ColumnConflict>& conflicts)
{
    struct Derived
    {
        std::string_view name;
        const RegisteredPopulation* population;
        std::vector<ColumnRule> rules;
    };
    std::vector<Derived> derivedBefore;
    std::vector<std::set<std::string_view>> dropped(registered.size());
    for (size_t index = 0; index < registered.size(); ++index)
    {
        const auto columns = getColumns(*registered[index]);
        for (const auto& [name, rules] : columns)
        {
            for (const auto& earlier : derivedBefore)
            {
                if (collide(name, earlier.name))
                {
                    dropped[index].insert(name);
                    conflicts.push_back({ std::string(name), earlier.population->name, registered[index]->name,
                                          name == earlier.name && sameRules(rules, earlier.rules) });
                    break;
                }
            }
        }
        for (const auto& [name, rules] : columns)
        {
            if (!dropped[index].count(name))
            {
                derivedBefore.push_back({ name, registered[index], rules });
            }
        }
    }
    return dropped;
}
} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
