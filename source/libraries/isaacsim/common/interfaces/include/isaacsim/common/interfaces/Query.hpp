// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>

#include <initializer_list>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{
class QueryAccess;
struct QueryCacheEntry;

/** @brief Predicate operators of a Query, including ones an implementation may not support. */
enum class QueryOperation
{
    /** @brief The attribute is stored on the prim. */
    eHas,
    /** @brief The attribute value is one of the listed values. */
    eIn,
    /** @brief The attribute value contains the operand. */
    eContains,
    /** @brief The attribute value starts with the literal operand. */
    ePrefix,
    /** @brief The attribute value is less than the operand. */
    eLess,
    /** @brief The attribute value is less than or equal to the operand. */
    eLessEqual,
    /** @brief The attribute value is greater than the operand. */
    eGreater,
    /** @brief The attribute value is greater than or equal to the operand. */
    eGreaterEqual,
};

/** @brief Owned predicate description; operands retain path order and duplicates. */
struct QueryPredicate
{
    /** @brief Attribute the predicate tests. */
    std::string attribute;
    /** @brief Predicate operator. */
    QueryOperation operation;
    /** @brief No operand for eHas, a string list for eIn, eContains and ePrefix, or a number for comparisons. */
    std::variant<std::monostate, std::vector<std::string>, double> operand;
    /** @brief Whether the predicate result is negated. */
    bool negated = false;
};
} // namespace details

/**
 * @class Query
 * @brief Reusable conjunction of data-API predicates, with no execution on construction.
 * @details A Query with no predicates selects all prims. A path list is one non-negated IN predicate over
 * usd-path; its order and duplicates define the order of read results and the rows of writes. An implementation
 * that does not support an operator fails the operation that executes the Query. Copies share the description
 * until a builder modifies one of them.
 */
class Query
{
public:
    /** @brief Select all prims. */
    Query() : m_state(std::make_shared<State>())
    {
    }

    /**
     * @brief Select an ordered path list, preserving repeated paths.
     * @param[in] paths Prim paths; an empty list selects no prims.
     */
    explicit Query(std::vector<std::string> paths) : Query()
    {
        in("usd-path", std::move(paths));
    }

    /**
     * @brief Select a single path or an ordered path list.
     * @param[in] paths One prim path, or prim paths in result order.
     */
    explicit Query(const Paths& paths) : Query()
    {
        if (const auto* path = std::get_if<std::string>(&paths))
        {
            in("usd-path", { *path });
        }
        else
        {
            in("usd-path", std::get<std::vector<std::string>>(paths));
        }
    }

    /**
     * @brief Select an ordered path list given as an initializer list.
     * @param[in] paths Prim paths in result order.
     */
    explicit Query(std::initializer_list<std::string> paths) : Query(std::vector<std::string>(paths))
    {
    }

    /**
     * @brief Select one path.
     * @param[in] path Prim path.
     */
    explicit Query(std::string path) : Query()
    {
        std::vector<std::string> paths;
        paths.emplace_back(std::move(path));
        in("usd-path", std::move(paths));
    }

    /**
     * @brief Select one path given as a C string.
     * @param[in] path Prim path. A null pointer makes the Query invalid, and executing it fails.
     */
    explicit Query(const char* path) : Query()
    {
        if (path)
        {
            in("usd-path", std::vector<std::string>{ path });
        }
        else
        {
            m_state->invalidReason = "Query path must not be null";
        }
    }

    /**
     * @brief Share the description of another Query; later edits of either copy do not affect the other.
     */
    Query(const Query&) noexcept = default;
    /**
     * @brief Share the description of another Query; later edits of either copy do not affect the other.
     * @return This Query.
     */
    Query& operator=(const Query&) noexcept = default;

    /**
     * @brief Share the description of another Query, leaving the source valid and unchanged.
     * @param[in] other Query to share.
     */
    Query(Query&& other) noexcept : m_state(other.m_state)
    {
    }

    /**
     * @brief Share the description of another Query, leaving the source valid and unchanged.
     * @param[in] other Query to share.
     * @return This Query.
     */
    Query& operator=(Query&& other) noexcept
    {
        m_state = other.m_state;
        return *this;
    }

    /**
     * @brief Require that the attribute is stored on the prim, whatever its value.
     * @param[in] attribute Attribute name.
     * @return This Query.
     */
    Query& has(std::string_view attribute)
    {
        return _append(attribute, details::QueryOperation::eHas, std::monostate{});
    }

    /**
     * @brief Require that the attribute value is one of the listed values.
     * @details For usd-path, the listed paths also define the order of results and rows.
     * @param[in] attribute Attribute name.
     * @param[in] values Accepted values.
     * @return This Query.
     */
    Query& in(std::string_view attribute, std::vector<std::string> values)
    {
        return _append(attribute, details::QueryOperation::eIn, std::move(values));
    }

    /**
     * @brief Require that the attribute value contains a value.
     * @details An implementation can reject this predicate with StatusCode::eNotSupported when it executes the Query.
     * @param[in] attribute Attribute name.
     * @param[in] value Contained value.
     * @return This Query.
     */
    Query& contains(std::string_view attribute, std::string_view value)
    {
        return _append(attribute, details::QueryOperation::eContains, std::vector<std::string>{ std::string(value) });
    }

    /**
     * @brief Require that the attribute value starts with a literal prefix.
     * @details The prefix is not interpreted as a glob or regular expression.
     * @param[in] attribute Attribute name.
     * @param[in] value Prefix.
     * @return This Query.
     */
    Query& prefix(std::string_view attribute, std::string_view value)
    {
        return _append(attribute, details::QueryOperation::ePrefix, std::vector<std::string>{ std::string(value) });
    }

    /**
     * @brief Require that the numeric attribute value is less than a value.
     * @details Support is checked when the Query is executed.
     * @param[in] attribute Attribute name.
     * @param[in] value Value to compare with.
     * @return This Query.
     */
    Query& lt(std::string_view attribute, double value)
    {
        return _append(attribute, details::QueryOperation::eLess, value);
    }

    /**
     * @brief Require that the numeric attribute value is less than or equal to a value.
     * @details Support is checked when the Query is executed.
     * @param[in] attribute Attribute name.
     * @param[in] value Value to compare with.
     * @return This Query.
     */
    Query& le(std::string_view attribute, double value)
    {
        return _append(attribute, details::QueryOperation::eLessEqual, value);
    }

    /**
     * @brief Require that the numeric attribute value is greater than a value.
     * @details Support is checked when the Query is executed.
     * @param[in] attribute Attribute name.
     * @param[in] value Value to compare with.
     * @return This Query.
     */
    Query& gt(std::string_view attribute, double value)
    {
        return _append(attribute, details::QueryOperation::eGreater, value);
    }

    /**
     * @brief Require that the numeric attribute value is greater than or equal to a value.
     * @details Support is checked when the Query is executed.
     * @param[in] attribute Attribute name.
     * @param[in] value Value to compare with.
     * @return This Query.
     */
    Query& ge(std::string_view attribute, double value)
    {
        return _append(attribute, details::QueryOperation::eGreaterEqual, value);
    }

    /**
     * @brief Negate the preceding predicate.
     * @details Without a preceding predicate, the Query becomes invalid, and executing it fails.
     * @return This Query.
     */
    Query& negate()
    {
        auto& state = _edit();
        if (state.predicates.empty())
        {
            state.invalidReason = "Query::negate requires a preceding predicate";
        }
        else
        {
            state.predicates.back().negated = true;
        }
        return *this;
    }

private:
    friend class details::QueryAccess;

    /** @brief Shared immutable description between mutations, with one opaque runtime cache. */
    struct State
    {
        std::vector<details::QueryPredicate> predicates;
        std::string invalidReason;
        std::shared_ptr<details::QueryCacheEntry> cache;
    };

    State& _edit()
    {
        if (m_state.use_count() != 1)
        {
            auto replacement = std::make_shared<State>();
            replacement->predicates = m_state->predicates;
            replacement->invalidReason = m_state->invalidReason;
            m_state = std::move(replacement);
        }
        else
        {
            std::atomic_store(&m_state->cache, std::shared_ptr<details::QueryCacheEntry>{});
        }
        return *m_state;
    }

    // The operand initializes the predicate's variant directly: moving a variant that holds no vector made GCC 13 warn
    // that the vector's storage may be read uninitialized.
    template <class Operand>
    Query& _append(std::string_view attribute, details::QueryOperation operation, Operand&& operand)
    {
        _edit().predicates.push_back({ std::string(attribute), operation, std::forward<Operand>(operand), false });
        return *this;
    }

    std::shared_ptr<State> m_state;
};

/**
 * @brief Construct an explicit ordered prim-path selection.
 * @details Requires a path list, including for a single prim. Order and duplicates have the same meaning as in
 * Query(paths).
 * @param[in] paths Prim paths in result order; an empty list selects no prims.
 * @return A Query that selects @p paths.
 */
// NOLINTNEXTLINE(readability-identifier-naming): Public selection factory, named like Query and the Python PrimPaths.
inline Query PrimPaths(std::vector<std::string> paths)
{
    return Query(std::move(paths));
}

} // namespace interfaces
} // namespace common
} // namespace isaacsim
