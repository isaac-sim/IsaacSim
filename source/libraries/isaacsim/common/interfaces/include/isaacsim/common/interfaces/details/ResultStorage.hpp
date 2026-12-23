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

/**
 * @file
 * @brief Internal storage of Result, not part of the public API.
 */

/// @cond INTERNAL

#include <cassert>
#include <memory>
#include <new>
#include <type_traits>
#include <utility>
#include <variant>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

// A void success uses a trivial placeholder so the same lifetime and rollback rules apply.
template <class Value>
using StoredValue = std::conditional_t<std::is_void_v<Value>, std::monostate, Value>;

// C++17 special members cannot use enable_if directly. These empty bases make
// unavailable operations visible to type traits without instantiating their bodies.
template <bool Enabled>
struct ResultCopyConstruction
{
};

template <>
struct ResultCopyConstruction<false>
{
    ResultCopyConstruction() = default;
    ResultCopyConstruction(const ResultCopyConstruction&) = delete;
    ResultCopyConstruction(ResultCopyConstruction&&) = default;
    ResultCopyConstruction& operator=(const ResultCopyConstruction&) = default;
    ResultCopyConstruction& operator=(ResultCopyConstruction&&) = default;
};

template <bool Enabled>
struct ResultMoveConstruction
{
};

template <>
struct ResultMoveConstruction<false>
{
    ResultMoveConstruction() = default;
    ResultMoveConstruction(const ResultMoveConstruction&) = default;
    ResultMoveConstruction(ResultMoveConstruction&&) = delete;
    ResultMoveConstruction& operator=(const ResultMoveConstruction&) = default;
    ResultMoveConstruction& operator=(ResultMoveConstruction&&) = default;
};

template <bool Enabled>
struct ResultCopyAssignment
{
};

template <>
struct ResultCopyAssignment<false>
{
    ResultCopyAssignment() = default;
    ResultCopyAssignment(const ResultCopyAssignment&) = default;
    ResultCopyAssignment(ResultCopyAssignment&&) = default;
    ResultCopyAssignment& operator=(const ResultCopyAssignment&) = delete;
    ResultCopyAssignment& operator=(ResultCopyAssignment&&) = default;
};

template <bool Enabled>
struct ResultMoveAssignment
{
};

template <>
struct ResultMoveAssignment<false>
{
    ResultMoveAssignment() = default;
    ResultMoveAssignment(const ResultMoveAssignment&) = default;
    ResultMoveAssignment(ResultMoveAssignment&&) = default;
    ResultMoveAssignment& operator=(const ResultMoveAssignment&) = default;
    ResultMoveAssignment& operator=(ResultMoveAssignment&&) = delete;
};

// Owns exactly one union member. The outer ResultStorage constrains special members.
template <class Value, class Error>
class ResultStorageCore
{
public:
    using Success = StoredValue<Value>;

    static_assert(std::is_nothrow_destructible_v<Success> && std::is_nothrow_destructible_v<Error>,
                  "Result alternatives must have nonthrowing destructors.");

    template <class... Args>
    explicit ResultStorageCore(std::in_place_index_t<0>,
                               Args&&... args) noexcept(std::is_nothrow_constructible_v<Success, Args...>)
        : m_data(std::in_place_index<0>, std::forward<Args>(args)...), m_hasValue(true)
    {
    }

    template <class... Args>
    explicit ResultStorageCore(std::in_place_index_t<1>,
                               Args&&... args) noexcept(std::is_nothrow_constructible_v<Error, Args...>)
        : m_data(std::in_place_index<1>, std::forward<Args>(args)...), m_hasValue(false)
    {
    }

    ResultStorageCore(const ResultStorageCore& other) noexcept(
        std::is_nothrow_copy_constructible_v<Success>&& std::is_nothrow_copy_constructible_v<Error>)
        : m_hasValue(other.m_hasValue)
    {
        if (m_hasValue)
        {
            _construct(m_data.value, other.m_data.value);
        }
        else
        {
            _construct(m_data.error, other.m_data.error);
        }
    }

    ResultStorageCore(ResultStorageCore&& other) noexcept(
        std::is_nothrow_move_constructible_v<Success>&& std::is_nothrow_move_constructible_v<Error>)
        : m_hasValue(other.m_hasValue)
    {
        if (m_hasValue)
        {
            _construct(m_data.value, std::move(other.m_data.value));
        }
        else
        {
            _construct(m_data.error, std::move(other.m_data.error));
        }
    }

    ~ResultStorageCore()
    {
        if (m_hasValue)
        {
            m_data.value.~Success();
        }
        else
        {
            m_data.error.~Error();
        }
    }

    ResultStorageCore& operator=(const ResultStorageCore& other) noexcept(
        std::is_nothrow_copy_constructible_v<Success>&& std::is_nothrow_copy_assignable_v<Success>&&
            std::is_nothrow_copy_constructible_v<Error>&& std::is_nothrow_copy_assignable_v<Error>)
    {
        if (this != &other)
        {
            if (other.m_hasValue)
            {
                assignValue(other.m_data.value);
            }
            else
            {
                assignError(other.m_data.error);
            }
        }
        return *this;
    }

    ResultStorageCore& operator=(ResultStorageCore&& other) noexcept(
        std::is_nothrow_move_constructible_v<Success>&& std::is_nothrow_move_assignable_v<Success>&&
            std::is_nothrow_move_constructible_v<Error>&& std::is_nothrow_move_assignable_v<Error>)
    {
        if (this != &other)
        {
            if (other.m_hasValue)
            {
                assignValue(std::move(other.m_data.value));
            }
            else
            {
                assignError(std::move(other.m_data.error));
            }
        }
        return *this;
    }

    bool hasValue() const noexcept
    {
        return m_hasValue;
    }

    Success& getValue() noexcept
    {
        assert(m_hasValue);
        return m_data.value;
    }

    const Success& getValue() const noexcept
    {
        assert(m_hasValue);
        return m_data.value;
    }

    Error& getError() noexcept
    {
        assert(!m_hasValue);
        return m_data.error;
    }

    const Error& getError() const noexcept
    {
        assert(!m_hasValue);
        return m_data.error;
    }

    template <class Source>
    void assignValue(Source&& value)
    {
        if (m_hasValue)
        {
            m_data.value = std::forward<Source>(value);
        }
        else
        {
            _replace(m_data.value, m_data.error, std::forward<Source>(value));
            m_hasValue = true;
        }
    }

    template <class Source>
    void assignError(Source&& error)
    {
        if (m_hasValue)
        {
            _replace(m_data.error, m_data.value, std::forward<Source>(error));
            m_hasValue = false;
        }
        else
        {
            m_data.error = std::forward<Source>(error);
        }
    }

private:
    template <class Target, class... Args>
    static void _construct(Target& target, Args&&... args)
    {
        ::new (const_cast<void*>(static_cast<const volatile void*>(std::addressof(target))))
            Target(std::forward<Args>(args)...);
    }

    // Follow reinit-expected: construct without throwing, stage the replacement, or
    // preserve the old alternative with a nothrow move and restore it on failure.
    template <class Target, class Previous, class Source>
    static void _replace(Target& target, Previous& previous, Source&& source)
    {
        if constexpr (std::is_nothrow_move_constructible_v<Target>)
        {
            // Source can refer into the previous alternative. Consume it while
            // that alternative is still alive, even when construction cannot throw.
            Target temporary(std::forward<Source>(source));
            previous.~Previous();
            _construct(target, std::move(temporary));
        }
        else if constexpr (std::is_nothrow_constructible_v<Target, Source&&>)
        {
            previous.~Previous();
            _construct(target, std::forward<Source>(source));
        }
        else
        {
            static_assert(std::is_nothrow_move_constructible_v<Previous>);
            Previous temporary(std::move(previous));
            previous.~Previous();
            try
            {
                _construct(target, std::forward<Source>(source));
            }
            catch (...)
            {
                _construct(previous, std::move(temporary));
                throw;
            }
        }
    }

    union Data
    {
        Data() noexcept
        {
        }

        template <class... Args>
        explicit Data(std::in_place_index_t<0>, Args&&... args) : value(std::forward<Args>(args)...)
        {
        }

        template <class... Args>
        explicit Data(std::in_place_index_t<1>, Args&&... args) : error(std::forward<Args>(args)...)
        {
        }

        ~Data()
        {
        }

        Success value;
        Error error;
    };

    Data m_data;
    bool m_hasValue;
};

// Error is parameterized only internally to exercise allocating-error behavior on
// every host, including hosts where the production Status has a nothrow move.
// MSVC's default multiple-inheritance layout adds padding between the empty
// constraint bases unless empty-base optimization is explicitly enabled.
template <class Value, class Error>
#if defined(_MSC_VER)
class __declspec(empty_bases) ResultStorage
#else
class ResultStorage
#endif
    : public ResultStorageCore<Value, Error>,
      private ResultCopyConstruction<std::is_copy_constructible_v<StoredValue<Value>> && std::is_copy_constructible_v<Error>>,
      private ResultMoveConstruction<std::is_move_constructible_v<StoredValue<Value>> && std::is_move_constructible_v<Error>>,
      private ResultCopyAssignment<
          std::is_copy_constructible_v<StoredValue<Value>> && std::is_copy_assignable_v<StoredValue<Value>> &&
          std::is_copy_constructible_v<Error> && std::is_copy_assignable_v<Error> &&
          (std::is_nothrow_move_constructible_v<StoredValue<Value>> || std::is_nothrow_move_constructible_v<Error>)>,
      private ResultMoveAssignment<
          std::is_move_constructible_v<StoredValue<Value>> && std::is_move_assignable_v<StoredValue<Value>> &&
          std::is_move_constructible_v<Error> && std::is_move_assignable_v<Error> &&
          (std::is_nothrow_move_constructible_v<StoredValue<Value>> || std::is_nothrow_move_constructible_v<Error>)>
{
public:
    using ResultStorageCore<Value, Error>::ResultStorageCore;
};

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim

/// @endcond
