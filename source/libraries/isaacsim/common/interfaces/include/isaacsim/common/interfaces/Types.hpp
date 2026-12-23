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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/details/ResultStorage.hpp>

#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief Signed simulation time in nanoseconds.
 */
using Timestamp = std::int64_t;

/**
 * @brief Simulation-time duration in nanoseconds; not a wall-clock duration.
 */
using Duration = std::chrono::nanoseconds;

/**
 * @brief Prim selection: one prim path, or an ordered list of prim paths that may repeat.
 * @details An implementation may also accept regular-expression paths, each expanding to its matching prims; values
 * then follow the expanded order.
 */
using Paths = std::variant<std::string, std::vector<std::string>>;

/**
 * @brief Scalar configuration value.
 */
using Parameter = std::variant<bool, std::int64_t, double, std::string>;

/** @brief Attribute definition in a composed prim schema. */
struct SchemaAttribute
{
    std::string name; ///< USD attribute name.
    std::string typeName; ///< USD value type name.
    /// Unbatched schema fallback, or nullopt if no fallback is declared.
    std::optional<std::variant<std::string, std::vector<std::string>, array::Array>> fallback;
};

/**
 * @class Values
 * @brief Attribute values, one per selected prim.
 * @details Numeric values are an Array whose leading dimension indexes prims; a zero-dimensional
 * Array is a single value. String values hold one string per prim, and string-array values hold
 * one list of strings per prim. Multi-array values hold several numeric arrays, each indexed by prim along its
 * leading dimension, for attributes made of several buffers. An implementation may broadcast a single value, or values
 * shaped as one attribute value, to every path according to the attribute's declared type; other count mismatches fail.
 *
 * Values may also name their declared attribute type, using the type names of the OV Sim Data API (the USD value
 * type names, with `<type>_array` for arrays and `opaque` for binary data): for example `color3f`, `token`,
 * `asset_array` or `timecode`. The storage alone cannot tell such types apart: a token and a string are both
 * strings, a quaternion is four floats, and a time code is a double. An implementation that tracks types may set
 * the name on reads when every row has the same declared type, and may use it on writes to choose the stored type of
 * a new attribute; others leave it unset and ignore it.
 *
 * @note Copies of numeric values share the Array buffer; copies of string values are independent.
 */
class Values
{
public:
    /**
     * @brief One string per prim.
     */
    using StringList = std::vector<std::string>;

    /**
     * @brief One list of strings per prim.
     */
    using NestedStringList = std::vector<StringList>;

    /**
     * @brief Several numeric arrays, each with one row per prim.
     */
    using ArrayList = std::vector<isaacsim::common::array::Array>;

    /**
     * @brief Storage of numeric, string, string-array or multi-array values.
     */
    using Storage = std::variant<isaacsim::common::array::Array, std::string, StringList, NestedStringList, ArrayList>;

    /**
     * @brief Constructs numeric values, keeping the array's dtype, shape and device.
     *
     * @param[in] values Numeric values.
     */
    Values(isaacsim::common::array::Array values) : m_storage(std::move(values))
    {
    }

    /**
     * @brief Constructs a single string value.
     *
     * @param[in] value String value, counted as a batch of one.
     */
    Values(std::string value) : m_storage(std::move(value))
    {
    }

    /**
     * @brief Constructs string values.
     *
     * @param[in] values One string per prim.
     */
    Values(StringList values) : m_storage(std::move(values))
    {
    }

    /**
     * @brief Constructs string values from a braced list of strings.
     *
     * @param[in] values One string per prim.
     */
    Values(std::initializer_list<std::string> values) : m_storage(StringList(values))
    {
    }

    /**
     * @brief Constructs string-array values.
     *
     * @param[in] values One list of strings per prim.
     */
    Values(NestedStringList values) : m_storage(std::move(values))
    {
    }

    /**
     * @brief Constructs multi-array values, keeping each array's dtype, shape and device.
     *
     * @param[in] values Numeric arrays, each with one row per prim.
     */
    Values(ArrayList values) : m_storage(std::move(values))
    {
    }

    /**
     * @brief Gets the batch size, i.e. the number of prims the values apply to.
     *
     * A single string or a zero-dimensional array counts as one value. A string list or nested string list
     * contributes one value per element, and an array contributes the size of its first dimension. Multi-array
     * values count as their first array, and as zero when they hold no array.
     *
     * @return Number of values (batch size).
     */
    size_t getBatchSize() const
    {
        return std::visit(
            [](const auto& value) -> size_t
            {
                using Type = std::decay_t<decltype(value)>;
                if constexpr (std::is_same_v<Type, std::string>)
                {
                    return 1;
                }
                else if constexpr (std::is_same_v<Type, isaacsim::common::array::Array>)
                {
                    return _batchSizeOf(value);
                }
                else if constexpr (std::is_same_v<Type, ArrayList>)
                {
                    return value.empty() ? 0 : _batchSizeOf(value.front());
                }
                else
                {
                    return value.size();
                }
            },
            m_storage);
    }

    /**
     * @brief Gets the declared attribute type name, such as `color3f` or `token_array`.
     *
     * @return The type name, or no value when the type is unknown or differs between rows.
     */
    const std::optional<std::string>& getTypeName() const noexcept
    {
        return m_typeName;
    }

    /**
     * @brief Sets or clears the declared attribute type name.
     *
     * @param[in] typeName Type name, or no value to clear it.
     */
    void setTypeName(std::optional<std::string> typeName)
    {
        m_typeName = std::move(typeName);
    }

    /**
     * @brief Gets the storage.
     *
     * @return Constant reference to the storage.
     */
    const Storage& getStorage() const noexcept
    {
        return m_storage;
    }

    /**
     * @brief Gets the storage.
     *
     * @return Mutable reference to the storage.
     */
    Storage& getStorage() noexcept
    {
        return m_storage;
    }

private:
    static size_t _batchSizeOf(const isaacsim::common::array::Array& value)
    {
        return value.ndim() ? static_cast<size_t>(value.shape()[0]) : 1;
    }

    Storage m_storage;
    std::optional<std::string> m_typeName;
};

/**
 * @brief Classification of an operation failure.
 * @details Success is represented by a Result holding a value, not by a status code.
 */
enum class StatusCode
{
    /**
     * @brief An argument is malformed or outside its domain.
     */
    eInvalidArgument,

    /**
     * @brief A referenced entity does not exist.
     */
    eNotFound,

    /**
     * @brief The entity to create already exists.
     */
    eAlreadyExists,

    /**
     * @brief A write collides with another write.
     */
    eWriteConflict,

    /**
     * @brief A value lies outside the supported range.
     */
    eOutOfRange,

    /**
     * @brief The system is not in the state the operation requires.
     */
    ePreconditionFailed,

    /**
     * @brief The operation did not complete in time.
     */
    eTimeout,

    /**
     * @brief The operation is not supported by this implementation.
     */
    eNotSupported,

    /**
     * @brief An unrecoverable implementation failure occurred.
     */
    eInternalError,

    /**
     * @brief Data was lost or corrupted.
     */
    eDataLoss,

    /**
     * @brief The caller cancelled the operation. Nothing was applied unless the operation says otherwise.
     */
    eCancelled,

    /**
     * @brief The service or endpoint is not available, for example closed or unreachable; nothing was applied.
     */
    eUnavailable,

    /**
     * @brief A bounded resource is full, or a request exceeds a size limit. A full resource may accept the same
     * request later.
     */
    eResourceExhausted,

    /**
     * @brief The outcome of a write could not be determined; later calls report the same failure.
     */
    eAmbiguousWrite,

    /**
     * @brief The endpoint stopped serving its participant after a failure it could not contain.
     */
    eFenced,

    /**
     * @brief The run stopped normally, so the operation can no longer take effect.
     */
    eStopped,
};

/**
 * @brief Typed scalar value (boolean, 64-bit integer, double, or string) retained in failure diagnostics.
 */
using DetailValue = std::variant<bool, std::int64_t, double, std::string>;

/**
 * @brief Named failure diagnostics, such as the failing participant or an original traceback.
 */
using StatusDetails = std::map<std::string, DetailValue>;

/**
 * @brief Operation failure returned by fallible interfaces.
 */
struct Status
{
    /**
     * @brief Failure classification.
     */
    StatusCode code = StatusCode::eInternalError;

    /**
     * @brief Human-readable explanation of the failure.
     */
    std::string message{};

    /**
     * @brief Named diagnostics, such as the failing participant or an original traceback.
     */
    StatusDetails details{};
};

/**
 * @class StatusError
 * @brief Exception carrying a failed Status, for code that reports failures by throwing.
 * @details Derives from IsaacSimException, so callers can catch every Isaac Sim exception through one base.
 * Python bindings translate it to isaacsim.common.exceptions.StatusError with code and details attributes.
 * The class is header-only, so a StatusError thrown in one shared library and caught in another relies on the
 * C++ runtime matching type information by name, as libstdc++ and MSVC do.
 */
class StatusError : public isaacsim::common::exceptions::IsaacSimException
{
public:
    /**
     * @brief Constructs the exception from a failed status.
     *
     * @param[in] status The failed status; its message becomes the exception message.
     */
    explicit StatusError(Status status)
        : isaacsim::common::exceptions::IsaacSimException(status.message), m_status(std::move(status))
    {
    }

    /**
     * @brief Gets the failed status, including its code and diagnostic details.
     *
     * @return Constant reference to the failed status.
     */
    const Status& getStatus() const noexcept
    {
        return m_status;
    }

private:
    Status m_status;
};

/**
 * @class Unexpected
 * @brief Explicit failure tag from which a failed Result is constructed.
 * @details A failed Result can only be constructed from an Unexpected.
 */
class Unexpected
{
public:
    /**
     * @brief Wraps a failure to return as a Result.
     *
     * @param[in] failure Failure to wrap.
     */
    explicit Unexpected(Status failure) : m_status(std::move(failure))
    {
    }

    /**
     * @brief Gets the wrapped failure.
     *
     * @return Mutable reference to the wrapped failure.
     */
    Status& getStatus() noexcept
    {
        return m_status;
    }

    /**
     * @brief Gets the wrapped failure.
     *
     * @return Constant reference to the wrapped failure.
     */
    const Status& getStatus() const noexcept
    {
        return m_status;
    }

private:
    Status m_status;
};

/**
 * @class Result
 * @brief Value-or-Status result of a fallible interface call.
 * @details A default-constructed Result<void> is a success. Non-void results require a value or Unexpected.
 * getValue() throws StatusError on failure; getError() requires a failed result.
 * Assignment preserves an active value or error even when payload construction throws.
 * Copy/move assignment requires the corresponding payload operations and a nothrow move
 * constructor for at least one alternative. Same-alternative assignment may modify its payload before throwing.
 *
 * @tparam Value Type of the value held on success with a nonthrowing destructor, or void when success carries no value.
 */
template <class Value>
class [[nodiscard]] Result
{
    static_assert(!std::is_array_v<Value> && !std::is_same_v<std::remove_cv_t<Value>, Unexpected>,
                  "Result value type must not be an array or Unexpected.");

public:
    /**
     * @brief Constructs a success; available only for Result<void>.
     *
     * @tparam Type Value type of the Result, used only to restrict this constructor.
     */
    template <class Type = Value, std::enable_if_t<std::is_void_v<Type>, int> = 0>
    Result() noexcept : m_data(std::in_place_index<0>)
    {
    }

    /**
     * @brief Constructs a success from anything implicitly convertible to the value type.
     *
     * @tparam Source Type of the source value.
     *
     * @param[in] value Source of the held value.
     */
    template <class Source,
              std::enable_if_t<std::conjunction_v<std::is_convertible<Source&&, details::StoredValue<Value>>,
                                                  std::negation<std::is_same<std::decay_t<Source>, Result>>,
                                                  std::negation<std::is_same<std::decay_t<Source>, Unexpected>>>,
                               int> = 0>
    Result(Source&& value) : m_data(std::in_place_index<0>, std::forward<Source>(value))
    {
    }

    /**
     * @brief Constructs a failure holding the tagged status.
     *
     * @param[in] failure Tagged failure to hold.
     */
    Result(const Unexpected& failure) : m_data(std::in_place_index<1>, failure.getStatus())
    {
    }

    /**
     * @brief Constructs a failure by transferring the tagged status.
     * @param[in] failure Tagged failure to transfer.
     */
    Result(Unexpected&& failure) noexcept(std::is_nothrow_move_constructible_v<Status>)
        : m_data(std::in_place_index<1>, std::move(failure.getStatus()))
    {
    }

    /**
     * @brief Assigns a success from a compatible value.
     * @tparam Source Type of the source value.
     * @param[in] value Value to assign.
     * @return This result.
     * @details Requires safe alternative replacement and construction and assignment from Source.
     * When Value lacks a nothrow move constructor, value must not refer into the held error.
     */
    template <class Source,
              std::enable_if_t<!std::is_void_v<Value> && !std::is_same_v<std::decay_t<Source>, Result> &&
                                   !std::is_same_v<std::decay_t<Source>, Unexpected> &&
                                   std::is_constructible_v<details::StoredValue<Value>, Source&&> &&
                                   std::is_assignable_v<details::StoredValue<Value>&, Source&&> &&
                                   (std::is_nothrow_constructible_v<details::StoredValue<Value>, Source&&> ||
                                    std::is_nothrow_move_constructible_v<details::StoredValue<Value>> ||
                                    std::is_nothrow_move_constructible_v<Status>),
                               int> = 0>
    Result& operator=(Source&& value)
    {
        m_data.assignValue(std::forward<Source>(value));
        return *this;
    }

    /**
     * @brief Assigns a failure from a tagged status.
     * @tparam Failure Unexpected reference type, used to select copy or move assignment.
     * @tparam Source Status reference type selected from Failure.
     * @param[in] failure Tagged failure to assign.
     * @return This result.
     * @details Requires safe alternative replacement and construction and assignment of the status.
     */
    template <class Failure,
              class Source = std::conditional_t<std::is_lvalue_reference_v<Failure> ||
                                                    std::is_const_v<std::remove_reference_t<Failure>>,
                                                const Status&,
                                                Status&&>,
              std::enable_if_t<std::is_same_v<std::decay_t<Failure>, Unexpected> &&
                                   std::is_constructible_v<Status, Source> && std::is_assignable_v<Status&, Source> &&
                                   (std::is_nothrow_constructible_v<Status, Source> ||
                                    std::is_nothrow_move_constructible_v<details::StoredValue<Value>> ||
                                    std::is_nothrow_move_constructible_v<Status>),
                               int> = 0>
    Result& operator=(Failure&& failure)
    {
        m_data.assignError(static_cast<Source>(failure.getStatus()));
        return *this;
    }

    /**
     * @brief Checks whether the call succeeded, independently of the held value.
     *
     * @return True on success, false on failure.
     */
    bool hasValue() const noexcept
    {
        return m_data.hasValue();
    }

    /**
     * @brief Checks whether the call succeeded.
     * @details A successful Result<bool> holding false still converts to true.
     *
     * @return True on success, false on failure.
     */
    explicit operator bool() const noexcept
    {
        return hasValue();
    }

    /**
     * @brief Gets the held value, or checks success for a void result.
     * @return Mutable reference to the value, or void.
     * @throws StatusError The result failed; the exception retains the status and diagnostics.
     */
    decltype(auto) getValue() &
    {
        if (!hasValue())
        {
            throw StatusError(m_data.getError());
        }
        if constexpr (!std::is_void_v<Value>)
        {
            return m_data.getValue();
        }
    }

    /**
     * @brief Gets the held value, or checks success for a void result.
     * @return Constant reference to the value, or void.
     * @throws StatusError The result failed; the exception retains the status and diagnostics.
     */
    decltype(auto) getValue() const&
    {
        if (!hasValue())
        {
            throw StatusError(m_data.getError());
        }
        if constexpr (!std::is_void_v<Value>)
        {
            return m_data.getValue();
        }
    }

    /**
     * @brief Gets the held value for transfer, or checks success for a void result.
     * @return Rvalue reference to the value, or void.
     * @throws StatusError The result failed; the exception takes ownership of its status.
     */
    decltype(auto) getValue() &&
    {
        if (!hasValue())
        {
            throw StatusError(std::move(m_data.getError()));
        }
        if constexpr (!std::is_void_v<Value>)
        {
            return std::move(m_data.getValue());
        }
    }

    /**
     * @brief Gets the held value from a constant temporary, or checks success for a void result.
     * @return Constant rvalue reference to the value, or void.
     * @throws StatusError The result failed; the exception retains the status and diagnostics.
     */
    decltype(auto) getValue() const&&
    {
        if (!hasValue())
        {
            throw StatusError(m_data.getError());
        }
        if constexpr (!std::is_void_v<Value>)
        {
            return std::move(m_data.getValue());
        }
    }

    /**
     * @brief Gets the held failure.
     *
     * @return Mutable reference to the held failure.
     *
     * @pre hasValue() is false.
     */
    Status& getError() & noexcept
    {
        assert(!hasValue());
        return m_data.getError();
    }

    /**
     * @brief Gets the held failure.
     *
     * @return Constant reference to the held failure.
     *
     * @pre hasValue() is false.
     */
    const Status& getError() const& noexcept
    {
        assert(!hasValue());
        return m_data.getError();
    }

private:
    details::ResultStorage<Value, Status> m_data;
};

/**
 * @brief Simulation lifecycle states.
 * @details A created simulation enters ePaused before an explicit start. Stopping moves it to the terminal
 * eCompleted state and leaves an existing eFailed state unchanged. eUnspecified represents an unconfirmed
 * observation rather than a runtime transition.
 */
enum class SimulationState : std::int32_t
{
    /**
     * @brief The state has not been observed or confirmed.
     */
    eUnspecified = 0,

    /**
     * @brief Constructed and not yet ready to run.
     */
    eCreated = 1,

    /**
     * @brief The simulation is executing.
     */
    eRunning = 2,

    /**
     * @brief The simulation stopped normally; terminal.
     */
    eCompleted = 3,

    /**
     * @brief The simulation stopped because of a failure; terminal.
     */
    eFailed = 4,

    /**
     * @brief The simulation is paused and waiting to be started or stepped.
     */
    ePaused = 5,
};

/**
 * @brief Exact activations per second, expressed as a fraction rather than a floating-point value.
 */
struct RationalRate
{
    /**
     * @brief Positive numerator of the activation frequency in Hz.
     */
    std::uint64_t numerator = 60;

    /**
     * @brief Positive denominator of the activation frequency in Hz.
     */
    std::uint64_t denominator = 1;
};

/**
 * @brief Cadence and minimum output latency of one participant's view.
 * @details Omitting rate describes reactive activation. A fixed cadence uses an exact rational rate.
 */
struct SimulationViewContext
{
    /**
     * @brief Identity of an existing attachment configured by the application.
     */
    std::string identity;

    /**
     * @brief Exact activation frequency in Hz; omission selects reactive activation.
     */
    std::optional<RationalRate> rate = std::nullopt;

    /**
     * @brief Configured minimum output latency; omission means zero.
     */
    std::optional<Duration> latency = std::nullopt;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
