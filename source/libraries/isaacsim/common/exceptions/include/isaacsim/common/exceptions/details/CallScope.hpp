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

/**
 * @file
 * @brief The budget and expected run of a call that the calling thread serves for a caller elsewhere, such as a
 * remote client's call, which the waits and the routing of the simulation libraries consult.
 */

#pragma once

#include "isaacsim/common/exceptions/Export.h"

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>

namespace isaacsim
{
namespace common
{
namespace exceptions
{
namespace details
{

/**
 * @brief The data provider that a call was issued to, and the run over one stage that it expects to serve the call.
 */
struct CallTarget
{
    int64_t stageId = -1; ///< Stage the provider used when the call was accepted.
    /// The run access that served the stage when the call was accepted, as `const void*` of its
    /// `isaacsim::usd::ovstage::IRunAccess` (interfaces::details::IRunBoundData::servedRun()); null for none. Its
    /// holder keeps the access alive, as the owning pointer servedRun() returns, so that the address names no later
    /// run.
    const void* expectedRun = nullptr;
    /// The provider the call was issued to, as `const void*` of its `interfaces::details::IRunBoundData`. Only that
    /// provider checks the stage and the run; a provider that forwards the call names the one it forwards to.
    const void* provider = nullptr;
};

/**
 * @brief How the reads of a call deliver their values to a caller elsewhere, such as a server that encodes them after
 * the call returns.
 */
struct CallScopeReads
{
    /// Values that would share a buffer that the engine reuses are copied to the CPU before the read returns, so that
    /// no later engine work, nor a device copy still queued, changes them while the caller encodes them.
    bool snapshot = false;
    /// A read of listed prims without a time names its values with the type that every prim stores the attribute with
    /// (interfaces::Values::getTypeName()), when the values hold it, and refuses prims that store different types with
    /// StatusCode::eInvalidArgument, also those of one layout, such as `color3f` beside `float3`, which a read without
    /// this flag returns as one unnamed array of that layout.
    bool nameStoredTypes = false;
    /// A read without a time serves the state that a simulation published over the provider's stage, as a read at a
    /// time does, never the engine's current state: for a caller that asked for a published state by its position,
    /// such as the initial world before time zero is readable.
    bool published = false;
    /// Set by a provider that served a read of the call from the engine's current state outside a participant during a
    /// run, so that the caller can tell values it must not replace with ones derived from the stage.
    mutable bool servedLive = false;
};

/**
 * @brief What a call scope sets for the calling thread: how long its waits may last, whether its caller gave up, the
 * run it expects, and how its reads deliver their values.
 */
struct CallScopeState
{
    /// Time the call's waits end at, or no value to wait without a bound.
    std::optional<std::chrono::steady_clock::time_point> deadline;
    /// Reports whether the caller gave up on the call; empty if it cannot. Called without the waiting code's locks,
    /// from the thread that entered the scope.
    std::function<bool()> cancelled;
    /// The run the call expects to serve it, or no value.
    std::optional<CallTarget> target;
    /// How the call's reads deliver their values; admission keeps it.
    CallScopeReads reads;
};

/**
 * @brief Sets the budget and expected run of a call for the calling thread until destroyed (enterCallScope()).
 * @details Scopes nest: the innermost one applies, and destroying it restores the one it replaced. Create and destroy a
 * scope on the same thread. The scope is not copied or moved, so its state stays where currentCallScope() finds it.
 */
class ISAACSIM_COMMON_EXCEPTIONS_API CallScope
{
public:
    /** @brief Restores the scope that this one replaced, or none. */
    ~CallScope();
    CallScope(const CallScope&) = delete;
    CallScope& operator=(const CallScope&) = delete;
    CallScope(CallScope&&) = delete;
    CallScope& operator=(CallScope&&) = delete;

private:
    friend ISAACSIM_COMMON_EXCEPTIONS_API details::CallScope enterCallScope(
        std::optional<std::chrono::steady_clock::time_point>,
        std::function<bool()>,
        std::optional<details::CallTarget>,
        details::CallScopeReads);

    explicit CallScope(CallScopeState state);

    CallScopeState m_state;
    /// The scope this one replaced on the calling thread, or null.
    CallScopeState* m_previous;
};

/**
 * @brief Sets the budget and expected run of the call that the calling thread serves, until the returned scope is
 * destroyed.
 * @details Code that waits on behalf of such a call, such as a simulation's lease for a context call, waits until
 * @p deadline at most and gives up once @p cancelled reports true, without applying anything. The provider that
 * @p target names refuses the call once it no longer uses the target's stage, or the run access serving that stage is
 * no longer the expected one; other providers that the call reaches leave the target to it. Once the call is admitted
 * (admitCallScope()), the nested waits it makes run without a bound.
 * @param[in] deadline Time the call's waits end at, or no value for none.
 * @param[in] cancelled Reports whether the caller gave up on the call, or empty.
 * @param[in] target Provider the call was issued to and the run it expects to serve the call, or no value for any.
 * @param[in] reads How the call's reads deliver their values; by default as to a caller in the same process.
 * @return The scope; hold it for the call.
 */
ISAACSIM_COMMON_EXCEPTIONS_API details::CallScope enterCallScope(std::optional<std::chrono::steady_clock::time_point> deadline,
                                                                 std::function<bool()> cancelled,
                                                                 std::optional<details::CallTarget> target,
                                                                 details::CallScopeReads reads = {});

/**
 * @brief Gets the innermost call scope of the calling thread.
 * @return Its state, valid until that scope is destroyed or admitCallScope() changes it; null outside any.
 */
ISAACSIM_COMMON_EXCEPTIONS_API const details::CallScopeState* currentCallScope() noexcept;

/**
 * @brief Marks the calling thread's call as admitted: clears the deadline, the cancellation and the expected run of its
 * innermost scope, so waits nested in the admitted call, which may already have applied changes, are not cut short. How
 * its reads deliver their values (CallScopeState::reads) stays, for the reads the admitted call makes.
 * @details A caller that gives up after admission is told so by its transport; the work continues. Does nothing outside
 * a scope.
 */
ISAACSIM_COMMON_EXCEPTIONS_API void admitCallScope() noexcept;

/**
 * @brief Makes the calling thread's reads refuse prims that store a text attribute with different types, until
 * destroyed, instead of returning their values without a type name.
 * @details For a caller that reports the type of the values it reads, such as a Python `read_typed()`. Scopes nest: the
 * thread's reads refuse until its outermost scope ends. Create and destroy a scope on the same thread.
 */
class ISAACSIM_COMMON_EXCEPTIONS_API OneTypeScope
{
public:
    /** @brief Enters the scope for the calling thread. */
    OneTypeScope() noexcept;
    /** @brief Restores whether the thread was in a scope before this one. */
    ~OneTypeScope();
    OneTypeScope(const OneTypeScope&) = delete;
    OneTypeScope& operator=(const OneTypeScope&) = delete;
    OneTypeScope(OneTypeScope&&) = delete;
    OneTypeScope& operator=(OneTypeScope&&) = delete;

    /**
     * @brief Whether the calling thread is in a one-type scope.
     * @return True inside a scope of this thread.
     */
    static bool isActive() noexcept;

private:
    bool m_enclosed;
};

} // namespace details
} // namespace exceptions
} // namespace common
} // namespace isaacsim
