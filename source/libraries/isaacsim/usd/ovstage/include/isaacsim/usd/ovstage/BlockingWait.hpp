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
#include <isaacsim/usd/ovstage/Export.h>

#include <exception>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

/**
 * @brief Function that runs a blocking wait, such as one that releases an interpreter lock around it.
 * @details It must call @p wait with @p state exactly once, on the calling thread, and return after it returns.
 */
using BlockingWaitHook = void (*)(void* state, void (*wait)(void* state));

/**
 * @brief Installs @p hook as the function that runBlockingWait() calls if @p expected is installed.
 * @details Python bindings install one that releases the global interpreter lock while waiting, so a thread holding
 * it never blocks a simulation whose engine needs it. Exchanging against the expected hook lets several modules
 * install the same behavior, each removing only its own.
 * @param[in] expected Hook that must be installed for the exchange, or null for none.
 * @param[in] hook Function to install, or null to remove @p expected.
 * @return True if @p hook was installed.
 */
ISAACSIM_USD_OVSTAGE_API bool exchangeBlockingWaitHook(BlockingWaitHook expected, BlockingWaitHook hook) noexcept;

/**
 * @brief Runs a blocking wait through the installed hook, or directly without one.
 * @details A simulation waits through it for a publication in progress or for a pause, so no thread waits for one
 * while it holds the interpreter lock. The hook may release and retake that lock around the wait, so the caller must
 * hold no lock that a thread holding the interpreter lock may wait for, and must own any Python-owned data it uses
 * after the wait, which another Python thread may change meanwhile. Client prim methods are a documented exception:
 * they use their array arguments in place (see the isaacsim.client.prims documentation).
 * @param[in] state Argument for @p wait.
 * @param[in] wait Wait to run.
 */
ISAACSIM_USD_OVSTAGE_API void runBlockingWait(void* state, void (*wait)(void* state));

/**
 * @brief Runs a blocking wait through runBlockingWait() and returns its result.
 * @details Exceptions from @p wait propagate to the caller, outside the hook. The caller's obligations are those of
 * runBlockingWait().
 * @param[in] wait Callable to run.
 * @return What @p wait returns.
 * @throws std::logic_error If the installed hook returned without running @p wait.
 */
template <class Wait>
auto blockingWait(Wait&& wait) -> std::invoke_result_t<Wait&>
{
    using Result = std::invoke_result_t<Wait&>;
    struct State
    {
        std::remove_reference_t<Wait>* wait;
        std::optional<std::conditional_t<std::is_void_v<Result>, bool, Result>> result;
        std::exception_ptr failure;
    } state{ &wait, std::nullopt, nullptr };
    runBlockingWait(&state,
                    [](void* opaque)
                    {
                        auto& current = *static_cast<State*>(opaque);
                        try
                        {
                            if constexpr (std::is_void_v<Result>)
                            {
                                (*current.wait)();
                                current.result.emplace(true);
                            }
                            else
                            {
                                current.result.emplace((*current.wait)());
                            }
                        }
                        catch (...)
                        {
                            current.failure = std::current_exception();
                        }
                    });
    if (state.failure)
    {
        std::rethrow_exception(state.failure);
    }
    if (!state.result)
    {
        throw std::logic_error("The blocking-wait hook returned without running the wait");
    }
    if constexpr (!std::is_void_v<Result>)
    {
        return std::move(*state.result);
    }
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
