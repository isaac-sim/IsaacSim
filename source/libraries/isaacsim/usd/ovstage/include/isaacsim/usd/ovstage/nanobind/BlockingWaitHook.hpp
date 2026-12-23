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
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <nanobind/nanobind.h>

#include <atomic>
#include <cstdint>
#include <exception>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace bindings
{

/**
 * @brief PyGILState_Check(), resolved when the hook is installed. The stable ABI that the bindings use does not declare
 * it. Each binding module that includes this header has its own copy.
 */
inline std::atomic<int (*)()> g_holdsInterpreterLock{ nullptr };

/**
 * @brief Runs a simulation wait without the interpreter lock, so a native participant that runs Python, such as a
 * Python-backed physics engine, is not blocked by a caller that waits for it.
 * @details Threads that do not hold the lock, including those that never ran Python, wait as they are. Python
 * subinterpreters are not supported: once one has existed, PyGILState_Check() reports the lock as held on every
 * thread that has a thread state.
 * @param[in] state Argument for @p wait.
 * @param[in] wait Wait to run.
 */
inline void waitWithoutInterpreterLock(void* state, void (*wait)(void* state))
{
    const auto holdsLock = g_holdsInterpreterLock.load();
    if (holdsLock == nullptr || !Py_IsInitialized() || PyGILState_GetThisThreadState() == nullptr || holdsLock() == 0)
    {
        wait(state);
        return;
    }
    nanobind::gil_scoped_release release;
    wait(state);
}

/**
 * @brief Installs waitWithoutInterpreterLock() as the blocking-wait hook of isaacsim.usd.ovstage, and removes it at
 * interpreter exit. Call it from a binding module's initialization.
 * @details Several modules may call it; the first one installs its hook and the others keep it. A module whose
 * interpreter-lock check cannot be resolved installs nothing, so its waits keep the lock.
 */
inline void installBlockingWaitHook()
{
    namespace nb = nanobind;
    try
    {
        const nb::module_ ctypes = nb::module_::import_("ctypes");
        const nb::object address =
            ctypes.attr("cast")(ctypes.attr("pythonapi").attr("PyGILState_Check"), ctypes.attr("c_void_p")).attr("value");
        g_holdsInterpreterLock.store(reinterpret_cast<int (*)()>(nb::cast<uintptr_t>(address)));
        if (!exchangeBlockingWaitHook(nullptr, &waitWithoutInterpreterLock))
        {
            return;
        }
        // Remove only this module's hook, before the interpreter finalizes, so no thread calls into it afterwards.
        nb::module_::import_("atexit").attr("register")(
            nb::cpp_function([] { exchangeBlockingWaitHook(&waitWithoutInterpreterLock, nullptr); }));
    }
    catch (const std::exception&)
    {
        // Without the check the hook cannot tell whether a thread holds the lock; waits then keep it.
        g_holdsInterpreterLock.store(nullptr);
    }
}

} // namespace bindings
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
