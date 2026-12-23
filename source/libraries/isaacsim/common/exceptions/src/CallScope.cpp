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

#include "isaacsim/common/exceptions/details/CallScope.hpp"

#include <cassert>
#include <chrono>
#include <functional>
#include <optional>
#include <utility>

namespace isaacsim
{
namespace common
{
namespace exceptions
{
namespace details
{

namespace
{

/// The calling thread's innermost scope. One definition for the process: every library reads the same scope.
thread_local CallScopeState* g_currentScope = nullptr;

/// Whether the calling thread is in a OneTypeScope, also one definition for the process.
thread_local bool g_oneType = false;

} // namespace

CallScope::CallScope(CallScopeState state) : m_state(std::move(state)), m_previous(g_currentScope)
{
    g_currentScope = &m_state;
}

CallScope::~CallScope()
{
    // Scopes end innermost first, on the thread that entered them.
    assert(g_currentScope == &m_state);
    g_currentScope = m_previous;
}

CallScope enterCallScope(std::optional<std::chrono::steady_clock::time_point> deadline,
                         std::function<bool()> cancelled,
                         std::optional<CallTarget> target,
                         CallScopeReads reads)
{
    return CallScope(CallScopeState{ deadline, std::move(cancelled), target, reads });
}

const CallScopeState* currentCallScope() noexcept
{
    return g_currentScope;
}

void admitCallScope() noexcept
{
    if (g_currentScope)
    {
        g_currentScope->deadline.reset();
        g_currentScope->cancelled = nullptr;
        g_currentScope->target.reset();
    }
}

OneTypeScope::OneTypeScope() noexcept : m_enclosed(g_oneType)
{
    g_oneType = true;
}

OneTypeScope::~OneTypeScope()
{
    g_oneType = m_enclosed;
}

bool OneTypeScope::isActive() noexcept
{
    return g_oneType;
}

} // namespace details
} // namespace exceptions
} // namespace common
} // namespace isaacsim
