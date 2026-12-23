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

#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unordered_map.h>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <utility>

namespace isaacsim
{
namespace physics
{
namespace registration
{
namespace details
{

namespace nb = nanobind;

/**
 * @brief Own a Python callable from C++ and release it with the GIL held.
 *
 * The std::function holding this wrapper may be copied or destroyed by C++ (simulation snapshots,
 * teardown, reassignment) on a thread that does not hold the GIL; touching the reference count
 * there corrupts the interpreter state. Hold it through std::shared_ptr so copies share one holder
 * and only the final release, which acquires the GIL, touches the reference count.
 */
struct GilSafeCallable
{
    nb::callable function;

    explicit GilSafeCallable(nb::callable callable) : function(std::move(callable))
    {
    }

    GilSafeCallable(const GilSafeCallable&) = delete;
    GilSafeCallable& operator=(const GilSafeCallable&) = delete;

    ~GilSafeCallable()
    {
        if (!Py_IsInitialized())
        {
            // A holder outliving the interpreter (static storage destroyed by exit handlers) must not take the
            // GIL of a finalized interpreter; leak the reference instead.
            static_cast<void>(function.release());
            return;
        }
        nb::gil_scoped_acquire globalInterpreterLockAcquire;
        function.reset();
    }
};

/**
 * @brief Report a malformed Python callback return value as an unraisable error; requires the GIL.
 *
 * Mirrors how a Python exception raised by the callback is handled, so a malformed return value
 * fails the call instead of escaping as a C++ exception or being silently misread.
 *
 * @param callbackName Name of the Python callback whose return value was malformed.
 * @param context Object description passed to the unraisable hook, such as the queried prim path.
 * @param error Exception that describes what was malformed.
 * @param type Python exception type to report, TypeError by default.
 */
inline void discardMalformedReturnAsUnraisable(const char* callbackName,
                                               const char* context,
                                               const std::exception& error,
                                               PyObject* type = PyExc_TypeError) noexcept
{
    // Build the context first: a failure here sets an error that the PyErr_Clear below drops.
    PyObject* contextObject = PyUnicode_FromString(context);
    PyErr_Clear();
    PyErr_Format(type, "%s returned a malformed value: %s", callbackName, error.what());
    PyErr_WriteUnraisable(contextObject);
    Py_XDECREF(contextObject);
}

} // namespace details
} // namespace registration
} // namespace physics
} // namespace isaacsim

// Make the registration strong types transparent to Python. Python retains the
// pre-strong-type integer surface while C++ keeps distinct identifier types.
namespace nanobind
{
namespace detail
{

template <>
struct type_caster<isaacsim::physics::registration::SubscriptionId>
{
    NB_TYPE_CASTER(isaacsim::physics::registration::SubscriptionId, const_name("int"))

    bool from_python(handle source, uint8_t flags, cleanup_list* cleanup) noexcept
    {
        make_caster<size_t> caster;
        if (!caster.from_python(source, flags, cleanup))
        {
            return false;
        }
        value = isaacsim::physics::registration::SubscriptionId(caster.value);
        return true;
    }

    static handle from_cpp(isaacsim::physics::registration::SubscriptionId subscriptionId,
                           rv_policy policy,
                           cleanup_list* cleanup) noexcept
    {
        return make_caster<size_t>::from_cpp(subscriptionId.id, policy, cleanup);
    }
};

template <>
struct type_caster<isaacsim::physics::registration::PathToken>
{
    NB_TYPE_CASTER(isaacsim::physics::registration::PathToken, const_name("int"))

    bool from_python(handle source, uint8_t flags, cleanup_list* cleanup) noexcept
    {
        make_caster<uint64_t> caster;
        if (!caster.from_python(source, flags, cleanup))
        {
            return false;
        }
        value = isaacsim::physics::registration::PathToken(caster.value);
        return true;
    }

    static handle from_cpp(isaacsim::physics::registration::PathToken pathToken,
                           rv_policy policy,
                           cleanup_list* cleanup) noexcept
    {
        return make_caster<uint64_t>::from_cpp(pathToken.path, policy, cleanup);
    }
};

} // namespace detail
} // namespace nanobind
