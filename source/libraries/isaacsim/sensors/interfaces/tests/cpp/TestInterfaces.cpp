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
 * @brief Tests the ovsensors string helpers and the handle that owns a sensor provider.
 */

#include <doctest/doctest.h>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/interfaces/Strings.hpp>
#include <ovsensors/ovsensors.h>
#include <ovsensors/ovsensors_provider.h>

#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::sensors::interfaces;

namespace
{

/** @brief The context pointers of the bundles that destroyCounted was called with, in call order. */
std::vector<ovsensors_provider_context_t*> g_destroyed;

void destroyCounted(ovsensors_provider_t bundle)
{
    g_destroyed.push_back(bundle.context);
}

/** @brief The context pointer that stands for the provider numbered by @p id. */
ovsensors_provider_context_t* contextOf(int& id)
{
    return reinterpret_cast<ovsensors_provider_context_t*>(&id);
}

/** @brief A provider whose bundle carries @p id as its context, so a destroy call names the provider it destroyed. */
SensorProvider countedProvider(int& id)
{
    SensorProvider provider;
    provider.bundle.context = contextOf(id);
    provider.destroy = destroyCounted;
    return provider;
}

} // namespace

TEST_CASE("statusName names every ovsensors status, and one that ovsensors does not define by its number")
{
    const std::vector<std::pair<ovsensors_api_status_t, std::string>> table = {
        { OVSENSORS_API_SUCCESS, "SUCCESS" },
        { OVSENSORS_API_ERROR, "ERROR" },
        { OVSENSORS_API_TIMEOUT, "TIMEOUT" },
        { OVSENSORS_API_INVALID_ARGUMENT, "INVALID_ARGUMENT" },
        { OVSENSORS_API_INVALID_HANDLE, "INVALID_HANDLE" },
        { OVSENSORS_API_BUSY, "BUSY" },
        { OVSENSORS_API_NOT_SUPPORTED, "NOT_SUPPORTED" },
        { OVSENSORS_API_OUT_OF_MEMORY, "OUT_OF_MEMORY" },
        { OVSENSORS_API_OP_FAILED, "OP_FAILED" },
        { OVSENSORS_API_RESET_REQUIRED, "RESET_REQUIRED" },
        { OVSENSORS_API_NOT_ATTACHED, "NOT_ATTACHED" },
        { OVSENSORS_API_INTERNAL, "INTERNAL" },
    };
    for (const auto& entry : table)
    {
        const int code = static_cast<int>(entry.first);
        CAPTURE(code);
        CHECK(statusName(entry.first) == entry.second);
    }
    // The unknown values stay inside the enumeration's value range (0..127), where the conversion is defined.
    CHECK(statusName(static_cast<ovsensors_api_status_t>(11)) == "unknown status 11");
    CHECK(statusName(static_cast<ovsensors_api_status_t>(42)) == "unknown status 42");
}

TEST_CASE("view borrows a string's characters, and toString copies them back")
{
    SUBCASE("an empty string is a null view of length zero")
    {
        const std::string empty;
        const ovx_string_t text = view(empty);
        CHECK(text.ptr == nullptr);
        CHECK(text.length == 0);
        CHECK(toString(text).empty());
    }

    SUBCASE("a nonempty string is viewed in place, embedded nulls included")
    {
        const std::string original("Imu\0Sensor", 10);
        const ovx_string_t text = view(original);
        CHECK(text.ptr == original.data());
        CHECK(text.length == original.size());
        CHECK(toString(text) == original);
    }

    SUBCASE("a null view or a view of length zero copies to an empty string")
    {
        CHECK(toString(ovx_string_t{ nullptr, 5 }).empty());
        CHECK(toString(ovx_string_t{ "abc", 0 }).empty());
    }

    SUBCASE("toString copies only the viewed length")
    {
        CHECK(toString(ovx_string_t{ "abcdef", 3 }) == "abc");
    }
}

TEST_CASE("a SensorProvider binds nothing, observes no physics bodies and may write the stage unless set otherwise")
{
    const SensorProvider provider;
    CHECK(provider.bundle.vtable == nullptr);
    CHECK(provider.bundle.context == nullptr);
    CHECK(provider.destroy == nullptr);
    CHECK(provider.bind == nullptr);
    CHECK_FALSE(provider.observesPhysicsBodies);
    CHECK(provider.writesStage);
}

TEST_CASE("an empty SensorProviderHandle holds nothing and destroys nothing")
{
    g_destroyed.clear();
    {
        SensorProviderHandle handle;
        CHECK_FALSE(handle.holds());
        CHECK(handle.get() == nullptr);
        CHECK_FALSE(handle.release().has_value());
    }
    CHECK(g_destroyed.empty());
}

TEST_CASE("a SensorProviderHandle destroys the provider it still holds exactly once")
{
    g_destroyed.clear();
    int id = 0;
    {
        SensorProviderHandle handle(countedProvider(id));
        REQUIRE(handle.holds());
        REQUIRE(handle.get() != nullptr);
        CHECK(handle.get()->bundle.context == contextOf(id));
        CHECK(handle.get()->destroy == &destroyCounted);
        CHECK(g_destroyed.empty());
    }
    CHECK(g_destroyed == std::vector<ovsensors_provider_context_t*>{ contextOf(id) });
}

TEST_CASE("a SensorProviderHandle without a destroy function drops its provider without calling one")
{
    g_destroyed.clear();
    int id = 0;
    {
        SensorProvider provider = countedProvider(id);
        provider.destroy = nullptr;
        SensorProviderHandle handle(provider);
        CHECK(handle.holds());
    }
    CHECK(g_destroyed.empty());
}

TEST_CASE("release hands the provider to the caller and leaves the handle empty")
{
    g_destroyed.clear();
    int id = 0;
    std::optional<SensorProvider> released;
    {
        SensorProviderHandle handle(countedProvider(id));
        released = handle.release();
        CHECK_FALSE(handle.holds());
        CHECK(handle.get() == nullptr);
        CHECK_FALSE(handle.release().has_value());
    }
    REQUIRE(released.has_value());
    CHECK(released->bundle.context == contextOf(id));
    CHECK(g_destroyed.empty());
}

TEST_CASE("moving a SensorProviderHandle transfers the provider and empties the source")
{
    g_destroyed.clear();
    int id = 0;
    {
        SensorProviderHandle source(countedProvider(id));
        SensorProviderHandle target(std::move(source));
        CHECK_FALSE(source.holds()); // NOLINT(bugprone-use-after-move): the move contract empties the source.
        CHECK(source.get() == nullptr); // NOLINT(bugprone-use-after-move)
        REQUIRE(target.holds());
        CHECK(target.get()->bundle.context == contextOf(id));
        CHECK(g_destroyed.empty());
    }
    CHECK(g_destroyed == std::vector<ovsensors_provider_context_t*>{ contextOf(id) });
}

TEST_CASE("move assignment destroys the target's provider, then takes the source's")
{
    g_destroyed.clear();
    int first = 0;
    int second = 0;
    {
        SensorProviderHandle target(countedProvider(first));
        SensorProviderHandle source(countedProvider(second));
        target = std::move(source);
        CHECK(g_destroyed == std::vector<ovsensors_provider_context_t*>{ contextOf(first) });
        CHECK_FALSE(source.holds()); // NOLINT(bugprone-use-after-move): the move contract empties the source.
        REQUIRE(target.holds());
        CHECK(target.get()->bundle.context == contextOf(second));
    }
    CHECK(g_destroyed == std::vector<ovsensors_provider_context_t*>{ contextOf(first), contextOf(second) });
}

TEST_CASE("move-assigning a SensorProviderHandle to itself keeps its provider")
{
    g_destroyed.clear();
    int id = 0;
    {
        SensorProviderHandle handle(countedProvider(id));
        SensorProviderHandle& alias = handle;
        handle = std::move(alias);
        CHECK(g_destroyed.empty());
        REQUIRE(handle.holds());
        CHECK(handle.get()->bundle.context == contextOf(id));
    }
    CHECK(g_destroyed == std::vector<ovsensors_provider_context_t*>{ contextOf(id) });
}
