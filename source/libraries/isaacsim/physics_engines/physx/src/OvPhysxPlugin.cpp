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

// clang-format off
#include <isaacsim/common/logging/details/LogMacros.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
// clang-format on

#include "OvPhysxAdapter.hpp"
#include "tensors/OvPhysxEntityFactories.hpp"

#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovphysx/ovphysx_export.h>
#include <ovphysx/ovphysx_legacy.h>
#include <ovphysx/ovphysx_legacy_types.h>
#include <ovphysx/ovphysx_population.h>
#include <ovphysx/ovphysx_types.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_population.h>
#include <ovx/string_types.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace
{

const isaacsim::common::logging::Logger g_kLogger("isaacsim.physics_engines.physx");
std::mutex g_pluginMutex;
std::shared_ptr<OvPhysxAdapter> g_adapter;
bool g_started = false;

// Declared by the caller that configured the tensor device; ovphysx offers no query for it. Read on every
// entity-view access, so it may be declared after the views exist. Atomic because views read it from whichever
// thread drives the data plane.
std::atomic<int> g_tensorDeviceOrdinal{ -1 };

// Last value passed to setSuppressReadback, read by the adapter while attaching.
std::atomic<bool> g_suppressReadback{ false };

// Name the backend registers with the physics manager, and its population descriptions with the stage library.
constexpr char g_kEngineName[] = "physx";

/** @brief Own the selectors and predicates of a registered PhysX population. */
struct PhysicsPopulation
{
    ovstage_population_desc_t description{};
    std::vector<ovstage_population_selector_t> selectors;
    std::vector<std::array<ovstage_population_property_predicate_t, 2>> predicates;
};

/** @brief Register PhysX population while preserving authored Newton joint overrides. */
void registerPhysicsPopulation()
{
    // These Newton properties are optional overrides. Their schema fallbacks hide whether Newton should use an
    // authored MuJoCo value or the model builder's defaults when both engines share the populated stage.
    static const ovx_string_t s_kOverrideNames[]{ { "newton:armature", 15 },
                                                  { "newton:damping", 14 },
                                                  { "newton:friction", 15 },
                                                  { "newton:limitStiffness", 21 },
                                                  { "newton:limitDamping", 19 } };
    static const auto s_kOverrides =
        ovstage_population_property_predicate_has_name(s_kOverrideNames, std::size(s_kOverrideNames));
    static const ovstage_population_property_predicate_t s_kAuthoredTerms[]{
        ovstage_population_property_predicate_not(&s_kOverrides),
        ovstage_population_property_predicate_is_authored(),
    };
    static const auto s_kAuthoredOverrides =
        ovstage_population_property_predicate_or(s_kAuthoredTerms, std::size(s_kAuthoredTerms));

    auto population = std::make_shared<PhysicsPopulation>();
    population->description = *ovphysx_get_physics_population_desc();
    const auto& description = population->description;
    population->selectors.assign(description.selectors, description.selectors + description.selector_count);
    population->predicates.resize(population->selectors.size());
    for (size_t index = 0; index < population->selectors.size(); ++index)
    {
        auto& selector = population->selectors[index];
        auto& predicates = population->predicates[index];
        predicates = { selector.property_predicate, s_kAuthoredOverrides };
        selector.property_predicate = ovstage_population_property_predicate_and(predicates.data(), predicates.size());
    }
    population->description.selectors = population->selectors.data();
    usd::ovstage::registerPopulation(g_kEngineName, &population->description, 1, population);
}

void registerBundledSchemas()
{
    // The USD distribution stages the independently installed schema packages beside
    // its native libraries. The physics backend shares that relocatable library directory.
    const std::filesystem::path libraryPath = common::system::getModulePath(reinterpret_cast<const void*>(&activate));
    if (libraryPath.empty())
    {
        throw std::runtime_error("Unable to locate the OVPhysX backend's schema resources");
    }
    const auto root = libraryPath.parent_path() / "third-party-schemas";
    std::vector<std::string> paths = {
        (root / "physx_usd_schemas/PhysxSchema/resources").string(),
        (root / "physx_usd_schemas/OmniUsdPhysicsDeformableSchema/resources").string(),
        (root / "newton_usd_schemas").string(),
        (root / "physics_sensor_schema").string(),
        (root / "sensor_publication_schema").string(),
        (root / "robot_schema").string(),
        // OVPhysX and the OVStage adapter share a USD registry. Register rendering schemas too so
        // physics-first population does not close registration before a later rendering import.
        (root / "ovrtx_schemas").string(),
    };
    // Physics population can initialize the shared registry before any rendering scene is imported.
    for (const auto& entry : std::filesystem::recursive_directory_iterator(libraryPath.parent_path() / "ovstage-schemas"))
    {
        if (entry.is_regular_file() && entry.path().filename() == "plugInfo.json")
        {
            paths.push_back(entry.path().parent_path().string());
        }
    }
    std::vector<ovx_string_t> schemas(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        if (!std::filesystem::is_regular_file(std::filesystem::path(paths[i]) / "plugInfo.json"))
        {
            throw std::runtime_error("Missing physics schema resources: " + paths[i]);
        }
        schemas[i] = { paths[i].c_str(), paths[i].size() };
    }
    if (ovstage_population_register_usd_schemas(schemas.data(), schemas.size()) != OVSTAGE_OK)
    {
        const ovx_string_t error = ovstage_population_get_last_error();
        throw std::runtime_error(std::string("Unable to register the physics schemas: ") +
                                 std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
    }
}

} // namespace

void setTensorDeviceOrdinal(int ordinal)
{
    g_tensorDeviceOrdinal.store(ordinal, std::memory_order_relaxed);
}

int getTensorDeviceOrdinal()
{
    return g_tensorDeviceOrdinal.load(std::memory_order_relaxed);
}

bool activate()
{
    // Never let a C++ exception cross into the nanobind/C caller frames; report
    // failure as a bool the Python facade can turn into a clean error instead.
    try
    {
        std::lock_guard<std::mutex> lock(g_pluginMutex);
        if (g_started)
        {
            return true;
        }

        registerBundledSchemas();
        // Registered first: validating the description can fail, and must then leave nothing else registered.
        registerPhysicsPopulation();
        try
        {
            g_adapter = OvPhysxAdapter::create();
            size_t simulationId = g_adapter->registerWithManager(g_kEngineName);
            // Register the adapter in the global map keyed by simulationId so the
            // entity factories (create_entity(engine, entity, paths)) can find the live handle.
            storeAdapter(static_cast<int64_t>(simulationId), g_adapter);
            registerOvPhysxEntityFactories();
        }
        catch (...)
        {
            // Stages imported later must not hold the data of an engine that did not start.
            usd::ovstage::unregisterPopulation(g_kEngineName);
            throw;
        }
        g_started = true;
        return true;
    }
    catch (const std::exception& error)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "ovphysx activate failed: {}", error.what());
        return false;
    }
    catch (...)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "ovphysx activate failed: unknown error");
        return false;
    }
}

void setSuppressReadback(bool enable)
{
    // Host opt-in to PhysX DirectGPU (PxSceneFlag::eENABLE_DIRECT_GPU_API). This
    // writes a PROCESS-GLOBAL carb setting (/physics/suppressReadback) shared by
    // every ovphysx instance/scene in the process; ovphysx latches it when it
    // (re)creates a scene, so set it BEFORE that scene's first step. On a
    // GPU-dynamics scene it makes tensors GPU-resident.
    g_suppressReadback.store(enable, std::memory_order_release);
    ovphysx_config_entry_t configurationEntry{};
    configurationEntry.key_type = OVPHYSX_CONFIG_KEY_TYPE_CARBONITE;
    configurationEntry.key.carbonite_key = OVPHYSX_LITERAL("/physics/suppressReadback");
    configurationEntry.value.string_value = enable ? OVPHYSX_LITERAL("true") : OVPHYSX_LITERAL("false");
    // The scoped configuration API has no suppressReadback key.
    OVPHYSX_DEPRECATED_CALL_BEGIN
    ovphysx_set_global_config_entry(configurationEntry);
    OVPHYSX_DEPRECATED_CALL_END
}

bool isSuppressReadbackEnabled()
{
    return g_suppressReadback.load(std::memory_order_acquire);
}

void shutdown()
{
    std::lock_guard<std::mutex> lock(g_pluginMutex);
    if (!g_started)
    {
        return;
    }

    usd::ovstage::unregisterPopulation(g_kEngineName);
    unregisterOvPhysxEntityFactories();
    if (g_adapter)
    {
        size_t simulationId = g_adapter->getSimulationId();
        removeAdapterHandle(static_cast<int64_t>(simulationId));
        g_adapter->unregisterFromManager();
        g_adapter.reset();
    }
    g_started = false;
}

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
