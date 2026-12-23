// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "Population.hpp"

#include "DerivedColumns.hpp"
#include "StageConventionWrite.hpp"

#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population_expression.h>

#include <algorithm>
#include <cctype>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{
#include "OvrtxSchemaNames.hpp"

namespace
{
const isaacsim::common::logging::Logger g_kLogger("isaacsim.usd.ovstage");

std::mutex g_populationMutex;
// Notified, under g_populationMutex, when a lease on a registration ends.
std::condition_variable g_leaseEnded;
std::map<std::string, std::shared_ptr<const RegisteredPopulation>> g_populations;

/** @brief Share a registration with a caller; ending the lease never releases the registration's owner. */
PopulationLease lease(std::shared_ptr<const RegisteredPopulation> population)
{
    const auto* raw = population.get();
    return PopulationLease(raw,
                           [held = std::move(population)](const RegisteredPopulation*) mutable
                           {
                               {
                                   std::lock_guard<std::mutex> lock(g_populationMutex);
                                   held.reset();
                               }
                               g_leaseEnded.notify_all();
                           });
}

/**
 * @brief Release a registration taken out of the registry on this thread, once no lease uses it.
 * @details Its owner may be a Python object, so it is released by the thread that removed or replaced it, never
 * while a caller holds its own locks around a lease.
 */
void release(std::unique_lock<std::mutex>& lock, std::shared_ptr<const RegisteredPopulation> population)
{
    g_leaseEnded.wait(lock, [&] { return population.use_count() == 1; });
    lock.unlock();
    population.reset();
}

} // namespace

void ensurePopulationSchemasRegistered()
{
    static std::once_flag s_registration;
    std::call_once(
        s_registration,
        []
        {
            const auto libraryPath =
                common::system::getModulePath(reinterpret_cast<const void*>(&ensurePopulationSchemasRegistered));
            if (libraryPath.empty())
            {
                throw std::runtime_error("Unable to locate OVStage schema resources");
            }
            std::vector<std::string> paths;
            for (const auto* directory : { "third-party-schemas", "ovstage-schemas" })
            {
                const auto root = libraryPath.parent_path() / directory;
                for (const auto& entry : std::filesystem::recursive_directory_iterator(root))
                {
                    if (entry.path().filename() == "plugInfo.json" && entry.is_regular_file())
                    {
                        paths.push_back(entry.path().string());
                    }
                }
            }
            if (paths.empty())
            {
                throw std::runtime_error("No OVStage schema manifests found beside " + libraryPath.string());
            }
            std::sort(paths.begin(), paths.end());
            std::vector<ovx_string_t> manifests;
            manifests.reserve(paths.size());
            for (const auto& path : paths)
            {
                manifests.push_back({ path.c_str(), path.size() });
            }
            if (ovstage_population_register_usd_schemas(manifests.data(), manifests.size()) != OVSTAGE_OK)
            {
                const auto error = ovstage_population_get_last_error();
                throw std::runtime_error("Unable to register OVStage schemas: " +
                                         std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
            }
        });
}

std::string getPopulationKey(const std::string& name)
{
    std::string key = name;
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char c) { return std::tolower(c); });
    return key;
}

void validatePopulation(const RegisteredPopulation& population)
{
    ensurePopulationSchemasRegistered();
    ovstage_instance_desc_t description{};
    ovstage_instance_t* instance = nullptr;
    if (ovstage_create_instance(&description, &instance) != OVSTAGE_OK)
    {
        throw std::runtime_error("Unable to create an OVStage instance to validate population '" + population.name + "'");
    }
    const std::unique_ptr<ovstage_instance_t, decltype(&ovstage_destroy_instance)> owner(
        instance, ovstage_destroy_instance);
    // OVStage rejects a malformed description, or one that conflicts with others in the same call, when an operation
    // using it is enqueued; import with every registration, as a later import does, with this one last.
    std::vector<PopulationLease> populations;
    for (auto& registered : getPopulations())
    {
        if (registered->name != population.name)
        {
            populations.push_back(std::move(registered));
        }
    }
    populations.push_back(PopulationLease(&population, [](const RegisteredPopulation*) {}));
    const std::string scratchStage = "#usda 1.0\ndef Xform \"World\"\n{\n}\n";
    const auto enqueued = populateStage(instance, scratchStage, false, populations);
    populations.clear();
    if (enqueued.status != OVSTAGE_OK ||
        ovstage_population_wait_op(instance, enqueued.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) != OVSTAGE_OK)
    {
        const auto error = ovstage_population_get_last_error();
        throw std::invalid_argument(
            "OVStage rejects the population descriptions of '" + population.name +
            "' with the registered ones: " + std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
    }
}

void registerPopulation(RegisteredPopulation population)
{
    validatePopulation(population);
    static uint64_t s_sequence = 0;
    std::unique_lock<std::mutex> lock(g_populationMutex);
    population.sequence = ++s_sequence;
    auto& entry = g_populations[population.name];
    auto replaced = std::move(entry);
    entry = std::make_shared<const RegisteredPopulation>(std::move(population));
    if (replaced)
    {
        release(lock, std::move(replaced));
    }
}

bool unregisterPopulation(const std::string& key)
{
    std::unique_lock<std::mutex> lock(g_populationMutex);
    const auto found = g_populations.find(key);
    if (found == g_populations.end())
    {
        return false;
    }
    auto removed = std::move(found->second);
    g_populations.erase(found);
    release(lock, std::move(removed));
    return true;
}

PopulationLease findPopulation(const std::string& key)
{
    std::lock_guard<std::mutex> lock(g_populationMutex);
    const auto found = g_populations.find(key);
    return found == g_populations.end() ? nullptr : lease(found->second);
}

std::vector<PopulationLease> getPopulations()
{
    std::vector<PopulationLease> populations;
    {
        std::lock_guard<std::mutex> lock(g_populationMutex);
        // Reserved first, so a failed allocation cannot end a lease while the registry lock is held.
        populations.reserve(g_populations.size());
        for (const auto& [key, population] : g_populations)
        {
            populations.push_back(lease(population));
        }
    }
    std::sort(populations.begin(), populations.end(),
              [](const PopulationLease& left, const PopulationLease& right) { return left->sequence < right->sequence; });
    return populations;
}

ovstage_population_enqueue_result_t populateStage(ovstage_instance_t* instance,
                                                  const std::string& source,
                                                  bool fromFile,
                                                  const std::vector<PopulationLease>& registered)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Population.populateStage");

    // checkSimulationStage() reads the simulation stage convention's fields, and renderers read the units and axis;
    // UsdAnimation reads the authored start of the animation.
    std::vector<ovx_string_t> stageMetadata;
    for (const auto field : stageConventionFields())
    {
        stageMetadata.push_back({ field.data(), field.size() });
    }
    stageMetadata.push_back({ "startTimeCode", 13 });
    stageMetadata.push_back({ "timeCodesPerSecond", 18 });
    std::vector<ovx_string_t> apiSchemas;
    for (const auto name : g_kOvrtxApiSchemas)
    {
        apiSchemas.push_back({ name.data(), name.size() });
    }
    std::vector<ovx_string_t> typedSchemas;
    for (const auto name : g_kOvrtxTypedSchemas)
    {
        typedSchemas.push_back({ name.data(), name.size() });
    }
    auto schemas = apiSchemas;
    schemas.insert(schemas.end(), typedSchemas.begin(), typedSchemas.end());
    ovstage_population_selector_t selectors[3]{};
    // Every authored property, light and render settings prims included: the rendering domain populates the built-in
    // properties of those prims in its own representation, which population makes a selector's values agree with, and
    // populates no other property of theirs, such as a dome light's guideRadius or a custom attribute.
    selectors[0].prim_predicate = ovstage_population_prim_predicate_all();
    selectors[0].property_predicate = ovstage_population_property_predicate_is_authored();
    // Composed apiSchemas keep applied names no registered schema declares, such as IsaacRobotAPI.
    const ovx_string_t apiSchemaMetadata[]{ { "apiSchemas", 10 } };
    selectors[1].prim_predicate = ovstage_population_prim_predicate_has_metadata(apiSchemaMetadata, 1);
    selectors[1].property_predicate = ovstage_population_property_predicate_none();
    selectors[1].prim_metadata_paths = apiSchemaMetadata;
    selectors[1].prim_metadata_path_count = 1;
    // Select OVRTX declarations, including defaults and multiple-apply properties.
    // Built-in rendering properties remain owned by their domain.
    const ovstage_population_prim_predicate_t ovrtxPredicates[]{
        ovstage_population_prim_predicate_has_type(typedSchemas.data(), typedSchemas.size()),
        ovstage_population_prim_predicate_has_applied_schema(apiSchemas.data(), apiSchemas.size()),
        ovstage_population_prim_predicate_has_applied_schema_in_namespace(apiSchemas.data(), apiSchemas.size()),
    };
    selectors[2].prim_predicate = ovstage_population_prim_predicate_or(ovrtxPredicates, 3);
    // Physical camera exposure is opt-in. Importing its fallbacks overrides the renderer's
    // exposure settings, even for cameras that never authored exposure controls.
    const ovx_string_t exposureNamespace[]{ { "exposure", 8 } };
    const auto exposure = ovstage_population_property_predicate_in_namespace(exposureNamespace, 1);
    const ovstage_population_property_predicate_t exposurePredicates[]{
        ovstage_population_property_predicate_is_authored(),
        ovstage_population_property_predicate_not(&exposure),
    };
    const ovstage_population_property_predicate_t propertyPredicates[]{
        ovstage_population_property_predicate_declared_by_schema(schemas.data(), schemas.size()),
        ovstage_population_property_predicate_or(exposurePredicates, 2),
    };
    selectors[2].property_predicate = ovstage_population_property_predicate_and(propertyPredicates, 2);

    std::vector<ovstage_population_desc_t> descriptions(1);
    descriptions[0].domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
    descriptions[0].selectors = selectors;
    descriptions[0].selector_count = 3;
    descriptions[0].stage_metadata_paths = stageMetadata.data();
    descriptions[0].stage_metadata_path_count = stageMetadata.size();
    // OVStage rejects a column that two descriptions of one call derive, so the first registration to derive a column
    // keeps it, and later ones drop their rules for it. A registration may derive one column with several rules, as
    // OvPhysX does for prims of different types.
    std::vector<const RegisteredPopulation*> populations;
    for (const auto& population : registered)
    {
        populations.push_back(population.get());
    }
    std::vector<ColumnConflict> conflicts;
    const auto dropped = planDerivedColumns(populations, conflicts);
    for (const auto& conflict : conflicts)
    {
        if (!conflict.equivalent)
        {
            ISAACSIM_LOG_WARN(g_kLogger,
                              "Populations '{}' and '{}' derive column '{}' differently; '{}' derives it, as it "
                              "registered first",
                              conflict.kept, conflict.dropped, conflict.column, conflict.kept);
        }
    }
    std::deque<std::vector<ovstage_population_selector_t>> selectorCopies;
    std::deque<std::vector<ovstage_population_derived_property_t>> ruleCopies;
    for (size_t index = 0; index < populations.size(); ++index)
    {
        for (auto description : populations[index]->descriptions)
        {
            auto& copies =
                selectorCopies.emplace_back(description.selectors, description.selectors + description.selector_count);
            for (auto& selector : copies)
            {
                auto& rules = ruleCopies.emplace_back();
                for (size_t rule = 0; rule < selector.derived_property_count; ++rule)
                {
                    if (!dropped[index].count(view(selector.derived_properties[rule].name)))
                    {
                        rules.push_back(selector.derived_properties[rule]);
                    }
                }
                selector.derived_properties = rules.data();
                selector.derived_property_count = rules.size();
            }
            description.selectors = copies.data();
            descriptions.push_back(description);
        }
    }
    const ovx_string_t text{ source.c_str(), source.size() };
    return fromFile ? ovstage_population_open_usd_from_file_with_desc(
                          instance, text, 1, 0.0, descriptions.data(), descriptions.size()) :
                      ovstage_population_open_usd_from_string_with_desc(
                          instance, text, 1, 0.0, descriptions.data(), descriptions.size());
}

ovstage_population_enqueue_result_t repopulateStage(ovstage_instance_t* instance,
                                                    ovstage_ordinal_t ordinal,
                                                    const RegisteredPopulation& population)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Population.repopulateStage");

    // Rendering data stays out of the call, so a later direct edit of it is not reset from USD.
    return ovstage_population_repopulate_usd_with_desc(
        instance, ordinal, 0.0, population.descriptions.data(), population.descriptions.size());
}
} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
