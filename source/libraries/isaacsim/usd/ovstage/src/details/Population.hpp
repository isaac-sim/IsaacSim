// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <ovstage/ovstage_population.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{
/** @brief Population descriptions registered under one name, such as a physics engine's. */
struct RegisteredPopulation
{
    /** @brief Registry key: the registered name in lowercase. */
    std::string name;
    /** @brief Top-level descriptions; what they point at is kept alive by owner. */
    std::vector<ovstage_population_desc_t> descriptions;
    /** @brief Keeps the storage the descriptions point at alive; null for static data. */
    std::shared_ptr<const void> owner;
    /** @brief Registration order; set by registerPopulation(). */
    uint64_t sequence = 0;
};

/**
 * @brief A registration in use; while any lease on it remains, removing or replacing it waits before releasing its
 * owner.
 */
using PopulationLease = std::shared_ptr<const RegisteredPopulation>;

/**
 * @brief Register packaged schemas once with OVStage's internal USD runtime.
 * @details Must run before any component initializes the shared schema registry.
 * @throws std::runtime_error if resources cannot be located or registered.
 * @throws std::filesystem::filesystem_error if resource directories cannot be read.
 */
void ensurePopulationSchemasRegistered();
/**
 * @brief Convert a population name to its registry key.
 * @param[in] name Registered name, matched case-insensitively.
 * @return The name in lowercase.
 */
std::string getPopulationKey(const std::string& name);
/**
 * @brief Check that OVStage accepts descriptions by populating a scratch stage with them.
 * @param[in] population Descriptions to check.
 * @throws std::invalid_argument If OVStage rejects them.
 */
void validatePopulation(const RegisteredPopulation& population);
/**
 * @brief Register descriptions under a name, replacing an earlier registration of the name.
 * @details Validates the descriptions first. The replaced owner is released on the calling thread once no lease uses
 * it, so the caller must hold no lease of the name and no lock a lease holder waits for.
 * @param[in] population Descriptions and their owner; its name must be a registry key.
 * @throws std::invalid_argument If OVStage rejects the descriptions.
 */
void registerPopulation(RegisteredPopulation population);
/**
 * @brief Remove the registration of a name.
 * @details Releases the owner on the calling thread once no lease uses it, as registerPopulation() does.
 * @param[in] key Registry key.
 * @return True if a registration was removed.
 */
bool unregisterPopulation(const std::string& key);
/**
 * @brief Find the registration of a name.
 * @param[in] key Registry key.
 * @return A lease on the registration, or null.
 */
PopulationLease findPopulation(const std::string& key);
/**
 * @brief Get every registration.
 * @return Leases on the registrations, in registration order.
 */
std::vector<PopulationLease> getPopulations();
/**
 * @brief Enqueue population with bundled schema properties and defaults.
 * @param[in] instance Destination native stage.
 * @param[in] source Filename when fromFile is true; otherwise USDA text.
 * @param[in] fromFile Select file or string population.
 * @param[in] registered Registered descriptions to populate in the same call. A column that several registrations
 * derive, as OVStage judges a conflict, is derived by the first registered, since OVStage rejects a column derived
 * twice in one call; a warning names the column when the later rules differ.
 * @return Native enqueue result; the caller must check it and wait for completion.
 * @details Requires prior schema registration. Publishes at ordinal 1 and time 0.
 */
ovstage_population_enqueue_result_t populateStage(ovstage_instance_t* instance,
                                                  const std::string& source,
                                                  bool fromFile,
                                                  const std::vector<PopulationLease>& registered);
/**
 * @brief Enqueue repopulation of a stage's USD source with registered descriptions only.
 * @details Rewrites every attribute the descriptions select from USD at time 0; rendering data the descriptions do
 * not select keeps its values.
 * @param[in] instance Native stage populated from USD.
 * @param[in] ordinal Write ordinal above the stage's write floor.
 * @param[in] population Descriptions to populate.
 * @return Native enqueue result; the caller must check it and wait for completion.
 */
ovstage_population_enqueue_result_t repopulateStage(ovstage_instance_t* instance,
                                                    ovstage_ordinal_t ordinal,
                                                    const RegisteredPopulation& population);
} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
