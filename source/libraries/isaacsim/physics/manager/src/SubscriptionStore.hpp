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

#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace manager
{
namespace details
{

/**
 * @brief Subscription that one simulation backend issued for a manager-level subscription.
 */
struct SimulationSubscription
{
    /** @brief Simulation that issued the subscription. */
    registration::SimulationId simulationId;

    /** @brief Identifier the simulation returned for the subscription. */
    registration::SubscriptionId subscriptionId;
};

/**
 * @class SubscriptionStore
 * @brief Thread-safe map from a manager-level subscription identifier to its per-simulation subscriptions.
 */
class SubscriptionStore
{
public:
    /**
     * @brief Stores per-simulation subscriptions under a new manager-level identifier.
     *
     * @param[in] subscriptions Per-simulation subscriptions to store.
     * @return New identifier, starting at 1 and increasing with each call.
     */
    registration::SubscriptionId add(std::vector<SimulationSubscription>&& subscriptions)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const registration::SubscriptionId id = m_nextId;
        m_nextId = registration::SubscriptionId(m_nextId.id + 1);
        m_subscriptions.emplace(id, std::move(subscriptions));
        return id;
    }

    /**
     * @brief Removes a manager-level identifier and returns its per-simulation subscriptions.
     *
     * @param[in] id Identifier returned by add().
     * @return Stored subscriptions, or an empty vector if @p id is unknown or already removed.
     */
    std::vector<SimulationSubscription> remove(registration::SubscriptionId id)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const auto iterator = m_subscriptions.find(id);
        if (iterator == m_subscriptions.end())
        {
            return {};
        }
        std::vector<SimulationSubscription> subscriptions = std::move(iterator->second);
        m_subscriptions.erase(iterator);
        return subscriptions;
    }

private:
    /** @brief Guards every member. */
    std::mutex m_mutex;

    /** @brief Identifier that the next add() call returns. */
    registration::SubscriptionId m_nextId{ 1 };

    /** @brief Per-simulation subscriptions by manager-level identifier. */
    std::unordered_map<registration::SubscriptionId, std::vector<SimulationSubscription>, registration::SubscriptionIdHash>
        m_subscriptions;
};

} // namespace details
} // namespace manager
} // namespace physics
} // namespace isaacsim
