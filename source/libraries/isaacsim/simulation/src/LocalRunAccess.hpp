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
#include "SimulationViewImpl.hpp"

#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/simulation/details/LocalExecution.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

/**
 * @brief Access to a local simulation for code that uses its stage outside the simulation.
 * @details Attribute writes through the stage, such as a USD context's, are outside-in input to the run, which
 * LocalExecution::writeInput() stages at pipeline position zero. Contexts over the stage take its leases for their
 * calls, and tell from servedRun() whether the simulation still serves the stage as the run they expect.
 */
class LocalRunAccess final : public ::isaacsim::usd::ovstage::IRunAccess, public interfaces::details::IRunBoundData
{
public:
    /**
     * @brief Creates access to an execution.
     * @param[in] execution Execution of the simulation; held weakly, so the stage registry does not keep it alive.
     */
    explicit LocalRunAccess(std::weak_ptr<LocalExecution> execution) : m_execution(std::move(execution))
    {
    }

    /** @copydoc isaacsim::usd::ovstage::IRunAccess::runCommands */
    std::shared_ptr<::isaacsim::usd::ovstage::details::RunCommands> runCommands() const override
    {
        const auto execution = m_execution.lock();
        return execution ? execution->runCommands() : nullptr;
    }

    /** @copydoc isaacsim::usd::ovstage::IRunAccess::beforeFirstStart */
    bool beforeFirstStart() const override
    {
        const auto execution = m_execution.lock();
        return execution && execution->beforeFirstStart();
    }

    /** @copydoc isaacsim::usd::ovstage::IRunAccess::writeInput */
    interfaces::Result<void> writeInput(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> time) override
    {
        auto execution = _lock();
        if (!execution)
        {
            return interfaces::Unexpected(std::move(execution.getError()));
        }
        if (auto allowed = rejectReserved(paths, attribute); !allowed)
        {
            return allowed;
        }
        if (auto allowed = rejectStructuralInput(attribute); !allowed)
        {
            return allowed;
        }
        return execution.getValue()->writeInput(paths, attribute, values, time);
    }

    /** @copydoc isaacsim::usd::ovstage::IRunAccess::writeInputBatch */
    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                             std::optional<interfaces::Timestamp> time) override
    {
        auto execution = _lock();
        if (!execution)
        {
            return interfaces::Unexpected(std::move(execution.getError()));
        }
        for (const auto& write : writes)
        {
            if (auto allowed = rejectReserved(write.paths, write.attribute); !allowed)
            {
                return allowed;
            }
            if (auto allowed = rejectStructuralInput(write.attribute); !allowed)
            {
                return allowed;
            }
        }
        return execution.getValue()->writeInputBatch(writes, time);
    }

    /** @copydoc isaacsim::usd::ovstage::IRunAccess::acquire */
    interfaces::Result<::isaacsim::usd::ovstage::RunLease> acquire() override
    {
        auto execution = _lock();
        if (!execution)
        {
            return interfaces::Unexpected(std::move(execution.getError()));
        }
        return execution.getValue()->acquireOwner();
    }

    /** @copydoc isaacsim::usd::ovstage::IRunAccess::enterActivation */
    interfaces::Result<::isaacsim::usd::ovstage::RunLease> enterActivation() override
    {
        auto execution = _lock();
        if (!execution)
        {
            return interfaces::Unexpected(std::move(execution.getError()));
        }
        return execution.getValue()->enterActivationCall();
    }

    /**
     * @brief Get this access, as the simulation's Simulation::servedRun() gives it.
     * @return This access, owned by the simulation's store; null once the simulation's close() has begun or the
     * execution no longer exists.
     */
    std::shared_ptr<const void> servedRun() const override
    {
        const auto execution = m_execution.lock();
        return execution ? execution->servedRun() : nullptr;
    }

    /** @copydoc interfaces::details::IRunBoundData::servedStageId */
    int64_t servedStageId() const override
    {
        const auto execution = m_execution.lock();
        return execution ? execution->servedStageId() : -1;
    }

private:
    /** @brief The execution, or ePreconditionFailed once it no longer exists. */
    interfaces::Result<std::shared_ptr<LocalExecution>> _lock() const
    {
        if (auto execution = m_execution.lock())
        {
            return execution;
        }
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "The simulation is closed", {} });
    }

    std::weak_ptr<LocalExecution> m_execution;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
