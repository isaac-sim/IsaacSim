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

#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/simulation/SimulationView.hpp>

#include <algorithm>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace interfaces = ::isaacsim::common::interfaces;
using interfaces::details::progression::rejectReserved;

/**
 * @brief Reject a run input of a structural (`usd-`) name, which describes the stage's prims and is read-only.
 * @param[in] attribute Attribute name.
 * @return Success, or eInvalidArgument for a structural name.
 */
inline interfaces::Result<void> rejectStructuralInput(std::string_view attribute)
{
    if (interfaces::details::isStructuralAttribute(attribute))
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "Attribute '" + std::string(attribute) + "' is read-only", {} });
    }
    return {};
}

/**
 * @brief Reject output latency, which the local scheduler does not support.
 * @param[in] latency Requested latency, or no value for none.
 * @return Success for no or zero latency, or eNotSupported.
 */
inline interfaces::Result<void> rejectOutputLatency(const std::optional<interfaces::Duration>& latency)
{
    if (latency && latency->count() != 0)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                "Only zero output latency is supported, got " + std::to_string(latency->count()) + " ns",
                                {} });
    }
    return {};
}

struct SimulationView::Impl
{
    // Does not retain the execution: host-driven views are owned by their participant, which the execution owns.
    std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint;
    // Only application-managed views retain terminal state after owner destruction.
    std::shared_ptr<interfaces::details::IExecution> retainedExecution;
    bool hostDriven = false;
    // Set once the endpoint is open; guarded by stepMutex.
    bool opened = false;
    std::optional<::isaacsim::common::interfaces::Cadence> cadence;
    // Set for a view over another execution's endpoint, whose binding gives the cadence once open.
    bool cadenceFromBinding = false;
    // Set when the endpoint opens with an initialization activation, which the first step() waits for without a step
    // write; guarded by stepMutex.
    bool awaitsInitialization = false;
    std::mutex stepMutex;
};

} // namespace simulation
} // namespace isaacsim
