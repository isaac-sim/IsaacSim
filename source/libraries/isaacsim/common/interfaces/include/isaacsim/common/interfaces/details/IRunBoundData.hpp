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

#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

/**
 * @brief Optional capability of a data provider or simulation: which simulation run over a stage serves it.
 * @details A simulation and a context over its stage implement it, so a caller can check that the context serves that
 * simulation's run, and that it still does.
 */
class IRunBoundData
{
public:
    virtual ~IRunBoundData() = default;

    /**
     * @brief Gets the run that serves this object's data: the run access a simulation registered for its stage
     * (`isaacsim::usd::ovstage::IRunAccess`), for comparison only.
     * @details The pointer is the access's address as `const void*` of its `IRunAccess`. It owns the access, so a
     * caller that holds it to compare later calls against keeps that address from being reused by the access of a later
     * simulation over the stage.
     * @return The run access, or null without one, such as once a simulation's close() has begun.
     */
    virtual std::shared_ptr<const void> servedRun() const = 0;

    /**
     * @brief Gets the OVStage stage (`isaacsim::usd::ovstage`) whose runs serve this object's data, such as the stage
     * a caller names in the call scope (`isaacsim::common::exceptions::details::CallTarget`) that expects servedRun().
     * @details It stays the same while servedRun() changes, such as when the simulation's close() begins or another
     * simulation over the stage replaces it.
     * @return The stage's identifier, or -1 for none: a context before its simulation phase, or a simulation that
     * registered no run access for a stage, such as one constructed over another execution.
     */
    virtual int64_t servedStageId() const = 0;
};

/**
 * @brief Status detail of a call refused because the run it expected to serve it no longer serves the stage, as after
 * the simulation's close() began or another simulation replaced it. Nothing was applied.
 */
inline constexpr std::string_view g_kRunRetiredDetail = "run_retired";

/**
 * @brief Makes the refusal of a call whose expected run no longer serves the stage.
 * @param[in] message Description of the refusal.
 * @return StatusCode::ePreconditionFailed with the g_kRunRetiredDetail detail, set to true.
 */
inline Status makeRunRetired(std::string message)
{
    Status status{ StatusCode::ePreconditionFailed, std::move(message), {} };
    status.details.insert_or_assign(std::string(g_kRunRetiredDetail), true);
    return status;
}

/**
 * @brief Whether a failure is a refusal because the call's expected run no longer serves the stage.
 * @param[in] status Failure to check.
 * @return True if @p status carries the g_kRunRetiredDetail detail set to true.
 */
inline bool isRunRetired(const Status& status)
{
    const auto entry = status.details.find(std::string(g_kRunRetiredDetail));
    return entry != status.details.end() && entry->second == DetailValue(true);
}

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
