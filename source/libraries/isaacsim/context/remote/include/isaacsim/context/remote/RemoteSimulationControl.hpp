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
#include <isaacsim/context/remote/Export.h>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace isaacsim
{
namespace context
{
namespace remote
{

/** @brief The state of a run that another process hosts, as its control participant publishes it. */
struct RemoteRunState
{
    /** @brief ePaused, eRunning, eCompleted after a stop, or eFailed. */
    common::interfaces::SimulationState state = common::interfaces::SimulationState::ePaused;
    /**
     * @brief The time the run stops at while eRunning, or no value while it runs until stopped; the time it reached
     * once it has paused or ended. No value in any state when the host reports no run-until time.
     */
    std::optional<common::interfaces::Timestamp> runUntil;
    /** @brief The failure's message once the run has failed, or empty. */
    std::string failure;
    /** @brief Version of these values: a later version means they changed. Pass it to readRunState() to wait. */
    int64_t version = 0;
};

/**
 * @class RemoteSimulationControl
 * @brief Plays, pauses, steps and stops a run that another process hosts, over the progression protocol's control
 * participant route, with the requests of the reference's remote simulation.
 * @details Each command is one write of `__sp:requestedState`, `__sp:requestedRunUntilNs` or both on `/__sp`, sent
 * with `participant_id` `__cp`. A SimulationServer that accepts control (SimulationServerConfig::acceptControl)
 * applies it before the write returns, and one that does not refuses it with StatusCode::eNotSupported. readRunState()
 * is a change-wait read of `__sp:runState`, `__sp:runUntilNs` and `__sp:failure`. Commands are not queued: the host
 * applies them in arrival order, and the last one wins.
 *
 * Methods may be called from any thread.
 */
class ISAACSIM_CONTEXT_REMOTE_API RemoteSimulationControl final
{
public:
    /**
     * @brief Create a control client of a World State service, with the settings of RemoteSimulationData.
     * @details Nothing is sent before the first request.
     * @param[in] config Client settings; the deadline bounds each command and each read beyond its wait.
     * @return The control; StatusCode::eInvalidArgument for a null connection, an empty simulation identifier, a
     * deadline that is not positive, or an access token that is not 32 bytes; or StatusCode::eNotSupported for a
     * connection that lacks a capability the protocol needs.
     */
    static common::interfaces::Result<std::shared_ptr<RemoteSimulationControl>> connect(RemoteSimulationClientConfig config);

    /** @brief Release the client; the connection stays open while others share it. */
    ~RemoteSimulationControl();

    RemoteSimulationControl(const RemoteSimulationControl&) = delete;
    RemoteSimulationControl& operator=(const RemoteSimulationControl&) = delete;

    /**
     * @brief Run until stopped: start a paused run, or make the run in progress continuous.
     * @return Success once the host applied it, or the host's failure.
     */
    common::interfaces::Result<void> play();

    /**
     * @brief Pause the run at the earliest time it can stop at; nothing while paused.
     * @return Success once the host applied it, or the host's failure.
     */
    common::interfaces::Result<void> pause();

    /**
     * @brief Run until a time: start a paused run, or move the target of the run in progress.
     * @details While running, a time earlier than the run can stop at is raised to the earliest time it can stop at.
     * @param[in] time Absolute time in nanoseconds.
     * @return Success once the host applied it; StatusCode::eInvalidArgument for a time at or before the current time
     * while paused, or for `INT64_MAX`, the protocol's value for no time (play() runs until stopped); or the host's
     * failure.
     */
    common::interfaces::Result<void> runUntil(common::interfaces::Timestamp time);

    /**
     * @brief Stop the run, for good.
     * @return Success once the host applied it, or the host's failure.
     */
    common::interfaces::Result<void> stop();

    /**
     * @brief Read the run's state, once it is newer than a version the caller saw.
     * @param[in] after Version the caller saw last, or no value to read at once.
     * @param[in] wait Longest the host waits for a newer version before it answers the current one; it waits at most
     * its SimulationServerConfig::maximumWait.
     * @return The state, also after the run ended, which the host reports in a trailer instead of values; or the
     * failure.
     */
    common::interfaces::Result<RemoteRunState> readRunState(std::optional<int64_t> after = std::nullopt,
                                                            std::chrono::milliseconds wait = {}) const;

private:
    struct Impl;

    explicit RemoteSimulationControl(std::unique_ptr<Impl> impl);

    /** @brief Send one command: a requested state token, a run-until time, or both. */
    common::interfaces::Result<void> _command(std::optional<std::string> state, std::optional<int64_t> runUntil);

    std::unique_ptr<Impl> m_impl;
};

} // namespace remote
} // namespace context
} // namespace isaacsim
