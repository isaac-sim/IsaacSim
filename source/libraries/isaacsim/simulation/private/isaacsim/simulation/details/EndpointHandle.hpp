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

#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/simulation/details/Endpoint.hpp>
#include <isaacsim/simulation/details/Errors.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @class IEndpointHost
 * @brief The operations of a scheduler that participant handles forward to: the endpoint-facing part of
 * LocalExecution.
 * @details Each operation acts on the endpoint of the calling participant and takes the host's scheduling lock
 * itself, so a caller holds none of the host's locks.
 */
class IEndpointHost
{
public:
    /** @brief Destroy the host. */
    virtual ~IEndpointHost() = default;

    /**
     * @brief Wait until a participant may take its first step.
     * @param[in] endpoint Endpoint of the participant.
     * @param[in] until End of the wait.
     * @param[in] closed Flag that ends the wait with eUnavailable once set, or null; set it with wake().
     * @return True once it may, false if the wait ended first or the simulation ended, or eUnavailable once closed
     * is set.
     */
    virtual interfaces::Result<bool> openEndpoint(Endpoint& endpoint,
                                                  std::chrono::steady_clock::time_point until,
                                                  const std::atomic<bool>* closed) = 0;

    /**
     * @brief Read one attribute for a participant's current activation or initialization.
     * @param[in] endpoint Endpoint of the reading participant.
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name.
     * @param[in] time Earlier time on the participant's timeline to read the state after, or no value for this
     * activation's input.
     * @return The values, or the failure of the read.
     */
    virtual interfaces::Result<interfaces::Values> read(Endpoint& endpoint,
                                                        const interfaces::Query& paths,
                                                        std::string_view attribute,
                                                        std::optional<interfaces::Timestamp> time) = 0;

    /**
     * @brief Read several numeric attributes together for a participant's current activation or initialization.
     * @param[in] endpoint Endpoint of the reading participant.
     * @param[in] paths Prims to read.
     * @param[in] attributes Attribute names, each once.
     * @param[in] time Earlier time on the participant's timeline to read the state after, or no value for this
     * activation's input.
     * @return The table, or the failure of the read.
     */
    virtual interfaces::Result<interfaces::AttributeTable> readAttributes(Endpoint& endpoint,
                                                                          const interfaces::Query& paths,
                                                                          const std::vector<std::string>& attributes,
                                                                          std::optional<interfaces::Timestamp> time) = 0;

    /**
     * @brief Stage one attribute written by a participant's current activation or initialization.
     * @param[in] endpoint Endpoint of the writing participant.
     * @param[in] paths Prims to write. Must be an explicit path list.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] time Output time, which must be the activation's own time on the participant's timeline, or no
     * value.
     * @return Success, or the failure of the write.
     */
    virtual interfaces::Result<void> write(Endpoint& endpoint,
                                           const interfaces::Query& paths,
                                           std::string_view attribute,
                                           const interfaces::Values& values,
                                           std::optional<interfaces::Timestamp> time) = 0;

    /**
     * @brief Stage a subtree clone or a prim removal for publication with this activation's output.
     * @param[in] endpoint Endpoint of the editing participant.
     * @param[in] paths Absolute prim paths: the clone targets, or the prims to remove.
     * @param[in] source Absolute path of the subtree to clone, or empty to remove paths.
     * @return Success, or the failure of the edit.
     */
    virtual interfaces::Result<void> editStructure(Endpoint& endpoint,
                                                   const std::vector<std::string>& paths,
                                                   const std::string& source) = 0;

    /**
     * @brief Send a participant's step write with a payload, which is staged only if the step write is accepted.
     * @param[in,out] endpoint Endpoint of the calling participant.
     * @param[in] payload Columns to stage with the step write.
     * @param[in] deadline For a fixed-rate participant the exact time of its next activation on its timeline; for a
     * reactive participant the time by which it activates without input. No value for none.
     * @return True once written, false after a normal stop, or the failure.
     */
    virtual interfaces::Result<bool> writeStep(Endpoint& endpoint,
                                               const std::vector<interfaces::details::StagedColumn>& payload,
                                               std::optional<interfaces::Timestamp> deadline) = 0;

    /**
     * @brief Wait for the activation that a participant's last step write requested.
     * @param[in,out] endpoint Endpoint of the calling participant.
     * @param[in] until End of the wait.
     * @param[in] closed Flag that ends the wait with eUnavailable once set, or null; set it with wake().
     * @return The reply, or the failure of the wait.
     */
    virtual interfaces::Result<interfaces::details::ActivationReply> waitForActivation(
        Endpoint& endpoint, std::chrono::steady_clock::time_point until, const std::atomic<bool>* closed) = 0;

    /**
     * @brief Mark the calling thread as inside the participant's open activation until it completes, so a context
     * over the stage counts its calls as calls inside the activation.
     * @param[in] endpoint Endpoint of the calling participant.
     */
    virtual void markActivation(Endpoint& endpoint) = 0;

    /**
     * @brief Wake the calls of a participant that wait for its activation, so they observe a flag set before.
     * @param[in] endpoint Endpoint of the participant.
     */
    virtual void wake(Endpoint& endpoint) = 0;

    /**
     * @brief Get a participant's initialization ordinal, if it has an initialization activation and the first start
     * reserved the ordinal.
     * @param[in] endpoint Endpoint of the participant.
     * @return The ordinal, or no value.
     */
    virtual std::optional<uint64_t> getReservedInitializationOrdinal(const Endpoint& endpoint) const = 0;

    /**
     * @brief Get the terminal outcome, if any.
     * @return The retained failure as an error, false after a normal stop, or an empty optional if the run has not
     * ended.
     */
    virtual std::optional<interfaces::Result<bool>> getTerminalOutcome() const = 0;

    /**
     * @brief Fail the run, keeping the error for waiting and subsequent callers.
     * @param[in] error Failure to retain.
     */
    virtual void fail(interfaces::Status error) = 0;
};

/**
 * @class EndpointHandle
 * @brief The IExecutionEndpoint of one participant, which forwards to this host without keeping the host or the
 * endpoint alive.
 */
class EndpointHandle final : public interfaces::details::IExecutionEndpoint
{
public:
    /**
     * @brief Create the handle of an endpoint.
     * @param[in] execution Host of the endpoint.
     * @param[in] endpoint Endpoint of the participant.
     */
    EndpointHandle(std::weak_ptr<IEndpointHost> execution, std::weak_ptr<Endpoint> endpoint)
        : m_execution(std::move(execution)), m_endpoint(std::move(endpoint))
    {
    }

    /**
     * @brief Mark the thread that waits for each activation as inside it, until the activation completes.
     * @details For an application view in this process. Threads that serve remote participants are not marked, so
     * they keep the semantics of callers outside the simulation. Call it before the handle is shared.
     */
    void marksActivations() noexcept
    {
        m_marksActivations = true;
    }

    /**
     * @brief Get the endpoint this handle forwards to, for tests that check its scheduling state.
     * @return The endpoint, or null once the host released it.
     */
    std::shared_ptr<Endpoint> lockEndpoint() const
    {
        return m_endpoint.lock();
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::open */
    interfaces::Result<bool> open(const interfaces::details::ExecutionCallContext& context) override
    {
        // The local barrier is the first activation itself, so a bound endpoint is open at once; one with an
        // initialization activation opens at the first start, which reserves its ordinal.
        return _forward(
            [&](IEndpointHost& execution, Endpoint& endpoint) -> interfaces::Result<bool>
            {
                auto opened = execution.openEndpoint(endpoint, context.deadline, &m_handleClosed);
                if (!opened)
                {
                    return interfaces::Unexpected(std::move(opened.getError()));
                }
                if (auto terminal = execution.getTerminalOutcome())
                {
                    return _stopped(std::move(*terminal));
                }
                return opened;
            });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::stageWrite */
    interfaces::Result<void> stageWrite(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> time) override
    {
        return _forward([&](IEndpointHost& execution, Endpoint& endpoint)
                        { return execution.write(endpoint, paths, attribute, values, time); });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::stageStructure */
    interfaces::Result<void> stageStructure(const std::vector<std::string>& paths, const std::string& source) override
    {
        return _forward([&](IEndpointHost& execution, Endpoint& endpoint)
                        { return execution.editStructure(endpoint, paths, source); });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::write */
    interfaces::Result<void> write(const interfaces::details::StepWrite& step,
                                   const interfaces::details::ExecutionCallContext& /*context*/) override
    {
        return _forward(
            [&](IEndpointHost& execution, Endpoint& endpoint) -> interfaces::Result<void>
            {
                if (step.latencyMin && step.latencyMin->count() != 0)
                {
                    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                                                      "The local execution supports only zero "
                                                                      "output latency" });
                }
                auto written = execution.writeStep(endpoint, step.payload, step.deadline);
                if (!written)
                {
                    return _runFailed(execution, std::move(written.getError()));
                }
                if (!written.getValue())
                {
                    return _stopped(false);
                }
                return {};
            });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::waitForActivation */
    interfaces::Result<interfaces::details::ActivationReply> waitForActivation(
        const interfaces::details::ExecutionCallContext& context) override
    {
        return _forward(
            [&](IEndpointHost& execution, Endpoint& endpoint) -> interfaces::Result<interfaces::details::ActivationReply>
            {
                auto reply = execution.waitForActivation(endpoint, context.deadline, &m_handleClosed);
                if (!reply)
                {
                    return _runFailed(execution, std::move(reply.getError()));
                }
                if (m_marksActivations && reply.getValue().outcome == interfaces::details::ActivationOutcome::eActivation)
                {
                    execution.markActivation(endpoint);
                }
                return reply;
            });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::read */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) override
    {
        return _forward([&](IEndpointHost& execution, Endpoint& endpoint)
                        { return execution.read(endpoint, paths, attribute, time); });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::readAttributes */
    interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) override
    {
        return _forward([&](IEndpointHost& execution, Endpoint& endpoint)
                        { return execution.readAttributes(endpoint, paths, attributes, time); });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::getCurrentTime */
    interfaces::Timestamp getCurrentTime() const override
    {
        auto endpoint = m_endpoint.lock();
        return endpoint ? endpoint->localTime.load() : 0;
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::getOutputTime */
    std::optional<interfaces::Timestamp> getOutputTime() const override
    {
        auto endpoint = m_endpoint.lock();
        return endpoint ? endpoint->getOutputTime() : std::nullopt;
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::getBinding */
    interfaces::Result<interfaces::details::EndpointBinding> getBinding() const override
    {
        // Fixed at attachment and binding, so they are read without the host lock.
        if (m_handleClosed.load())
        {
            return _closed();
        }
        auto endpoint = m_endpoint.lock();
        auto execution = m_execution.lock();
        if (!execution || !endpoint)
        {
            return _gone();
        }
        if (endpoint->retired.load())
        {
            return makeRemovedError();
        }
        interfaces::details::EndpointBinding binding{ endpoint->identity, endpoint->position,
                                                      endpoint->reactive, endpoint->producers,
                                                      endpoint->rate,     interfaces::Duration{ 0 },
                                                      std::nullopt,       endpoint->outputRate };
        // Reserved at the first start, under the host lock.
        if (const auto ordinal = execution->getReservedInitializationOrdinal(*endpoint))
        {
            binding.initializationOrdinal = static_cast<int64_t>(*ordinal);
        }
        return binding;
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::getEpoch */
    uint64_t getEpoch() const override
    {
        auto endpoint = m_endpoint.lock();
        return endpoint ? endpoint->activationEpoch.load() : 0;
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::participantFailed */
    interfaces::Result<void> participantFailed(std::string_view message) override
    {
        return _forward(
            [&](IEndpointHost& execution, Endpoint& endpoint) -> interfaces::Result<void>
            {
                // Locally, a participant's permanent failure fails the run.
                execution.fail(
                    interfaces::Status{ interfaces::StatusCode::eInternalError,
                                        "Participant '" + endpoint.identity + "' failed: " + std::string(message),
                                        {} });
                return {};
            });
    }

    /** @copydoc interfaces::details::IExecutionEndpoint::close */
    void close() noexcept override
    {
        if (m_handleClosed.exchange(true))
        {
            return;
        }
        auto execution = m_execution.lock();
        auto endpoint = m_endpoint.lock();
        if (execution && endpoint)
        {
            execution->wake(*endpoint);
        }
    }

private:
    /** @brief Failure of a call after the host or the endpoint was released. */
    static interfaces::Unexpected _gone()
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "The simulation no longer exists" });
    }

    /** @brief A call's failure, marked with g_kRunFailedDetail when it is the run's retained failure. */
    static interfaces::Unexpected _runFailed(const IEndpointHost& execution, interfaces::Status status)
    {
        const auto terminal = execution.getTerminalOutcome();
        if (terminal && !*terminal && terminal->getError().code == status.code &&
            terminal->getError().message == status.message)
        {
            status.details[std::string(interfaces::details::g_kRunFailedDetail)] = true;
        }
        return interfaces::Unexpected(std::move(status));
    }

    /** @brief The error of a call after the run ended: eStopped after a normal stop, else the failure. */
    static interfaces::Unexpected _stopped(interfaces::Result<bool> terminal)
    {
        if (!terminal)
        {
            auto status = std::move(terminal.getError());
            status.details[std::string(interfaces::details::g_kRunFailedDetail)] = true;
            return interfaces::Unexpected(std::move(status));
        }
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eStopped, "The simulation stopped", {} });
    }

    /** @brief Failure of a call after close(), naming the participant while its endpoint exists. */
    interfaces::Unexpected _closed() const
    {
        // The identity is fixed at attachment, so it is read without the host lock.
        const auto endpoint = m_endpoint.lock();
        return makeClosedError(endpoint.get());
    }

    /**
     * @brief Run an operation on the host and endpoint, unless the handle is closed, either is gone, or the
     * participant was removed.
     */
    template <class Operation>
    auto _forward(Operation&& operation) const
        -> decltype(operation(std::declval<IEndpointHost&>(), std::declval<Endpoint&>()))
    {
        if (m_handleClosed.load())
        {
            return _closed();
        }
        auto execution = m_execution.lock();
        auto endpoint = m_endpoint.lock();
        if (!execution || !endpoint)
        {
            return _gone();
        }
        if (endpoint->retired.load())
        {
            return makeRemovedError();
        }
        return operation(*execution, *endpoint);
    }

    /** @brief Host of the endpoint. */
    std::weak_ptr<IEndpointHost> m_execution;
    /** @brief Endpoint of the participant. */
    std::weak_ptr<Endpoint> m_endpoint;
    /** @brief Set by close(); parked and later calls then fail with eUnavailable. */
    std::atomic<bool> m_handleClosed{ false };
    /** @brief Set by marksActivations() before the handle is shared. */
    bool m_marksActivations = false;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
