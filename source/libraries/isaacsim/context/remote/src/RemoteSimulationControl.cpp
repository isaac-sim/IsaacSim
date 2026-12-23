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

#include "ClientConfig.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/context/remote/RemoteSimulationControl.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace remote
{

namespace interfaces = common::interfaces;

namespace
{

namespace array = common::array;
namespace progression = interfaces::details::progression;
namespace protocol = isaacsim::protocol::ovsim;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

interfaces::Status failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Status{ code, std::move(message), {} };
}

std::string attributeName(progression::Attribute attribute)
{
    return std::string(progression::getAttributeSchema(attribute).name);
}

} // namespace

struct RemoteSimulationControl::Impl
{
    RemoteSimulationClientConfig config;

    /** @brief The settings of a call on the control participant's route: its deadline, access token and route. */
    protocol::CallOptions options(std::chrono::milliseconds extra = {}) const
    {
        protocol::CallOptions options;
        options.deadline = std::chrono::system_clock::now() + config.deadline + extra;
        if (!config.accessToken.empty())
        {
            options.metadata.emplace_back(std::string(protocol::g_kAccessTokenMetadata), config.accessToken);
        }
        options.metadata.emplace_back(
            std::string(protocol::g_kParticipantIdMetadata), std::string(progression::g_kControlEndpointName));
        return options;
    }
};

RemoteSimulationControl::RemoteSimulationControl(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

RemoteSimulationControl::~RemoteSimulationControl() = default;

interfaces::Result<std::shared_ptr<RemoteSimulationControl>> RemoteSimulationControl::connect(
    RemoteSimulationClientConfig config)
{
    if (auto invalid =
            details::checkClientConfig(config.connection, config.simulationId, config.accessToken, config.deadline))
    {
        return interfaces::Unexpected(std::move(*invalid));
    }
    auto impl = std::make_unique<Impl>();
    impl->config = std::move(config);
    return std::shared_ptr<RemoteSimulationControl>(new RemoteSimulationControl(std::move(impl)));
}

interfaces::Result<void> RemoteSimulationControl::play()
{
    return _command(
        std::string(progression::getRunStateToken(progression::RunState::eRunning)), progression::g_kNoRunUntilNs);
}

interfaces::Result<void> RemoteSimulationControl::pause()
{
    return _command(std::string(progression::getRunStateToken(progression::RunState::ePaused)), std::nullopt);
}

interfaces::Result<void> RemoteSimulationControl::runUntil(interfaces::Timestamp time)
{
    // The protocol's value for no run-until time is not a time; play() runs until stopped.
    if (time == progression::g_kNoRunUntilNs)
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInvalidArgument, "The run-until time cannot be represented"));
    }
    return _command(std::nullopt, time);
}

interfaces::Result<void> RemoteSimulationControl::stop()
{
    return _command(std::string(progression::getRunStateToken(progression::RunState::eStopped)), std::nullopt);
}

interfaces::Result<void> RemoteSimulationControl::_command(std::optional<std::string> state,
                                                           std::optional<int64_t> runUntil)
{
    wire::WriteWorldStateRequest request;
    request.set_simulation_id(m_impl->config.simulationId);
    auto* update = request.add_write()->mutable_update();
    update->mutable_keys()->mutable_attribute()->set_attribute_name(std::string(protocol::g_kPathAttribute));
    auto encoded = protocol::encodeValues(
        interfaces::Values(interfaces::Values::StringList{ std::string(progression::g_kRootPrimPath) }),
        *update->mutable_keys()->mutable_values());
    if (encoded && state)
    {
        auto* column = update->add_values();
        column->mutable_attribute()->set_attribute_name(attributeName(progression::Attribute::eRequestedState));
        interfaces::Values token(interfaces::Values::StringList{ *state });
        token.setTypeName(std::string("token"));
        encoded = protocol::encodeValues(token, *column->mutable_values());
    }
    if (encoded && runUntil)
    {
        auto* column = update->add_values();
        column->mutable_attribute()->set_attribute_name(attributeName(progression::Attribute::eRequestedRunUntilNs));
        encoded = protocol::encodeValues(
            interfaces::Values(array::Array(std::vector<int64_t>{ *runUntil })), *column->mutable_values());
    }
    if (!encoded)
    {
        return encoded;
    }
    const auto prepared = m_impl->config.connection->prepareCall(m_impl->options());
    wire::WriteWorldStateResponse response;
    const auto status = m_impl->config.connection->writeWorldState(*prepared, request, response);
    return protocol::finishCall(*prepared, status, true);
}

interfaces::Result<RemoteRunState> RemoteSimulationControl::readRunState(std::optional<int64_t> after,
                                                                         std::chrono::milliseconds wait) const
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id(m_impl->config.simulationId);
    request.set_max_wait_ms(static_cast<int32_t>(
        std::min<int64_t>(std::max<int64_t>(wait.count(), 0), std::numeric_limits<int32_t>::max())));
    auto* read = request.mutable_read();
    read->add_select(std::string(protocol::g_kPathAttribute));
    for (const auto attribute :
         { progression::Attribute::eRunState, progression::Attribute::eRunUntilNs, progression::Attribute::eFailure })
    {
        read->add_select(attributeName(attribute));
    }
    auto* predicate = read->mutable_filter()->add_predicates();
    predicate->set_attribute(std::string(protocol::g_kPathAttribute));
    predicate->set_op(wire::IN);
    predicate->mutable_values()->mutable_packed_string()->add_values(std::string(progression::g_kRootPrimPath));

    auto options = m_impl->options(after ? wait : std::chrono::milliseconds{});
    options.metadata.emplace_back(std::string(protocol::g_kChangeWaitMetadata),
                                  std::to_string(after.value_or(std::numeric_limits<int64_t>::max())));
    const auto prepared = m_impl->config.connection->prepareCall(std::move(options));
    wire::ReadWorldStateResponse response;
    const auto status = m_impl->config.connection->readWorldState(*prepared, request, response);
    const auto trailer = [&](std::string_view key) { return prepared->getTrailer(key); };
    RemoteRunState state;
    if (!status.ok())
    {
        // The host answers a read after the run ended with its end in a trailer instead of values.
        const auto ended = trailer(protocol::g_kRunStateMetadata);
        if (ended == "stopped" || ended == "failed")
        {
            state.state =
                *ended == "stopped" ? interfaces::SimulationState::eCompleted : interfaces::SimulationState::eFailed;
            state.failure = std::string(trailer(protocol::g_kSimulationFailureMetadata).value_or(std::string_view()));
            return state;
        }
        auto finished = protocol::finishCall(*prepared, status);
        return interfaces::Unexpected(std::move(finished.getError()));
    }
    if (const auto version = trailer(protocol::g_kChangeVersionMetadata))
    {
        const auto parsed = std::from_chars(version->data(), version->data() + version->size(), state.version);
        if (parsed.ec != std::errc{} || parsed.ptr != version->data() + version->size())
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eDataLoss, "The run state reply has a malformed version"));
        }
    }
    const auto malformed = []
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eDataLoss, "The run state reply is not one set of '/__sp' values"));
    };
    if (response.result_sets_size() != 1)
    {
        return malformed();
    }
    const auto& set = response.result_sets(0);
    std::optional<progression::RunState> runState;
    std::optional<int64_t> runUntil;
    for (int index = 0; index < set.attributes_size() && index < set.columns_size(); ++index)
    {
        const auto& name = set.attributes(index);
        auto values = protocol::decodeValues(set.columns(index));
        if (!values)
        {
            // A column that does not decode is the host's error, not the caller's.
            return malformed();
        }
        const auto& storage = values.getValue().getStorage();
        const auto* text = std::get_if<interfaces::Values::StringList>(&storage);
        const auto* stored = std::get_if<array::Array>(&storage);
        if (name == attributeName(progression::Attribute::eRunState) && text && text->size() == 1)
        {
            runState = progression::parseRunStateToken(text->front());
        }
        else if (name == attributeName(progression::Attribute::eRunUntilNs))
        {
            if (!stored || stored->dtype() != array::Dtype::Int64() || stored->size() != 1)
            {
                return malformed();
            }
            runUntil = stored->item<int64_t>();
        }
        else if (name == attributeName(progression::Attribute::eFailure) && text && text->size() == 1)
        {
            state.failure = text->front();
        }
    }
    if (!runState)
    {
        return malformed();
    }
    switch (*runState)
    {
    case progression::RunState::eRunning:
        state.state = interfaces::SimulationState::eRunning;
        break;
    case progression::RunState::ePaused:
        state.state = interfaces::SimulationState::ePaused;
        break;
    case progression::RunState::eStopped:
        state.state = interfaces::SimulationState::eCompleted;
        break;
    case progression::RunState::eFailed:
        state.state = interfaces::SimulationState::eFailed;
        break;
    }
    // A reply without a run-until time, or with the protocol's "none", has none.
    if (runUntil && *runUntil != progression::g_kNoRunUntilNs)
    {
        state.runUntil = *runUntil;
    }
    return state;
}

} // namespace remote
} // namespace context
} // namespace isaacsim
