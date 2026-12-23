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

#include "SimulationViewImpl.hpp"

#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/ovstage/details/BodyFields.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/simulation/SimulationView.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace interfaces = ::isaacsim::common::interfaces;
namespace bodies = ::isaacsim::common::ovstage::details;

namespace
{
interfaces::Status unsupported(std::string_view operation)
{
    return { interfaces::StatusCode::eNotSupported, std::string(operation) + " is not supported by the running view" };
}
} // namespace

SimulationView::SimulationView(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

interfaces::Result<std::shared_ptr<SimulationView>> SimulationView::create(
    std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint)
{
    if (!endpoint)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "The endpoint must not be null", {} });
    }
    auto impl = std::make_unique<Impl>();
    impl->endpoint = std::move(endpoint);
    impl->cadenceFromBinding = true;
    return std::shared_ptr<SimulationView>(new SimulationView(std::move(impl)));
}

SimulationView::~SimulationView()
{
    // The participant takes no further steps through this view.
    m_impl->endpoint->close();
}

interfaces::Result<bool> SimulationView::step()
{
    return _step({});
}

interfaces::Result<bool> SimulationView::step(interfaces::Duration interval)
{
    return _step(interval);
}

interfaces::Result<bool> SimulationView::_step(std::optional<interfaces::Duration> interval)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SimulationView._step");

    std::lock_guard<std::mutex> lock(m_impl->stepMutex);
    if (m_impl->hostDriven)
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::ePreconditionFailed,
                                                          "The host advances a callback participant's view" });
    }
    auto& endpoint = *m_impl->endpoint;
    // A normal stop ends stepping with false rather than an error.
    const auto stopped = [](const interfaces::Status& error) -> interfaces::Result<bool>
    {
        if (error.code == interfaces::StatusCode::eStopped)
        {
            return false;
        }
        return interfaces::Unexpected(error);
    };
    // An invalid interval leaves the activation, or the unopened endpoint, as it is.
    if (interval && (interval->count() <= 0 ||
                     getCurrentTime() > std::numeric_limits<interfaces::Timestamp>::max() - interval->count()))
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument,
            "Activation interval must be positive and fit the timeline, got " + std::to_string(interval->count()) + " ns",
            {} });
    }
    if (!m_impl->opened)
    {
        auto opened = endpoint.open({});
        while (opened && !opened.getValue())
        {
            opened = endpoint.open({});
        }
        if (!opened)
        {
            return stopped(opened.getError());
        }
        auto binding = endpoint.getBinding();
        if (!binding)
        {
            return interfaces::Unexpected(binding.getError());
        }
        m_impl->awaitsInitialization = binding.getValue().initializationOrdinal.has_value();
        // The simulation decided the binding of a view over its endpoint; a fixed rate gives the cadence.
        if (m_impl->cadenceFromBinding)
        {
            if (binding.getValue().rate)
            {
                auto cadence = ::isaacsim::common::interfaces::Cadence::create(*binding.getValue().rate);
                if (!cadence)
                {
                    return interfaces::Unexpected(cadence.getError());
                }
                m_impl->cadence = cadence.getValue();
            }
        }
        m_impl->opened = true;
    }
    // The initialization activation is the first, so no step write requests it.
    const bool initializing = m_impl->awaitsInitialization;
    if (!initializing)
    {
        // A fixed-rate view requests the next time of its cadence; a reactive view a deadline an interval ahead.
        interfaces::details::StepWrite stepWrite;
        if (m_impl->cadence)
        {
            auto next = m_impl->cadence->getNextTime(interval);
            if (!next)
            {
                return interfaces::Unexpected(next.getError());
            }
            stepWrite.deadline = next.getValue();
        }
        else if (interval)
        {
            stepWrite.deadline = getCurrentTime() + interval->count();
        }
        if (auto written = endpoint.write(stepWrite, {}); !written)
        {
            return stopped(written.getError());
        }
    }
    // A wait whose budget ends first is repeated.
    auto reply = endpoint.waitForActivation({});
    while (reply && reply.getValue().outcome == interfaces::details::ActivationOutcome::eNotReady)
    {
        reply = endpoint.waitForActivation({});
    }
    if (!reply)
    {
        return stopped(reply.getError());
    }
    if (reply.getValue().outcome == interfaces::details::ActivationOutcome::eStopped)
    {
        return false;
    }
    if (initializing)
    {
        // The initialization precedes the cadence, whose first time stays zero.
        m_impl->awaitsInitialization = false;
        return true;
    }
    if (m_impl->cadence)
    {
        if (auto accepted = m_impl->cadence->accept(getCurrentTime(), interval.has_value()); !accepted)
        {
            return interfaces::Unexpected(accepted.getError());
        }
    }
    return true;
}

interfaces::Timestamp SimulationView::getCurrentTime() const
{
    return m_impl->endpoint->getCurrentTime();
}

std::optional<interfaces::Timestamp> SimulationView::getOutputTime() const
{
    return m_impl->endpoint->getOutputTime();
}

uint64_t SimulationView::getEpoch() const
{
    return m_impl->endpoint->getEpoch();
}

interfaces::Result<interfaces::Values> SimulationView::read(const interfaces::Query& paths,
                                                            std::string_view attribute,
                                                            std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SimulationView.read");
    if (bodies::isBodyField(attribute))
    {
        bodies::BodyFieldData data(
            *this, [&](const auto& p, auto n, auto t) { return m_impl->endpoint->read(p, n, t); }, time);
        return data.readField(paths, attribute);
    }
    return m_impl->endpoint->read(paths, attribute, time);
}

interfaces::Result<interfaces::AttributeTable> SimulationView::readAttributes(const interfaces::Query& paths,
                                                                              const std::vector<std::string>& attributes,
                                                                              std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SimulationView.readAttributes");
    return m_impl->endpoint->readAttributes(paths, attributes, time);
}

interfaces::Result<void> SimulationView::write(const interfaces::Query& paths,
                                               std::string_view attribute,
                                               interfaces::Values values,
                                               std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SimulationView.write");
    if (auto allowed = rejectReserved(paths, attribute); !allowed)
    {
        return allowed;
    }
    if (bodies::isBodyField(attribute))
    {
        std::optional<interfaces::Timestamp> sourceTime;
        bodies::BodyFieldData data(
            *this, [&](const auto& p, auto n, auto t) { return m_impl->endpoint->read(p, n, t); }, sourceTime);
        auto planned = data.planWrite(paths, attribute, std::move(values));
        if (!planned || !data.edit)
        {
            return planned;
        }
        return m_impl->endpoint->stageWrite(data.edit->paths, data.edit->attribute, data.edit->values, time);
    }
    return m_impl->endpoint->stageWrite(paths, attribute, values, time);
}

interfaces::Result<void> SimulationView::clonePrim(std::string_view source, const std::vector<std::string>& targets)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SimulationView.clonePrim");
    if (source.empty())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Clone source must not be empty", {} });
    }
    if (auto allowed = rejectReserved(targets); !allowed)
    {
        return allowed;
    }
    if (auto allowed = rejectReserved(std::vector<std::string>{ std::string(source) }); !allowed)
    {
        return allowed;
    }
    return m_impl->endpoint->stageStructure(targets, std::string(source));
}

interfaces::Result<void> SimulationView::removePrim(const interfaces::Query& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SimulationView.removePrim");
    auto selected = read(paths, "usd-path");
    if (!selected)
    {
        // A structural operation on a missing prim fails with eNotFound, though the read reports it absent.
        auto error = std::move(selected.getError());
        if (interfaces::details::isAbsent(error))
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotFound, error.message, {} });
        }
        return interfaces::Unexpected(std::move(error));
    }
    const auto* selectedPaths = std::get_if<std::vector<std::string>>(&selected.getValue().getStorage());
    if (!selectedPaths)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInternalError, "Expected string rows for usd-path" });
    }
    std::vector<std::string> pending = *selectedPaths;
    std::set<std::string> visited;
    std::vector<std::string> subtree;
    while (!pending.empty())
    {
        std::vector<std::string> level;
        for (auto& path : pending)
        {
            if (visited.insert(path).second)
            {
                level.push_back(std::move(path));
            }
        }
        if (level.empty())
        {
            break;
        }
        auto children = read(interfaces::Query(level), "usd-children");
        if (!children)
        {
            return interfaces::Unexpected(children.getError());
        }
        subtree.insert(subtree.end(), level.begin(), level.end());
        pending.clear();
        const auto* childPaths = std::get_if<std::vector<std::vector<std::string>>>(&children.getValue().getStorage());
        if (!childPaths)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                                              "Expected path-list rows for usd-children" });
        }
        for (const auto& row : *childPaths)
        {
            pending.insert(pending.end(), row.begin(), row.end());
        }
    }
    if (subtree.empty())
    {
        return {};
    }
    std::reverse(subtree.begin(), subtree.end());
    if (auto allowed = rejectReserved(subtree); !allowed)
    {
        return allowed;
    }
    return m_impl->endpoint->stageStructure(subtree, {});
}

interfaces::Result<void> SimulationView::write(const interfaces::Query& paths,
                                               std::string_view attribute,
                                               interfaces::Values values,
                                               const interfaces::WriteOptions& options)
{
    if (options.addedLatency && options.addedLatency->count() < 0)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Write latency must not be negative" });
    }
    if (auto supported = rejectOutputLatency(options.addedLatency); !supported)
    {
        return supported;
    }
    return write(paths, attribute, std::move(values));
}

interfaces::Result<std::vector<interfaces::VariantSets>> SimulationView::getVariantSets(const interfaces::Query& /*paths*/) const
{
    return interfaces::Unexpected(unsupported("getVariantSets"));
}

interfaces::Result<std::vector<interfaces::VariantSelection>> SimulationView::getVariantSelection(
    const interfaces::Query& /*paths*/) const
{
    return interfaces::Unexpected(unsupported("getVariantSelection"));
}

interfaces::Result<void> SimulationView::setVariantSelection(const interfaces::Query& /*paths*/,
                                                             const interfaces::VariantSelection& /*variants*/)
{
    return interfaces::Unexpected(unsupported("setVariantSelection"));
}

interfaces::Result<std::vector<bool>> SimulationView::applyApi(const interfaces::Query& /*paths*/,
                                                               std::string_view /*schemaType*/,
                                                               std::optional<std::string_view> /*instanceName*/)
{
    return interfaces::Unexpected(unsupported("applyApi"));
}

interfaces::Result<std::vector<bool>> SimulationView::removeApi(const interfaces::Query& /*paths*/,
                                                                std::string_view /*schemaType*/,
                                                                std::optional<std::string_view> /*instanceName*/)
{
    return interfaces::Unexpected(unsupported("removeApi"));
}

interfaces::Result<std::vector<bool>> SimulationView::isA(const interfaces::Query& /*paths*/,
                                                          std::string_view /*schemaType*/) const
{
    return interfaces::Unexpected(unsupported("isA"));
}

interfaces::Result<std::vector<bool>> SimulationView::hasApi(const interfaces::Query& /*paths*/,
                                                             std::string_view /*schemaType*/,
                                                             std::optional<std::string_view> /*instanceName*/) const
{
    return interfaces::Unexpected(unsupported("hasApi"));
}

interfaces::Result<void> SimulationView::definePrim(const interfaces::Query& /*paths*/, std::string_view /*typeName*/)
{
    return interfaces::Unexpected(unsupported("definePrim"));
}

interfaces::Result<void> SimulationView::movePrim(std::string_view /*from*/, std::string_view /*to*/)
{
    return interfaces::Unexpected(unsupported("movePrim"));
}

interfaces::Result<void> SimulationView::createPrimAttribute(const interfaces::Query& /*paths*/,
                                                             std::string_view /*attribute*/,
                                                             std::string_view /*typeName*/)
{
    return interfaces::Unexpected(unsupported("createPrimAttribute"));
}

interfaces::Result<void> SimulationView::removePrimAttribute(const interfaces::Query& /*paths*/,
                                                             std::string_view /*attribute*/)
{
    return interfaces::Unexpected(unsupported("removePrimAttribute"));
}

interfaces::Result<std::vector<interfaces::AttributeConnections>> SimulationView::getPrimAttributeConnections(
    const interfaces::Query& /*paths*/, std::string_view /*attribute*/) const
{
    return interfaces::Unexpected(unsupported("getPrimAttributeConnections"));
}

interfaces::Result<void> SimulationView::setPrimAttributeConnections(
    const interfaces::Query& /*paths*/,
    std::string_view /*attribute*/,
    const std::vector<interfaces::AttributeConnections>& /*sources*/)
{
    return interfaces::Unexpected(unsupported("setPrimAttributeConnections"));
}

} // namespace simulation
} // namespace isaacsim
