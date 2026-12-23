// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/authoring/Inspection.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
namespace isaacsim
{
namespace viewports
{
namespace authoring
{
namespace
{
double readSteadyClock()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}
class PropertyInspection::State
{
public:
    struct Request
    {
        std::vector<std::string> paths;
        std::vector<std::string> names;
        uint64_t revision;
        double deadline;
        bool pending = false;
        std::shared_ptr<const manager::Metadata> snapshot;
    };
    std::function<double()> clock;
    std::mutex mutex;
    std::map<std::string, Request> requests;
    uint64_t revision = 0;
    // Read before taking the mutex: a Python clock can release the GIL while another thread holds it and waits here.
    double readClock() const
    {
        const double now = clock();
        if (!std::isfinite(now))
        {
            throw std::invalid_argument("The clock must return a finite time");
        }
        return now;
    }
    void releaseExpired(double now)
    {
        for (auto it = requests.begin(); it != requests.end();)
        {
            if (it->second.deadline <= now)
            {
                it = requests.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }
};
PropertyInspection::PropertyInspection(std::function<double()> clock) : m_state(std::make_unique<State>())
{
    m_state->clock = clock ? std::move(clock) : readSteadyClock;
}
PropertyInspection::~PropertyInspection() = default;
InspectionResult PropertyInspection::request(const std::string& owner,
                                             std::vector<std::string> paths,
                                             std::vector<std::string> names,
                                             bool refresh)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.authoring");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PropertyInspection.request");

    if (owner.empty() || owner.size() > 1024 || paths.size() > 32 || names.size() > 256)
    {
        throw std::invalid_argument("Inspection requires an owner, at most 32 objects and 256 attribute names");
    }
    for (const auto& path : paths)
    {
        if (path.empty() || path.size() > 1024)
        {
            throw std::invalid_argument("Invalid inspection object identifier");
        }
    }
    for (const auto& name : names)
    {
        if (name.empty() || name.size() > 256)
        {
            throw std::invalid_argument("Invalid inspection attribute name");
        }
    }
    // Canonical selections share a capture regardless of click order.
    std::sort(paths.begin(), paths.end());
    paths.erase(std::unique(paths.begin(), paths.end()), paths.end());
    std::sort(names.begin(), names.end());
    names.erase(std::unique(names.begin(), names.end()), names.end());
    auto& state = *m_state;
    const double now = state.readClock();
    std::lock_guard<std::mutex> lock(state.mutex);
    state.releaseExpired(now);
    if (paths.empty())
    {
        state.requests.erase(owner);
        return { std::make_shared<const manager::Metadata>(manager::Metadata{ { "state", "idle" } }), false };
    }
    auto found = state.requests.find(owner);
    const bool changed = found == state.requests.end() || found->second.paths != paths || found->second.names != names;
    if (found == state.requests.end() && state.requests.size() >= 32)
    {
        throw std::invalid_argument("Too many active property inspectors");
    }
    if (changed)
    {
        State::Request request{ std::move(paths),
                                std::move(names),
                                ++state.revision,
                                now + 2.0,
                                false,
                                std::make_shared<const manager::Metadata>(manager::Metadata{ { "state", "pending" } }) };
        found = state.requests.insert_or_assign(owner, std::move(request)).first;
    }
    auto& request = found->second;
    request.deadline = now + 2.0;
    const bool wake = (changed || refresh) && !request.pending;
    request.pending = request.pending || wake;
    return { request.snapshot, wake };
}
std::vector<InspectionDemand> PropertyInspection::collect()
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.authoring");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PropertyInspection.collect");

    auto& state = *m_state;
    const double now = state.readClock();
    std::lock_guard<std::mutex> lock(state.mutex);
    state.releaseExpired(now);
    std::vector<InspectionDemand> result;
    for (const auto& entry : state.requests)
    {
        const auto& request = entry.second;
        auto found = std::find_if(result.begin(), result.end(),
                                  [&](const auto& demand)
                                  { return demand.paths == request.paths && demand.names == request.names; });
        if (found == result.end())
        {
            result.push_back({ request.paths, request.names, {} });
            found = std::prev(result.end());
        }
        found->readers.emplace_back(entry.first, request.revision);
    }
    return result;
}
void PropertyInspection::publish(const InspectionDemand& demand, manager::Metadata snapshot)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.authoring");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PropertyInspection.publish");

    auto retained = std::make_shared<const manager::Metadata>(std::move(snapshot));
    auto& state = *m_state;
    std::lock_guard<std::mutex> lock(state.mutex);
    for (const auto& reader : demand.readers)
    {
        auto found = state.requests.find(reader.first);
        if (found != state.requests.end() && found->second.revision == reader.second)
        {
            found->second.snapshot = retained;
            found->second.pending = false;
        }
    }
}
}
}
}
