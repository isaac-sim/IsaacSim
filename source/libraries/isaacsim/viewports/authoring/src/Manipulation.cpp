// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/authoring/Manipulation.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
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
Pose validatePose(Pose pose)
{
    double length = 0;
    for (float value : pose.position)
    {
        if (!std::isfinite(value))
        {
            throw std::invalid_argument("Pose requires a finite position[3] and orientation[4] (xyzw)");
        }
    }
    for (float value : pose.orientation)
    {
        if (!std::isfinite(value))
        {
            throw std::invalid_argument("Pose requires a finite position[3] and orientation[4] (xyzw)");
        }
        length += double(value) * value;
    }
    length = std::sqrt(length);
    if (std::abs(length - 1) > 0.001)
    {
        throw std::invalid_argument("Orientation must be a unit quaternion (xyzw)");
    }
    for (float& value : pose.orientation)
    {
        value = static_cast<float>(value / length);
    }
    return pose;
}
class LiveManipulation::State
{
public:
    struct Hold
    {
        std::string owner;
        std::string gesture;
        int64_t sequence;
        CapturedPose initial;
        Pose pose;
        double deadline;
        std::optional<int64_t> appliedAt;
    };
    std::shared_ptr<PoseBackend> backend;
    double leaseSeconds;
    std::function<double()> clock;
    std::map<std::string, Hold> holds;
    std::deque<std::pair<std::string, std::string>> gestures;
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
        for (auto it = holds.begin(); it != holds.end();)
        {
            if (it->second.deadline <= now)
            {
                backend->release(it->first);
                it = holds.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }
};
LiveManipulation::LiveManipulation(std::shared_ptr<PoseBackend> backend, double leaseSeconds, std::function<double()> clock)
    : m_state(std::make_unique<State>())
{
    if (!backend || !std::isfinite(leaseSeconds) || leaseSeconds <= 0)
    {
        throw std::invalid_argument("lease_seconds must be finite and positive and backend must be present");
    }
    m_state->backend = std::move(backend);
    m_state->leaseSeconds = leaseSeconds;
    m_state->clock = clock ? std::move(clock) : readSteadyClock;
}
LiveManipulation::~LiveManipulation()
{
    for (const auto& entry : m_state->holds)
    {
        m_state->backend->release(entry.first);
    }
}
Pose LiveManipulation::apply(const std::string& owner, const GestureCommand& command, const Activation& activation)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.authoring");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LiveManipulation.apply");

    const auto& action = command.action;
    if (action != "begin" && action != "update" && action != "heartbeat" && action != "end" && action != "cancel")
    {
        throw std::invalid_argument("Unknown manipulation action");
    }
    if (owner.empty() || command.path.empty())
    {
        throw std::invalid_argument("An owner and object identifier are required");
    }
    if (command.sequence < 0)
    {
        throw std::invalid_argument("A nonnegative sequence is required");
    }
    if (command.gesture.empty())
    {
        throw std::invalid_argument("A gesture identifier is required");
    }
    auto& state = *m_state;
    const double now = state.readClock();
    std::optional<Pose> pose;
    if (action == "update")
    {
        if (!command.pose)
        {
            throw std::invalid_argument("A pose is required for an update");
        }
        pose = validatePose(*command.pose);
    }
    state.releaseExpired(now);
    auto found = state.holds.find(command.path);
    if (action == "begin")
    {
        const auto identity = std::make_pair(owner, command.gesture);
        if (std::find(state.gestures.begin(), state.gestures.end(), identity) != state.gestures.end())
        {
            throw std::invalid_argument("This gesture has already begun; use a new gesture identifier");
        }
        if (found != state.holds.end())
        {
            throw std::invalid_argument("This body is already being manipulated");
        }
        auto initial = state.backend->capture(command.path);
        Pose initialPose;
        try
        {
            initialPose = validatePose(initial.pose);
        }
        catch (...)
        {
            state.backend->release(command.path);
            throw;
        }
        found = state.holds
                    .emplace(command.path, State::Hold{ owner, command.gesture, command.sequence, std::move(initial),
                                                        initialPose, now + state.leaseSeconds, std::nullopt })
                    .first;
        state.gestures.push_back(identity);
        if (state.gestures.size() > s_kGestureHistoryLimit)
        {
            state.gestures.pop_front();
        }
    }
    else if (found == state.holds.end() || found->second.owner != owner || found->second.gesture != command.gesture)
    {
        throw std::invalid_argument("The manipulation lease expired or belongs to another gesture");
    }
    else if (command.sequence <= found->second.sequence)
    {
        throw std::invalid_argument("Manipulation sequence must increase");
    }
    auto& held = found->second;
    held.sequence = command.sequence;
    held.deadline = now + state.leaseSeconds;
    if (pose)
    {
        held.pose = *pose;
    }
    const auto result = held.pose;
    try
    {
        if (action == "cancel")
        {
            state.backend->restore(command.path, held.initial, activation);
        }
        else
        {
            state.backend->hold(command.path, held.pose, activation);
        }
    }
    catch (...)
    {
        state.backend->release(command.path);
        state.holds.erase(found);
        throw;
    }
    if (action == "cancel" || action == "end")
    {
        state.backend->release(command.path);
        state.holds.erase(found);
    }
    else
    {
        held.appliedAt = activation.time;
    }
    return result;
}
void LiveManipulation::releaseExpired()
{
    m_state->releaseExpired(m_state->readClock());
}
void LiveManipulation::tick(const Activation& activation)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.authoring");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LiveManipulation.tick");

    auto& state = *m_state;
    state.releaseExpired(state.readClock());
    for (auto& entry : state.holds)
    {
        auto& held = entry.second;
        if (held.appliedAt != activation.time)
        {
            state.backend->hold(entry.first, held.pose, activation);
            held.appliedAt = activation.time;
        }
    }
    state.backend->flush(activation);
}
std::vector<std::string> LiveManipulation::getHeld() const
{
    std::vector<std::string> result;
    result.reserve(m_state->holds.size());
    for (const auto& entry : m_state->holds)
    {
        result.push_back(entry.first);
    }
    return result;
}
}
}
}
