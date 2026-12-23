// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/manager/ViewportManager.hpp"

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace manager
{
namespace
{
template <typename Map>
decltype(auto) lookup(Map& values, const std::string& key, const char* kind)
{
    const auto found = values.find(key);
    if (found == values.end())
    {
        throw isaacsim::viewports::manager::ResourceNotFound(std::string("Unknown ") + kind + " '" + key + "'");
    }
    return (found->second);
}
using Clock = std::chrono::steady_clock;
std::string createIdentifier()
{
    static std::atomic<uint64_t> s_sequence{ 0 };
    return std::to_string(Clock::now().time_since_epoch().count()) + "-" + std::to_string(++s_sequence);
}
}

Metadata describeSource(const ViewportSource& source)
{
    return { { "id", source.sourceId },
             { "label", source.label },
             { "provider", source.provider },
             { "capabilities", source.capabilities },
             { "clock", source.clock ? Metadata(*source.clock) : Metadata(nullptr) } };
}

Metadata ViewportConnection::pickingCapabilities() const
{
    return { { "point", false },
             { "region", false },
             { "multiple_hits", false },
             { "exact_capture", false },
             { "native_events", false } };
}
Metadata ViewportConnection::pick(const Metadata&)
{
    throw std::invalid_argument("This viewport source does not support picking");
}
std::optional<ViewportFrame> ViewportConnection::readFrame()
{
    throw std::logic_error("This source does not provide image frames");
}

class ViewportManager::State : public std::enable_shared_from_this<ViewportManager::State>
{
public:
    struct Output
    {
        ViewportSource source;
        uint64_t generation = 0;
        std::optional<std::pair<std::string, uint64_t>> producerIdentity;
        std::shared_ptr<ViewportConnection> connection;
        Metadata presentation;
        std::string phase = "starting";
        Metadata error;
        std::set<std::string> consumers;
        bool running = false;
        bool pending = false;
        bool needsConnect = true;
        std::recursive_mutex lock;
    };
    struct Pane
    {
        std::shared_ptr<Output> output;
        std::string owner;
        bool visible = true;
        uint32_t width = 1280;
        uint32_t height = 720;
        Clock::time_point lastSeen = Clock::now();
    };

    std::recursive_mutex lock;
    std::condition_variable_any changed;
    std::map<std::string, ViewportSource> sources;
    std::map<std::string, std::shared_ptr<Output>> outputs;
    std::map<std::string, Pane> panes;
    uint64_t generation = 0;
    size_t workers = 0;
    bool stopped = false;

    Pane& getOwned(const std::string& id, const std::string& owner)
    {
        auto& pane = lookup(panes, id, "viewport");
        if (pane.owner != owner)
        {
            throw PermissionError("Viewport '" + id + "' belongs to another owner");
        }
        pane.lastSeen = Clock::now();
        return pane;
    }
    Metadata describe(const std::string& id, const Pane& pane)
    {
        return { { "id", id },
                 { "source", pane.output->source.sourceId },
                 { "phase", pane.output->phase },
                 { "error", pane.output->error },
                 { "visible", pane.visible },
                 { "width", pane.width },
                 { "height", pane.height },
                 { "presentation", pane.output->presentation } };
    }
    void schedule(const std::shared_ptr<Output>& output)
    {
        std::lock_guard<std::recursive_mutex> guard(lock);
        output->pending = true;
        if (output->running)
        {
            return;
        }
        output->running = true;
        ++workers;
        try
        {
            std::thread(
                [self = shared_from_this(), output = output]() mutable
                {
                    self->run(output);
                    output.reset();
                    std::lock_guard<std::recursive_mutex> guard(self->lock);
                    --self->workers;
                    self->changed.notify_all();
                })
                .detach();
        }
        catch (...)
        {
            output->running = false;
            --workers;
            changed.notify_all();
            throw;
        }
    }
    void run(const std::shared_ptr<Output>& output)
    {
        for (;;)
        {
            bool connect;
            {
                std::lock_guard<std::recursive_mutex> guard(lock);
                if (!output->pending)
                {
                    output->running = false;
                    return;
                }
                output->pending = false;
                connect = output->needsConnect;
                output->needsConnect = false;
            }
            apply(output, connect);
        }
    }
    void release(const std::shared_ptr<Output>& output)
    {
        auto connection = std::move(output->connection);
        if (connection)
        {
            try
            {
                connection->close();
            }
            catch (const std::exception& error)
            {
                std::lock_guard<std::recursive_mutex> guard(lock);
                output->phase = "failed";
                output->error = std::string("Cleanup failed: ") + error.what();
            }
            catch (...)
            {
                std::lock_guard<std::recursive_mutex> guard(lock);
                output->phase = "failed";
                output->error = "Cleanup failed: unknown provider exception";
            }
        }
    }
    void apply(const std::shared_ptr<Output>& output, bool connect)
    {
        // Only this worker sets the connection, so connect without the output lock: readFrame, pickingCapabilities
        // and pick return their not-connected results instead of waiting for a slow provider.
        std::unique_lock<std::recursive_mutex> outputGuard(output->lock, std::defer_lock);
        try
        {
            std::shared_ptr<ViewportConnection> connection;
            if (connect)
            {
                connection = output->source.connect();
            }
            outputGuard.lock();
            if (connect)
            {
                output->connection = std::move(connection);
                if (!output->connection)
                {
                    throw std::invalid_argument("A connection factory returned no subscription");
                }
                auto presentation = output->connection->describe();
                if (!presentation.is_object() || !presentation.contains("type") || !presentation["type"].is_string())
                {
                    throw std::invalid_argument("A viewport connection must describe its presentation type");
                }
                std::lock_guard<std::recursive_mutex> guard(lock);
                output->presentation = std::move(presentation);
            }
            bool empty, visible = false, failed;
            uint32_t width = 1, height = 1;
            {
                std::lock_guard<std::recursive_mutex> guard(lock);
                empty = output->consumers.empty();
                failed = output->phase == "failed";
                for (const auto& id : output->consumers)
                {
                    const auto& pane = lookup(panes, id, "viewport");
                    if (pane.visible)
                    {
                        visible = true;
                        const auto area = uint64_t(pane.width) * pane.height;
                        const auto currentArea = uint64_t(width) * height;
                        if (area > currentArea || (area == currentArea && pane.width > width))
                        {
                            width = pane.width;
                            height = pane.height;
                        }
                    }
                }
            }
            if (empty)
            {
                release(output);
            }
            else if (output->connection && !failed)
            {
                output->connection->setDemand(visible, width, height);
                std::lock_guard<std::recursive_mutex> guard(lock);
                output->phase = "ready";
            }
        }
        catch (const std::exception& error)
        {
            fail(output, outputGuard, error.what());
        }
        catch (...)
        {
            fail(output, outputGuard, "Unknown provider exception");
        }
    }
    void fail(const std::shared_ptr<Output>& output, std::unique_lock<std::recursive_mutex>& outputGuard, std::string error)
    {
        if (!outputGuard.owns_lock())
        {
            outputGuard.lock();
        }
        {
            std::lock_guard<std::recursive_mutex> guard(lock);
            output->phase = "failed";
            output->error = std::move(error);
        }
        release(output);
    }
    void closePane(const std::string& id, const std::string& owner)
    {
        std::lock_guard<std::recursive_mutex> guard(lock);
        if (!panes.count(id))
        {
            return;
        }
        auto output = getOwned(id, owner).output;
        panes.erase(id);
        output->consumers.erase(id);
        if (output->consumers.empty())
        {
            outputs.erase(output->source.sourceId);
        }
        schedule(output);
    }
    void expire(double seconds)
    {
        std::lock_guard<std::recursive_mutex> guard(lock);
        std::vector<std::pair<std::string, std::string>> expired;
        for (const auto& item : panes)
        {
            if (std::chrono::duration<double>(Clock::now() - item.second.lastSeen).count() >= seconds)
            {
                expired.emplace_back(item.first, item.second.owner);
            }
        }
        for (const auto& item : expired)
        {
            closePane(item.first, item.second);
        }
    }
};

ViewportManager::ViewportManager() : m_state(std::make_shared<State>())
{
    ++m_state->workers;
    std::thread(
        [state = m_state]
        {
            std::unique_lock<std::recursive_mutex> guard(state->lock);
            while (!state->changed.wait_for(guard, std::chrono::seconds(5), [&] { return state->stopped; }))
            {
                state->expire(60.0);
            }
            --state->workers;
            state->changed.notify_all();
        })
        .detach();
}
ViewportManager::~ViewportManager()
{
    stop();
}
void ViewportManager::registerSource(ViewportSource source)
{
    if (source.sourceId.empty() || source.label.empty() || source.provider.empty() || !source.connect)
    {
        throw std::invalid_argument("A source requires an id, label, provider and connection factory");
    }
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->stopped)
    {
        throw std::runtime_error("The viewport manager has stopped");
    }
    const auto id = source.sourceId;
    if (!m_state->sources.emplace(id, std::move(source)).second)
    {
        throw std::invalid_argument("Source '" + id + "' is already registered");
    }
}
void ViewportManager::unregisterSource(const std::string& id)
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->outputs.count(id))
    {
        throw std::invalid_argument("Cannot unregister source '" + id + "' while it has open viewports");
    }
    lookup(m_state->sources, id, "source");
    m_state->sources.erase(id);
}
Metadata ViewportManager::listSources() const
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    Metadata result = Metadata::array();
    for (const auto& item : m_state->sources)
    {
        result.push_back(describeSource(item.second));
    }
    return result;
}
Metadata ViewportManager::open(const std::string& sourceId, const std::string& owner, std::string id)
{
    if (owner.empty())
    {
        throw std::invalid_argument("A viewport requires an owner");
    }
    if (id.empty())
    {
        id = createIdentifier();
    }
    if (id.size() > 128)
    {
        throw std::invalid_argument("Viewport ids must have at most 128 characters, got " + std::to_string(id.size()));
    }
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->stopped)
    {
        throw std::runtime_error("The viewport manager has stopped");
    }
    if (m_state->panes.count(id))
    {
        auto& pane = m_state->getOwned(id, owner);
        if (pane.output->source.sourceId != sourceId)
        {
            throw std::invalid_argument("Viewport '" + id + "' is already bound to source '" +
                                        pane.output->source.sourceId + "'");
        }
        return m_state->describe(id, pane);
    }
    size_t owned = 0;
    for (const auto& item : m_state->panes)
    {
        owned += item.second.owner == owner;
    }
    if (m_state->panes.size() >= 1024 || owned >= 128)
    {
        throw std::invalid_argument("Too many viewports: a manager holds at most 1024 and an owner at most 128");
    }
    auto source = lookup(m_state->sources, sourceId, "source");
    auto& output = m_state->outputs[sourceId];
    if (!output)
    {
        output = std::make_shared<State::Output>();
        output->source = std::move(source);
        output->generation = ++m_state->generation;
    }
    auto& pane = m_state->panes.emplace(id, State::Pane{ output, owner }).first->second;
    output->consumers.insert(id);
    auto result = m_state->describe(id, pane);
    m_state->schedule(output);
    return result;
}
Metadata ViewportManager::getState(const std::string& id, const std::string& owner)
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    return m_state->describe(id, m_state->getOwned(id, owner));
}
Metadata ViewportManager::listStates(const std::string& owner)
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    Metadata result = Metadata::array();
    for (auto& item : m_state->panes)
    {
        if (item.second.owner == owner)
        {
            item.second.lastSeen = Clock::now();
            result.push_back(m_state->describe(item.first, item.second));
        }
    }
    return result;
}
bool ViewportManager::hasSubscription(const std::string& viewportId,
                                      const std::string& owner,
                                      const std::string& sourceId) const
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    const auto pane = m_state->panes.find(viewportId);
    return pane != m_state->panes.end() && pane->second.owner == owner &&
           pane->second.output->source.sourceId == sourceId;
}
bool ViewportManager::isVisible(const std::string& sourceId) const
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    return std::any_of(m_state->panes.begin(), m_state->panes.end(),
                       [&](const auto& entry)
                       { return entry.second.visible && entry.second.output->source.sourceId == sourceId; });
}

Metadata ViewportManager::update(const std::string& id, const std::string& owner, bool visible, uint32_t width, uint32_t height)
{
    if (!width || !height || width > s_kMaxViewportDimension || height > s_kMaxViewportDimension)
    {
        throw std::invalid_argument("Viewport dimensions must be from 1 to " + std::to_string(s_kMaxViewportDimension) +
                                    ", got " + std::to_string(width) + " by " + std::to_string(height));
    }
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    auto& pane = m_state->getOwned(id, owner);
    pane.visible = visible;
    pane.width = width;
    pane.height = height;
    auto result = m_state->describe(id, pane);
    m_state->schedule(pane.output);
    return result;
}
std::optional<ViewportFrame> ViewportManager::readFrame(const std::string& id, const std::string& owner)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ViewportManager.readFrame");

    std::shared_ptr<State::Output> output;
    {
        std::lock_guard<std::recursive_mutex> guard(m_state->lock);
        output = m_state->getOwned(id, owner).output;
    }
    std::lock_guard<std::recursive_mutex> outputGuard(output->lock);
    if (!output->connection)
    {
        return std::nullopt;
    }
    auto frame = output->connection->readFrame();
    if (!frame)
    {
        return std::nullopt;
    }
    validateFrame(*frame);
    const auto identity = std::make_pair(frame->source, frame->generation);
    {
        std::lock_guard<std::recursive_mutex> guard(m_state->lock);
        // A provider may finish after this subscription was closed or replaced.
        if (m_state->getOwned(id, owner).output != output)
        {
            throw ResourceNotFound("Viewport '" + id + "' was replaced during the read");
        }
        if (output->producerIdentity && *output->producerIdentity != identity)
        {
            output->generation = ++m_state->generation;
        }
        output->producerIdentity = identity;
        frame->generation = output->generation;
    }
    frame->source = output->source.sourceId;
    if (frame->depth)
    {
        frame->depth->source = frame->source;
        frame->depth->generation = frame->generation;
    }
    return frame;
}
Metadata ViewportManager::pickingCapabilities(const std::string& id, const std::string& owner)
{
    std::shared_ptr<State::Output> output;
    {
        std::lock_guard<std::recursive_mutex> guard(m_state->lock);
        output = m_state->getOwned(id, owner).output;
    }
    std::lock_guard<std::recursive_mutex> guard(output->lock);
    return output->connection ? output->connection->pickingCapabilities() : Metadata::object();
}
Metadata ViewportManager::pick(const std::string& id, const std::string& owner, const Metadata& request)
{
    if (!request.is_object())
    {
        throw std::invalid_argument("Pick request must be an object");
    }
    std::shared_ptr<State::Output> output;
    {
        std::lock_guard<std::recursive_mutex> guard(m_state->lock);
        output = m_state->getOwned(id, owner).output;
    }
    std::lock_guard<std::recursive_mutex> outputGuard(output->lock);
    if (!output->connection)
    {
        throw ResourceNotFound("Viewport source is not ready");
    }
    const auto capabilities = output->connection->pickingCapabilities();
    const bool point = request.contains("x") || request.contains("y");
    if (point &&
        (request.contains("left") || request.contains("top") || request.contains("right") || request.contains("bottom")))
    {
        throw std::invalid_argument("Pick request cannot mix a point and a region");
    }
    if (request.contains("maximum_hits") &&
        (!request["maximum_hits"].is_number_integer() || request["maximum_hits"].get<int64_t>() < 1 ||
         request["maximum_hits"].get<int64_t>() > 4096))
    {
        throw std::invalid_argument("maximum_hits must be an integer between 1 and 4096");
    }
    if (!capabilities.value(point ? "point" : "region", false))
    {
        throw std::invalid_argument("Viewport source does not support this pick operation");
    }
    const std::vector<std::string> coordinates =
        point ? std::vector<std::string>{ "x", "y" } : std::vector<std::string>{ "left", "top", "right", "bottom" };
    for (const auto& name : coordinates)
    {
        if (!request.contains(name) || !request[name].is_number())
        {
            throw std::invalid_argument("Pick coordinates must be numbers");
        }
        const auto value = request[name].get<double>();
        if (!std::isfinite(value) || value < 0 || value > 1)
        {
            throw std::invalid_argument("Pick coordinates must be within [0, 1]");
        }
    }
    if (!point && (request["left"].get<double>() >= request["right"].get<double>() ||
                   request["top"].get<double>() >= request["bottom"].get<double>()))
    {
        throw std::invalid_argument("Pick region must be nonempty");
    }
    if (request.contains("capture") && !request["capture"].is_null() && !capabilities.value("exact_capture", false))
    {
        throw std::invalid_argument("Viewport source cannot pick an exact capture");
    }
    auto providerRequest = request;
    if (providerRequest.contains("capture") && providerRequest["capture"].is_object())
    {
        auto& capture = providerRequest["capture"];
        if (capture.contains("source") && !capture["source"].is_string())
        {
            throw std::invalid_argument("Pick capture source must be a string");
        }
        if (capture.value("source", std::string{}) == output->source.sourceId)
        {
            const auto generation = capture.contains("generation") ? capture["generation"] : Metadata(nullptr);
            const bool matches = generation == output->generation || generation == std::to_string(output->generation);
            if (!matches || !output->producerIdentity)
            {
                throw std::invalid_argument("Pick capture belongs to an obsolete source generation");
            }
            capture["source"] = output->producerIdentity->first;
            capture["generation"] = std::to_string(output->producerIdentity->second);
        }
    }
    auto result = output->connection->pick(providerRequest);
    {
        std::lock_guard<std::recursive_mutex> guard(m_state->lock);
        if (m_state->getOwned(id, owner).output != output)
        {
            throw ResourceNotFound("Viewport '" + id + "' was replaced during the pick");
        }
    }
    if (!result.is_object() || !result.contains("hits") || !result["hits"].is_array())
    {
        throw std::invalid_argument("Pick provider must return a hits array");
    }
    for (const auto& hit : result["hits"])
    {
        if (!hit.is_object() || !hit.contains("object_id") || !hit["object_id"].is_string())
        {
            throw std::invalid_argument("Pick hits require a stable string object_id");
        }
    }
    return result;
}
void ViewportManager::close(const std::string& id, const std::string& owner)
{
    m_state->closePane(id, owner);
}
void ViewportManager::expire(double idleSeconds)
{
    if (!std::isfinite(idleSeconds) || idleSeconds < 0)
    {
        throw std::invalid_argument("Inactivity interval must be finite and nonnegative");
    }
    m_state->expire(idleSeconds);
}
void ViewportManager::stop()
{
    std::map<std::string, ViewportSource> releasedSources;
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    m_state->stopped = true;
    for (auto& item : m_state->outputs)
    {
        item.second->consumers.clear();
        m_state->schedule(item.second);
    }
    m_state->outputs.clear();
    m_state->panes.clear();
    releasedSources.swap(m_state->sources);
    m_state->changed.notify_all();
}
bool ViewportManager::waitStopped(std::chrono::milliseconds timeout)
{
    std::unique_lock<std::recursive_mutex> guard(m_state->lock);
    return m_state->changed.wait_for(guard, timeout, [this] { return m_state->stopped && !m_state->workers; });
}
}
}
}
