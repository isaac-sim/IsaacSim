// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "isaacsim/viewports/adapters/EmbeddedVisualizer.hpp"

#include <isaacsim/viewports/manager/Frame.hpp>

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
namespace isaacsim
{
namespace viewports
{
namespace adapters
{
class EmbeddedVisualizer::State
{
public:
    std::string url;
    SceneWriter replace;
    std::function<void()> close;
    bool closed = false;
    mutable std::recursive_mutex lock;
};
EmbeddedVisualizer::EmbeddedVisualizer(std::string url, SceneWriter replaceScene, std::function<void()> close)
    : m_state(std::make_unique<State>())
{
    m_state->url = std::move(url);
    m_state->replace = std::move(replaceScene);
    m_state->close = std::move(close);
    const auto& address = m_state->url;
    auto origin = address.substr(0, address.find_first_of("/?#", 7));
    for (size_t index = 0; index < std::min<size_t>(7, origin.size()); ++index)
    {
        origin[index] = static_cast<char>(std::tolower(static_cast<unsigned char>(origin[index])));
    }
    const std::string host = "http://127.0.0.1";
    bool valid = origin == host;
    if (origin.compare(0, host.size() + 1, host + ":") == 0)
    {
        const auto port = origin.substr(host.size() + 1);
        valid = !port.empty() && port.size() <= 5 && port.find_first_not_of("0123456789") == std::string::npos &&
                std::stoul(port) <= 65535;
    }
    for (unsigned char value : address)
    {
        if (value < 32 || value == 127 || value == '\\')
        {
            valid = false;
        }
    }
    if (!valid)
    {
        throw std::invalid_argument("Embedded viewers must use an http://127.0.0.1 URL without credentials");
    }
}
manager::Metadata EmbeddedVisualizer::describe() const
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    return { { "type", "embedded" }, { "url", m_state->url }, { "scene_updates", bool(m_state->replace) } };
}
void EmbeddedVisualizer::replaceScene(const manager::Metadata& objects)
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (m_state->closed)
    {
        return;
    }
    if (m_state->replace)
    {
        m_state->replace(objects);
    }
    else if (!objects.empty())
    {
        throw std::invalid_argument("This embedded viewer does not accept managed debug objects");
    }
}
EmbeddedVisualizer::~EmbeddedVisualizer() = default;
void EmbeddedVisualizer::setDemand(bool, uint32_t, uint32_t)
{
}
void EmbeddedVisualizer::close()
{
    std::function<void()> cleanup;
    {
        std::lock_guard<std::recursive_mutex> guard(m_state->lock);
        if (m_state->closed)
        {
            return;
        }
        m_state->closed = true;
        cleanup = std::move(m_state->close);
        m_state->replace = {};
    }
    if (cleanup)
    {
        cleanup();
    }
}
}
}
}
