// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <isaacsim/rendering/presentation/Completion.hpp>

#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace isaacsim
{
namespace rendering
{
namespace presentation
{
struct Completion::Resources
{
    std::function<bool()> wait;
    std::function<bool()> poll;
    std::shared_ptr<void> source;
};

Completion::Completion(std::function<bool()> wait, std::function<bool()> poll, std::shared_ptr<void> source)
    : m_resources(std::make_unique<Resources>(Resources{ std::move(wait), std::move(poll), std::move(source) }))
{
    if (!m_resources->wait)
    {
        throw std::invalid_argument("Producer completion requires a wait callback");
    }
}

Completion::~Completion()
{
    if (!wait())
    {
        // Failed synchronization cannot prove that the producer stopped using these resources. Preserve the
        // source and callback-owned events/contexts without allocating in this failure/destruction path.
        static_cast<void>(m_resources.release());
    }
}

bool Completion::wait() const noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_finished)
    {
        bool success = false;
        try
        {
            success = m_resources->wait();
        }
        catch (...)
        {
        }
        _finish(success);
    }
    return m_success;
}

bool Completion::isReadyInProducerContext() const
{
    std::unique_lock<std::mutex> lock(m_mutex, std::try_to_lock);
    if (!lock.owns_lock())
    {
        return false;
    }
    if (!m_finished && m_resources->poll && m_resources->poll())
    {
        _finish(true);
    }
    return m_finished && m_success;
}

void Completion::_finish(bool success) const
{
    m_success = success;
    m_finished = true;
    if (success)
    {
        m_resources.reset();
    }
}
}
}
}
