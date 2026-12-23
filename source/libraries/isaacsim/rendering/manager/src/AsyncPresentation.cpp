// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "AsyncPresentation.hpp"

#include "GpuPresentation.hpp"
#include "RendererBackend.hpp"

#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/rendering/presentation/DeferredImage.hpp>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{
namespace
{
constexpr size_t g_kMaxQueuedRequests = 32;

/** @brief Report an optional native-export failure while preserving ready pixel publications. */
void logNativeFailure(const char* operation)
{
    static const common::logging::Logger s_kLogger("isaacsim.rendering.manager");
    std::string message = std::string("Native texture export disabled after ") + operation;
    try
    {
        throw;
    }
    catch (const std::exception& exception)
    {
        message += std::string(": ") + exception.what();
    }
    catch (...)
    {
        message += ": unknown error";
    }
    s_kLogger.log(common::logging::LogLevel::eWarning, message);
}

}

class AsyncPresentation::Impl
{
public:
    struct Request
    {
        std::string product;
        std::string renderVar;
        uint64_t generation = 0;
        std::shared_ptr<RenderedImage> source;
        std::promise<void> ready;
        std::shared_ptr<presentation::DeferredImage> native;
    };

    explicit Impl(ExportOperations selectedOperations)
        : m_operations(std::move(selectedOperations)), m_worker([this] { _run(); })
    {
    }
    ~Impl()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stopping = true;
        }
        m_changed.notify_one();
        m_worker.join();
    }

    std::optional<Publication> enqueue(const std::string& product,
                                       const std::string& renderVar,
                                       std::shared_ptr<RenderedImage> source,
                                       bool native)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        // Bound retained mappings independently of consumer speed; rejected requests fall back to ready pixels.
        if (m_stopping)
        {
            return {};
        }
        if (m_requests.size() >= g_kMaxQueuedRequests)
        {
            if (!m_warnedQueueFull)
            {
                static const common::logging::Logger s_kLogger("isaacsim.rendering.manager");
                s_kLogger.log(common::logging::LogLevel::eWarning,
                              "Presentation queue is full; waiting for pixel readiness on the publishing thread. "
                              "Further queue saturation warnings are suppressed for this renderer.");
                m_warnedQueueFull = true;
            }
            return {};
        }
        Request request;
        request.product = product;
        request.renderVar = renderVar;
        const auto [generation, inserted] = m_generations.try_emplace(product, m_nextGeneration);
        if (inserted)
        {
            ++m_nextGeneration;
        }
        request.generation = generation->second;
        request.source = std::move(source);
        if (native && GpuPresentation::supports(*request.source))
        {
            request.native = std::make_shared<presentation::DeferredImage>();
        }
        Publication result{ request.ready.get_future().share(), request.native };
        m_requests.push_back(std::move(request));
        m_changed.notify_one();
        return result;
    }

    void removeProduct(const std::string& product)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_generations.erase(product);
            m_removed.insert(product);
        }
        m_changed.notify_one();
    }

private:
    // Caller holds mutex. Never insert an entry while checking a removed product's queued requests.
    bool _isCurrent(const Request& request) const
    {
        const auto generation = m_generations.find(request.product);
        return generation != m_generations.end() && request.generation == generation->second;
    }

    void _run()
    {
        // All EGL allocation, copying and destruction belongs to this worker.
        GpuPresentation presentation;
        bool failed = false;
        for (;;)
        {
            std::optional<Request> request;
            std::set<std::string> retire;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_changed.wait(lock, [&] { return m_stopping || !m_requests.empty() || !m_removed.empty(); });
                retire.swap(m_removed);
                if (!m_requests.empty())
                {
                    request.emplace(std::move(m_requests.front()));
                    m_requests.pop_front();
                }
                else if (m_stopping && retire.empty())
                {
                    break;
                }
            }
            if (!failed)
            {
                try
                {
                    for (const auto& product : retire)
                    {
                        if (m_operations.removeProduct)
                        {
                            m_operations.removeProduct(product);
                        }
                        else
                        {
                            presentation.removeProduct(product);
                        }
                    }
                }
                catch (...)
                {
                    logNativeFailure("product removal");
                    failed = true;
                }
            }
            if (!request)
            {
                continue;
            }
            try
            {
                if (request->source->waitUntilReady)
                {
                    request->source->waitUntilReady();
                }
                request->ready.set_value();
            }
            catch (...)
            {
                request->ready.set_exception(std::current_exception());
                if (request->native)
                {
                    request->native->complete({});
                }
                continue;
            }
            if (!request->native)
            {
                continue;
            }
            bool current;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                current = _isCurrent(*request);
            }
            std::shared_ptr<const common::frames::NativeImage> native;
            try
            {
                if (current && !failed)
                {
                    native = m_operations.copy ?
                                 m_operations.copy(request->product, request->renderVar, request->source) :
                                 presentation.copy(request->product, request->renderVar, request->source);
                }
            }
            catch (...)
            {
                // Pixel readiness already succeeded; only optional native presentation failed.
                logNativeFailure("image copy");
                failed = true;
            }
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (!_isCurrent(*request) && native)
                {
                    native->retire();
                }
            }
            request->native->complete(std::move(native));
        }
    }

    std::mutex m_mutex;
    std::condition_variable m_changed;
    std::deque<Request> m_requests;
    std::map<std::string, uint64_t> m_generations;
    // A recreated product must not match requests retaining its former generation.
    uint64_t m_nextGeneration = 0;
    std::set<std::string> m_removed;
    bool m_stopping = false;
    bool m_warnedQueueFull = false;
    ExportOperations m_operations;
    // Last: all state is constructed before the thread starts.
    std::thread m_worker;
};

AsyncPresentation::AsyncPresentation() : AsyncPresentation(ExportOperations{})
{
}

AsyncPresentation::AsyncPresentation(ExportOperations operations)
    : m_impl(std::make_unique<Impl>(std::move(operations)))
{
}
AsyncPresentation::~AsyncPresentation() = default;

std::optional<AsyncPresentation::Publication> AsyncPresentation::enqueue(const std::string& product,
                                                                         const std::string& renderVar,
                                                                         std::shared_ptr<RenderedImage> source,
                                                                         bool native)
{
    return m_impl->enqueue(product, renderVar, std::move(source), native);
}

void AsyncPresentation::removeProduct(const std::string& product)
{
    m_impl->removeProduct(product);
}
}
}
}
}
