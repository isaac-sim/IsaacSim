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

#include "Storage.hpp"

#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cuda.h>
#include <exception>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{
namespace details
{

/**
 * @brief Owning wrapper around a CUDA event that can outlive its Storage.
 * @details Quarantining an event parks the allocation and a self-reference on the event itself, so a
 *          CUDA failure leaks memory rather than freeing something the device may still touch.
 */
class CudaEvent
{
public:
    CudaEvent(Device device, cuda::Event event) : m_device(device), m_event(event)
    {
    }

    ~CudaEvent() noexcept
    {
        try
        {
            DeviceGuard deviceGuard(m_device);
            cuda::CudaRuntime::getInstance(false).destroyEvent(m_event, false);
        }
        catch (...)
        {
        }
    }

    CudaEvent(const CudaEvent&) = delete;
    CudaEvent& operator=(const CudaEvent&) = delete;

    cuda::Event get() const
    {
        return m_event;
    }

    Device device() const
    {
        return m_device;
    }

    void quarantine(std::shared_ptr<std::byte[]> allocation, const std::shared_ptr<CudaEvent>& self) noexcept
    {
        m_quarantinedAllocation = std::move(allocation);
        m_quarantinedSelf = self;
    }

private:
    Device m_device;
    cuda::Event m_event;
    std::shared_ptr<std::byte[]> m_quarantinedAllocation;
    std::shared_ptr<CudaEvent> m_quarantinedSelf;
};

/** @brief Host-side producer completion shared by access scopes and nonblocking retirement. */
class HostReadiness
{
public:
    explicit HostReadiness(std::shared_future<void> ready) : m_ready(std::move(ready))
    {
    }

    bool isReady() const
    {
        return m_ready.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    }

    void wait() const
    {
        m_ready.get();
    }

    void quarantine(std::shared_ptr<std::byte[]> allocation, const std::shared_ptr<HostReadiness>& self) noexcept
    {
        m_quarantinedAllocation = std::move(allocation);
        m_quarantinedSelf = self;
    }

private:
    std::shared_future<void> m_ready;
    std::shared_ptr<std::byte[]> m_quarantinedAllocation;
    std::shared_ptr<HostReadiness> m_quarantinedSelf;
};

namespace
{

std::shared_ptr<CudaEvent> recordCudaEvent(const Device& device, std::uintptr_t stream)
{
    DeviceGuard deviceGuard(device);
    auto& cudaRuntime = cuda::CudaRuntime::getInstance();
    cuda::Event event = nullptr;
    cudaRuntime.createEvent(&event, CU_EVENT_DISABLE_TIMING);
    std::shared_ptr<CudaEvent> result;
    try
    {
        result = std::make_shared<CudaEvent>(device, event);
    }
    catch (...)
    {
        cudaRuntime.destroyEvent(event, false);
        throw;
    }
    cudaRuntime.recordEvent(event, reinterpret_cast<CUstream>(stream));
    return result;
}

using ReleaseBatchCallback = std::pair<void (*)(void*), void*>;

// The callbacks deferUntilReleaseBatchEnds() schedules on this thread, while the retirement worker makes a batch.
std::vector<ReleaseBatchCallback>*& currentReleaseBatch() noexcept
{
    thread_local std::vector<ReleaseBatchCallback>* s_batch = nullptr;
    return s_batch;
}

class RetirementService
{
public:
    struct Job
    {
        Job(std::shared_ptr<std::byte[]> selectedAllocation, std::shared_ptr<CudaEvent> selectedCompletion) noexcept
            : allocation(std::move(selectedAllocation)), completion(std::move(selectedCompletion))
        {
        }

        Job(std::shared_ptr<std::byte[]> selectedAllocation, std::shared_ptr<HostReadiness> selectedReadiness) noexcept
            : allocation(std::move(selectedAllocation)), hostReady(std::move(selectedReadiness))
        {
        }

        Job(Job&&) noexcept = default;
        Job& operator=(Job&&) noexcept = default;
        Job(const Job&) = delete;
        Job& operator=(const Job&) = delete;

        std::shared_ptr<std::byte[]> allocation;
        std::shared_ptr<CudaEvent> completion;
        std::shared_ptr<HostReadiness> hostReady;
    };

    static void defer(std::shared_ptr<std::byte[]> allocation, std::shared_ptr<CudaEvent> completion) noexcept
    {
        Job job(std::move(allocation), std::move(completion));
        if (!_shutdownStarted().load())
        {
            bool completed = false;
            try
            {
                DeviceGuard deviceGuard(job.completion->device());
                completed = cuda::CudaRuntime::getInstance(false).queryEvent(job.completion->get()) ==
                            cuda::EventStatus::eComplete;
            }
            catch (...)
            {
            }
            // Release completed providers on the calling thread, after restoring its CUDA device.
            // Pending or failed queries still use the worker's safe retirement/quarantine path.
            if (completed)
            {
                return;
            }
        }
        _deferJob(job);
    }

    static void defer(std::shared_ptr<std::byte[]> allocation, std::shared_ptr<HostReadiness> readiness) noexcept
    {
        Job job(std::move(allocation), std::move(readiness));
        _deferJob(job);
    }

private:
    static void _deferJob(Job& job) noexcept
    {
        if (_shutdownStarted().load())
        {
            _quarantine(std::move(job));
            return;
        }
        try
        {
            _instance()._enqueue(job);
        }
        catch (...)
        {
            _quarantine(std::move(job));
        }
    }

    RetirementService() : m_worker([this] { _run(); })
    {
    }

    ~RetirementService()
    {
        _shutdownStarted().store(true);
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stopping = true;
        }
        m_changed.notify_one();
        if (m_worker.joinable())
        {
            m_worker.join();
        }
        for (Job& job : m_jobs)
        {
            _quarantine(std::move(job));
        }
    }

    static RetirementService& _instance()
    {
        static RetirementService s_service;
        return s_service;
    }

    static std::atomic<bool>& _shutdownStarted()
    {
        static std::atomic<bool> s_started{ false };
        return s_started;
    }

    static void _quarantine(Job job) noexcept
    {
        if (job.hostReady)
        {
            auto ready = std::move(job.hostReady);
            ready->quarantine(std::move(job.allocation), ready);
            return;
        }
        if (!job.completion)
        {
            return;
        }
        // A self-cycle on the already allocated event retains both the event and allocation. This
        // fallback never waits for device work, so process shutdown cannot hang on a stalled event.
        std::shared_ptr<CudaEvent> completion = std::move(job.completion);
        completion->quarantine(std::move(job.allocation), completion);
    }

    void _enqueue(Job& job)
    {
        bool accepted = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_stopping)
            {
                m_jobs.push_back(std::move(job));
                accepted = true;
            }
        }
        if (!accepted)
        {
            _quarantine(std::move(job));
        }
        // The worker is not woken here. A job is queued only after its owner found it still pending, so a wake-up
        // would find it pending again, while costing the releasing thread a futex wake-up on every deferred release.
    }

    void _run() noexcept
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        while (!m_stopping)
        {
            // The timeout is the only wake-up for queued jobs; the destructor signals shutdown.
            m_changed.wait_for(lock, std::chrono::milliseconds(1));
            if (m_stopping)
            {
                break;
            }

            // Deleters that run in this pass may schedule work for the end of their batch, such as taking a lock once
            // for it. A batch ends with the pass or after s_kMaxBatchReleases releases, whichever comes first, so its
            // callbacks run within a bounded number of releases however many jobs are queued.
            std::vector<ReleaseBatchCallback> batch;
            size_t batchReleases = 0;
            const auto endBatch = [&]
            {
                currentReleaseBatch() = nullptr;
                if (!batch.empty())
                {
                    // Without the queue mutex, as for the deleters themselves.
                    lock.unlock();
                    for (const auto& [callback, context] : batch)
                    {
                        callback(context);
                    }
                    batch.clear();
                    lock.lock();
                }
                batchReleases = 0;
            };
            currentReleaseBatch() = &batch;
            // A pass checks each job queued before it once, in order, so jobs that keep arriving and completing cannot
            // keep it, and its batch, from ending. Jobs are only appended meanwhile, so indices stay valid.
            size_t remaining = m_jobs.size();
            size_t index = 0;
            while (index < remaining)
            {
                auto iterator = m_jobs.begin() + static_cast<std::ptrdiff_t>(index);
                cuda::EventStatus status = cuda::EventStatus::eFailed;
                bool reportedFailure = false;
                try
                {
                    if (iterator->hostReady)
                    {
                        status = cuda::EventStatus::eNotReady;
                        if (iterator->hostReady->isReady())
                        {
                            status = cuda::EventStatus::eFailed;
                            iterator->hostReady->wait();
                            status = cuda::EventStatus::eComplete;
                        }
                    }
                    else
                    {
                        DeviceGuard deviceGuard(iterator->completion->device());
                        status = cuda::CudaRuntime::getInstance(false).queryEvent(iterator->completion->get());
                    }
                }
                catch (const std::exception& exception)
                {
                    std::fprintf(stderr, "Array retirement: %s failed: %s\n",
                                 iterator->hostReady ? "host producer readiness" : "CUDA completion check",
                                 exception.what());
                    reportedFailure = true;
                }
                catch (...)
                {
                    std::fprintf(stderr, "Array retirement: %s failed with an unknown exception\n",
                                 iterator->hostReady ? "host producer readiness" : "CUDA completion check");
                    reportedFailure = true;
                }

                if (status == cuda::EventStatus::eComplete)
                {
                    Job completed = std::move(*iterator);
                    m_jobs.erase(iterator);
                    --remaining;
                    lock.unlock();
                    // A provider deleter may itself release another access. Run it without the
                    // queue mutex so recursive retirement cannot deadlock this worker.
                    completed.allocation.reset();
                    completed.completion.reset();
                    lock.lock();
                    if (++batchReleases == s_kMaxBatchReleases)
                    {
                        endBatch();
                        currentReleaseBatch() = &batch;
                    }
                }
                else if (status == cuda::EventStatus::eNotReady)
                {
                    ++index;
                }
                else
                {
                    if (!reportedFailure)
                    {
                        std::fprintf(stderr, "Array retirement: CUDA completion query failed; quarantining allocation\n");
                    }
                    Job failed = std::move(*iterator);
                    m_jobs.erase(iterator);
                    --remaining;
                    lock.unlock();
                    _quarantine(std::move(failed));
                    lock.lock();
                }
            }
            endBatch();
        }
    }

    static constexpr size_t s_kMaxBatchReleases = 64;

    std::mutex m_mutex;
    std::condition_variable m_changed;
    std::vector<Job> m_jobs;
    bool m_stopping{ false };
    std::thread m_worker;
};

} // namespace

struct Storage::Quarantine
{
    std::shared_ptr<std::byte[]> allocation;
    std::shared_ptr<CudaEvent> producer;
    std::unordered_map<std::uintptr_t, std::shared_ptr<CudaEvent>> readers;
};

Storage::Storage(std::shared_ptr<std::byte[]> data, size_t capacity, Device device)
    : m_data(std::move(data)),
      m_pointer(m_data.get()),
      m_capacity(capacity),
      m_device(device),
      m_quarantineAnchor(std::make_unique<Quarantine>())
{
}

Storage::~Storage() noexcept
{
    std::shared_ptr<CudaEvent> ready;
    std::unordered_map<std::uintptr_t, std::shared_ptr<CudaEvent>> readers;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        ready = std::move(m_ready);
        readers = std::move(m_readerCompletions);
    }
    // An empty imported tensor may have a null pointer with a live owner/deleter. Its
    // producer still has to complete before that owner is released.
    if (m_hostReady)
    {
        try
        {
            if (m_hostReady->isReady())
            {
                // Completed imports keep their provider cleanup on the releasing thread.
                // A failed producer still does not certify safe reclamation.
                m_hostReady->wait();
            }
            else
            {
                RetirementService::defer(m_data, std::move(m_hostReady));
            }
        }
        catch (...)
        {
            m_hostReady->quarantine(m_data, m_hostReady);
        }
    }
    if (m_data)
    {
        if (ready)
        {
            RetirementService::defer(m_data, std::move(ready));
        }
        for (auto& reader : readers)
        {
            RetirementService::defer(m_data, std::move(reader.second));
        }
    }
}

std::shared_ptr<std::byte[]> Storage::data() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_data;
}

std::byte* Storage::pointer() const
{
    return m_pointer;
}

size_t Storage::capacity() const
{
    return m_capacity;
}

Device Storage::device() const
{
    return m_device;
}

void Storage::beginRead(std::uintptr_t stream)
{
    _waitForHostReadiness();
    std::shared_ptr<CudaEvent> ready;
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        _requireWaitCanFinish(m_writerActive, "acquireRead()");
        m_accessChanged.wait(lock, [this] { return !m_writerActive || m_quarantined; });
        if (m_quarantined)
        {
            throw std::runtime_error("Array access: storage was quarantined after a CUDA synchronization failure");
        }
        _addHolder();
        ++m_activeReaders;
        ready = m_ready;
    }
    if (!m_device.isCuda() || !ready)
    {
        return;
    }
    try
    {
        DeviceGuard deviceGuard(m_device);
        cuda::CudaRuntime::getInstance().waitEvent(reinterpret_cast<CUstream>(stream), ready->get(), 0);
    }
    catch (...)
    {
        _cancelRead();
        throw;
    }
}

void Storage::endRead(std::uintptr_t stream, bool throwOnError, std::thread::id owner)
{
    std::shared_ptr<CudaEvent> completion;
    std::exception_ptr error;
    if (m_device.isCuda())
    {
        try
        {
            // Keep CUDA record order and map replacement order identical when two readers finish
            // on the same stream. Storage retains the latest event until a write or destruction.
            std::lock_guard<std::mutex> lock(m_mutex);
            completion = recordCudaEvent(m_device, stream);
            m_readerCompletions.insert_or_assign(stream, completion);
        }
        catch (...)
        {
            error = std::current_exception();
            if (completion ? !_synchronizeEvent(completion) : !_synchronizeStream(stream))
            {
                if (completion)
                {
                    std::shared_ptr<std::byte[]> allocation;
                    {
                        std::lock_guard<std::mutex> lock(m_mutex);
                        allocation = m_data;
                    }
                    completion->quarantine(std::move(allocation), completion);
                }
                _quarantine();
            }
            completion.reset();
        }
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        --m_activeReaders;
        _removeHolder(owner);
    }
    m_accessChanged.notify_all();

    if (error && throwOnError)
    {
        std::rethrow_exception(error);
    }
}

void Storage::beginWrite(std::uintptr_t stream)
{
    _waitForHostReadiness();
    std::shared_ptr<CudaEvent> ready;
    std::unordered_map<std::uintptr_t, std::shared_ptr<CudaEvent>> readers;
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        _requireWaitCanFinish(m_writerActive || m_activeReaders != 0, "acquireWrite()");
        m_accessChanged.wait(lock, [this] { return (!m_writerActive && m_activeReaders == 0) || m_quarantined; });
        if (m_quarantined)
        {
            throw std::runtime_error("Array access: storage was quarantined after a CUDA synchronization failure");
        }
        ready = m_ready;
        readers = m_readerCompletions;
        _addHolder();
        m_writerActive = true;
    }
    _orderWriteAfter(stream, ready, readers);
}

// Non-blocking counterpart of beginWrite(): reports contention rather than waiting for it, so a
// caller holding its own retained access can fall back to a fresh allocation.
bool Storage::tryBeginWrite(std::uintptr_t stream)
{
    if (m_hostReady && !m_hostReady->isReady())
    {
        return false;
    }
    _waitForHostReadiness();
    std::shared_ptr<CudaEvent> ready;
    std::unordered_map<std::uintptr_t, std::shared_ptr<CudaEvent>> readers;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_quarantined)
        {
            throw std::runtime_error("Array access: storage was quarantined after a CUDA synchronization failure");
        }
        if (m_writerActive || m_activeReaders != 0)
        {
            return false;
        }
        ready = m_ready;
        readers = m_readerCompletions;
        _addHolder();
        m_writerActive = true;
    }
    _orderWriteAfter(stream, ready, readers);
    return true;
}

void Storage::endWrite(std::uintptr_t stream, bool throwOnError, std::thread::id owner)
{
    std::shared_ptr<CudaEvent> ready;
    std::exception_ptr error;
    if (m_device.isCuda())
    {
        try
        {
            ready = recordCudaEvent(m_device, stream);
        }
        catch (...)
        {
            error = std::current_exception();
            if (!_synchronizeStream(stream))
            {
                _quarantine();
            }
        }
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_quarantined)
        {
            m_ready = std::move(ready);
            m_readerCompletions.clear();
        }
        m_writerActive = false;
        _removeHolder(owner);
    }
    m_accessChanged.notify_all();

    if (error && throwOnError)
    {
        std::rethrow_exception(error);
    }
}

void Storage::recordExternalWrite(std::uintptr_t stream)
{
    _waitForHostReadiness();
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_writerActive || m_activeReaders != 0)
        {
            throw std::runtime_error("recordCudaWrite(): scoped access is active for this allocation");
        }
        if (m_quarantined)
        {
            throw std::runtime_error("recordCudaWrite(): storage is quarantined");
        }
        _addHolder();
        m_writerActive = true;
    }
    endWrite(stream, true, std::this_thread::get_id());
}

void Storage::synchronizeReady() const
{
    _waitForHostReadiness();
    std::shared_ptr<CudaEvent> ready;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        ready = m_ready;
    }
    if (ready && !_synchronizeEvent(ready))
    {
        throw std::runtime_error("Array: failed to synchronize CUDA producer readiness");
    }
}

void Storage::setHostReadiness(std::shared_future<void> ready)
{
    // Only used by deferred import, before the new Storage is exposed or shared.
    m_hostReady = std::make_shared<HostReadiness>(std::move(ready));
}

void Storage::_waitForHostReadiness() const
{
    if (m_hostReady)
    {
        m_hostReady->wait();
    }
}

// Queues the admitted writer's stream behind the previous producer and every completed reader.
// Releases the admission if the CUDA handshake fails, so a throw never strands the storage.
void Storage::_orderWriteAfter(std::uintptr_t stream,
                               const std::shared_ptr<CudaEvent>& ready,
                               const std::unordered_map<std::uintptr_t, std::shared_ptr<CudaEvent>>& readers)
{
    if (!m_device.isCuda())
    {
        return;
    }
    try
    {
        DeviceGuard deviceGuard(m_device);
        auto& cudaRuntime = cuda::CudaRuntime::getInstance();
        if (ready)
        {
            cudaRuntime.waitEvent(reinterpret_cast<CUstream>(stream), ready->get(), 0);
        }
        for (const auto& reader : readers)
        {
            cudaRuntime.waitEvent(reinterpret_cast<CUstream>(stream), reader.second->get(), 0);
        }
    }
    catch (...)
    {
        _cancelWrite();
        throw;
    }
}

// Requires m_mutex. A thread blocked here can never release the scope it already holds, so the
// wait would never end. Reject it with a diagnostic instead: a silent hang is far harder to attribute, and this
// is reachable from ordinary code -- a retained DLPack export holds read access for as long as
// its consumer keeps the tensor, and the next write to that allocation runs on the same thread.
// Cross-thread contention is left to wait, since another thread can still make progress.
void Storage::_requireWaitCanFinish(bool wouldBlock, const char* callerName) const
{
    if (!wouldBlock || m_quarantined || m_holders.count(std::this_thread::get_id()) == 0)
    {
        return;
    }
    throw std::runtime_error(std::string(callerName) +
                             ": the calling thread already holds an access scope over this allocation, so waiting "
                             "for it would deadlock; release that scope first, or use tryAcquireWrite()");
}

// Both helpers require m_mutex. The holder is keyed by the acquiring thread rather than the
// releasing one, so moving an access to another thread and releasing it there stays balanced.
//
// _addHolder() allocates a node and may rehash, so it can throw. Every acquire path must therefore
// order it *before* it sets m_activeReaders/m_writerActive, and must leave nothing that throws
// after that point: a throw once the admission state is set escapes the acquire without ever
// constructing a scope to release it, stranding the storage so every later writer waits on a
// predicate that can no longer come true. Throwing ahead of the admission needs no unwind, since
// no state has changed yet.
void Storage::_addHolder()
{
    ++m_holders[std::this_thread::get_id()];
}

void Storage::_removeHolder(std::thread::id owner)
{
    const auto holder = m_holders.find(owner);
    if (holder != m_holders.end() && --holder->second == 0)
    {
        m_holders.erase(holder);
    }
}

void Storage::_cancelRead()
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        --m_activeReaders;
        _removeHolder(std::this_thread::get_id());
    }
    m_accessChanged.notify_all();
}

void Storage::_cancelWrite()
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_writerActive = false;
        _removeHolder(std::this_thread::get_id());
    }
    m_accessChanged.notify_all();
}

bool Storage::_synchronizeStream(std::uintptr_t stream) const noexcept
{
    try
    {
        DeviceGuard deviceGuard(m_device);
        return cuda::CudaRuntime::getInstance(false).synchronizeStream(reinterpret_cast<CUstream>(stream), false);
    }
    catch (...)
    {
        return false;
    }
}

bool Storage::_synchronizeEvent(const std::shared_ptr<CudaEvent>& event) const noexcept
{
    try
    {
        DeviceGuard deviceGuard(m_device);
        return cuda::CudaRuntime::getInstance(false).synchronizeEvent(event->get(), false);
    }
    catch (...)
    {
        return false;
    }
}

bool deferUntilReleaseBatchEnds(void (*callback)(void*), void* context) noexcept
{
    std::vector<ReleaseBatchCallback>* batch = currentReleaseBatch();
    if (batch == nullptr || callback == nullptr)
    {
        return false;
    }
    try
    {
        batch->emplace_back(callback, context);
        return true;
    }
    catch (...)
    {
        return false;
    }
}

void Storage::_quarantine() noexcept
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_quarantined)
    {
        return;
    }
    m_quarantineAnchor->allocation = std::move(m_data);
    m_quarantineAnchor->producer = std::move(m_ready);
    m_quarantineAnchor->readers = std::move(m_readerCompletions);
    (void)m_quarantineAnchor.release();
    m_quarantined = true;
}

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
