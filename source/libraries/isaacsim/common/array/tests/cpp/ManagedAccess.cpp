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

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cuda.h>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

using namespace isaacsim::common::array;
using isaacsim::common::cuda::CudaRuntime;

#define SKIP_IF_CUDA_UNAVAILABLE(device)                                                                               \
    do                                                                                                                 \
    {                                                                                                                  \
        if ((device) == Device::Cuda() && !(device).isAvailable())                                                     \
        {                                                                                                              \
            MESSAGE("Skipping: no CUDA device available (" << (device).toString() << ")");                             \
            return;                                                                                                    \
        }                                                                                                              \
    } while (false)

class ScopedCudaStream
{
public:
    explicit ScopedCudaStream(const Device& device) : m_device(device)
    {
        DeviceGuard deviceGuard(m_device);
        CudaRuntime::getInstance().createStream(&m_stream, CU_STREAM_NON_BLOCKING);
    }

    ~ScopedCudaStream()
    {
        try
        {
            DeviceGuard deviceGuard(m_device);
            CudaRuntime::getInstance(false).destroyStream(m_stream, false);
        }
        catch (...)
        {
        }
    }

    isaacsim::common::cuda::Stream get() const
    {
        return m_stream;
    }

    std::uintptr_t value() const
    {
        return reinterpret_cast<std::uintptr_t>(m_stream);
    }

private:
    Device m_device;
    isaacsim::common::cuda::Stream m_stream{ nullptr };
};

// Driver calls on the submitting thread can wait for unrelated allocation retirement. The callback must
// therefore finish independently of that thread, even if it blocks before the observation can start.
class ScopedCudaDelay
{
public:
    ScopedCudaDelay(const Device& device, isaacsim::common::cuda::Stream stream, std::chrono::milliseconds duration)
        : m_deviceGuard(device), m_stream(stream), m_duration(duration)
    {
        CudaRuntime::getInstance().launchHostFunction(m_stream, _delay, this);
    }

    ~ScopedCudaDelay()
    {
        CudaRuntime::getInstance(false).synchronizeStream(m_stream, false);
    }

    bool completed() const
    {
        return m_completed.load();
    }

private:
    static void CUDA_CB _delay(void* userData)
    {
        auto& delay = *static_cast<ScopedCudaDelay*>(userData);
        std::this_thread::sleep_for(delay.m_duration);
        delay.m_completed.store(true);
    }

    DeviceGuard m_deviceGuard;
    isaacsim::common::cuda::Stream m_stream;
    std::chrono::milliseconds m_duration;
    std::atomic<bool> m_completed{ false };
};

// A busy driver can finish the delay during setup. Each case must observe pending work at least once.
template <typename Check>
void checkWithPendingCudaWork(Check check)
{
    using namespace std::chrono_literals;
    for (const auto duration : { 100ms, 500ms, 2500ms })
    {
        if (check(duration))
        {
            return;
        }
    }
    FAIL("Expected pending CUDA work during the operation");
}

TEST_SUITE("ManagedAccess")
{
    TEST_CASE("synchronize() preserves CPU and empty access scopes")
    {
        ArrayReadAccess emptyRead;
        ArrayWriteAccess emptyWrite;
        CHECK_NOTHROW(emptyRead.synchronize());
        CHECK_NOTHROW(emptyWrite.synchronize());
        CHECK_FALSE(static_cast<bool>(emptyRead));
        CHECK_FALSE(static_cast<bool>(emptyWrite));

        Array array(std::vector<int32_t>{ 1, 2, 3 });
        {
            auto read = acquireRead(array);
            const auto* pointer = read.data();
            const auto bytes = read.nbytes();
            CHECK_NOTHROW(read.synchronize());
            CHECK_NOTHROW(read.synchronize());
            CHECK_UNARY(static_cast<bool>(read));
            CHECK(read.data() == pointer);
            CHECK(read.nbytes() == bytes);
            CHECK_FALSE(tryAcquireWrite(array).has_value());
            auto moved = std::move(read);
            CHECK_NOTHROW(read.synchronize());
            CHECK_NOTHROW(moved.synchronize());
            moved.release();
            CHECK_NOTHROW(moved.synchronize());
        }
        {
            auto write = acquireWrite(array);
            auto* pointer = write.data();
            const auto bytes = write.nbytes();
            CHECK_NOTHROW(write.synchronize());
            CHECK_NOTHROW(write.synchronize());
            CHECK_UNARY(static_cast<bool>(write));
            CHECK(write.data() == pointer);
            CHECK(write.nbytes() == bytes);
            CHECK_FALSE(tryAcquireWrite(array).has_value());
            auto moved = std::move(write);
            CHECK_NOTHROW(write.synchronize());
            CHECK_NOTHROW(moved.synchronize());
            REQUIRE(moved.data() != nullptr);
            static_cast<int32_t*>(moved.data())[0] = 7;
            moved.release();
            CHECK_NOTHROW(moved.synchronize());
        }
        auto read = acquireRead(array);
        CHECK(static_cast<const int32_t*>(read.data())[0] == 7);
    }

    TEST_CASE("synchronize() retains a live scope over a zero-element array")
    {
        for (const auto& device : { Device::Cpu(), Device::Cuda() })
        {
            SKIP_IF_CUDA_UNAVAILABLE(device);
            CAPTURE(device.toString());
            Array array = empty(Shape({ 0 }), Dtype::Int32(), device);
            {
                const auto read = acquireRead(array);
                CHECK_NOTHROW(read.synchronize());
                CHECK_UNARY(static_cast<bool>(read));
                CHECK(read.nbytes() == 0);
                CHECK_FALSE(tryAcquireWrite(array).has_value());
            }
            {
                const auto write = acquireWrite(array);
                CHECK_NOTHROW(write.synchronize());
                CHECK_UNARY(static_cast<bool>(write));
                CHECK(write.nbytes() == 0);
                CHECK_FALSE(tryAcquireWrite(array).has_value());
            }
            CHECK(tryAcquireWrite(array).has_value());
        }
    }

    TEST_CASE("synchronize() completes CUDA dependencies before blocking pointer access")
    {
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);
        DeviceGuard deviceGuard(device);
        auto& runtime = CudaRuntime::getInstance();
        // A read waits for a producer; a write waits for a producer or a retired reader.
        for (const bool previousRead : { false, true })
        {
            for (const bool write : { false, true })
            {
                if (previousRead && !write)
                {
                    continue;
                }
                for (const bool defaultStream : { false, true })
                {
                    CAPTURE(previousRead);
                    CAPTURE(write);
                    CAPTURE(defaultStream);
                    checkWithPendingCudaWork(
                        [&](std::chrono::milliseconds duration)
                        {
                            ScopedCudaStream producer(device);
                            ScopedCudaStream consumer(device);
                            const auto accessStream = defaultStream ? 0 : consumer.value();
                            const std::vector<int32_t> expected{ 11, 22, 33, 44 };
                            const std::vector<int32_t> replacement{ 55, 66, 77, 88 };
                            Array source(expected, Dtype::Int32(), device);
                            Array array(previousRead ? expected : std::vector<int32_t>{ -1, -2, -3, -4 },
                                        Dtype::Int32(), device);
                            Array snapshot = empty(Shape({ 4 }), Dtype::Int32(), device);
                            std::vector<int32_t> observed(4, 0);
                            ScopedCudaDelay delay(device, producer.get(), duration);
                            if (previousRead)
                            {
                                auto read = acquireRead(array, producer.value());
                                auto destination = acquireWrite(snapshot, producer.value());
                                runtime.copyAsync(destination.data(), read.data(), read.nbytes(), producer.get());
                            }
                            else
                            {
                                auto read = acquireRead(source, producer.value());
                                auto destination = acquireWrite(array, producer.value());
                                runtime.copyAsync(destination.data(), read.data(), read.nbytes(), producer.get());
                            }
                            const auto usePointer = [&](auto access)
                            {
                                const bool producerPending = !delay.completed();
                                const auto* pointer = access.data();
                                access.synchronize();
                                CHECK(delay.completed());
                                access.synchronize();
                                CHECK_UNARY(static_cast<bool>(access));
                                CHECK(access.data() == pointer);
                                CHECK_FALSE(tryAcquireWrite(array).has_value());
                                if constexpr (std::is_same_v<decltype(access), ArrayWriteAccess>)
                                {
                                    runtime.copy(access.data(), replacement.data(), access.nbytes());
                                }
                                else
                                {
                                    runtime.copy(observed.data(), access.data(), access.nbytes());
                                }
                                return producerPending;
                            };
                            const bool producerPending = write ? usePointer(acquireWrite(array, accessStream)) :
                                                                 usePointer(acquireRead(array, accessStream));
                            if (write)
                            {
                                auto read = acquireRead(array);
                                read.synchronize();
                                runtime.copy(observed.data(), read.data(), read.nbytes());
                                CHECK(observed == replacement);
                            }
                            else
                            {
                                CHECK(observed == expected);
                            }
                            if (previousRead)
                            {
                                auto read = acquireRead(snapshot);
                                read.synchronize();
                                runtime.copy(observed.data(), read.data(), read.nbytes());
                                CHECK(observed == expected);
                            }
                            return producerPending;
                        });
                }
            }
        }
    }

    TEST_CASE("synchronize() on an explicit stream ignores unrelated CUDA work and empty scopes")
    {
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);
        DeviceGuard deviceGuard(device);
        for (const bool write : { false, true })
        {
            CAPTURE(write);
            checkWithPendingCudaWork(
                [&](std::chrono::milliseconds duration)
                {
                    ScopedCudaStream stream(device);
                    Array array(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
                    // Initialization must finish before blocking the unrelated legacy default stream.
                    {
                        auto access = acquireRead(array);
                        access.synchronize();
                    }
                    ScopedCudaDelay delay(device, nullptr, duration);
                    const auto checkScope = [](auto access)
                    {
                        auto moved = std::move(access);
                        access.synchronize(); // moved-from CUDA scope must not wait on stream 0.
                        moved.synchronize();
                        moved.release();
                        moved.synchronize(); // released CUDA scope must not wait on stream 0.
                    };
                    if (write)
                    {
                        checkScope(acquireWrite(array, stream.value()));
                    }
                    else
                    {
                        checkScope(acquireRead(array, stream.value()));
                    }
                    return !delay.completed();
                });
        }
    }

    TEST_CASE("synchronize() uses the allocation device and restores the calling thread device")
    {
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);
        auto& runtime = CudaRuntime::getInstance();
        DeviceGuard deviceGuard(device);
        Array array(std::vector<int32_t>{ 1 }, Dtype::Int32(), device);
        ScopedCudaStream stream(device);
        const auto otherDevice = Device::Cuda(static_cast<int32_t>(runtime.getDeviceCount()) - 1);
        if (otherDevice == device)
        {
            MESSAGE("A second CUDA device is needed to exercise restoration from a different device");
        }
        for (const bool write : { false, true })
        {
            const auto checkDevice = [&](auto access)
            {
                DeviceGuard callerDevice(otherDevice);
                int before = -1;
                runtime.getDevice(&before);
                access.synchronize();
                int after = -1;
                runtime.getDevice(&after);
                CHECK(before == otherDevice.ordinal());
                CHECK(after == before);
            };
            if (write)
            {
                checkDevice(acquireWrite(array, stream.value()));
            }
            else
            {
                checkDevice(acquireRead(array, stream.value()));
            }
        }
    }

    TEST_CASE("acquireRead()")
    {
        SUBCASE("Retains CPU storage until access is released")
        {
            bool released = false;
            auto data = std::shared_ptr<std::byte[]>(new std::byte[sizeof(int32_t)],
                                                     [&released](std::byte* pointer)
                                                     {
                                                         released = true;
                                                         delete[] pointer;
                                                     });
            const int32_t expected = 42;
            std::memcpy(data.get(), &expected, sizeof(expected));
            Array array = Array::fromBuffer(data, sizeof(expected), Shape({ 1 }), Dtype::Int32());
            ArrayReadAccess access = acquireRead(array);

            CHECK_UNARY(static_cast<bool>(access));
            CHECK_EQ(access.nbytes(), sizeof(expected));
            CHECK_EQ(*static_cast<const int32_t*>(access.data()), expected);

            data.reset();
            array = Array(0);
            CHECK_FALSE(released);
            access.release();
            CHECK_UNARY(released);
            CHECK_FALSE(static_cast<bool>(access));
            CHECK_NOTHROW(access.release());
        }

        SUBCASE("Validates CPU stream and CUDA write APIs")
        {
            Array array(std::vector<int32_t>{ 1, 2, 3 });
            CHECK_THROWS_AS(acquireRead(array, 1), std::invalid_argument);
            CHECK_THROWS_AS(recordCudaWrite(array), std::invalid_argument);
        }
    }

    // A read access held by the calling thread can never be released while that thread blocks
    // waiting for it, so the wait would never end. This is reachable from ordinary code: a retained
    // DLPack export holds read access for as long as its consumer keeps the tensor, and the next
    // write to the same allocation runs on the same thread.
    TEST_CASE("Array access rejects a wait the calling thread could never satisfy")
    {
        Array array = Array(std::vector<int32_t>{ 1, 2, 3, 4 });

        SUBCASE("A writer blocked by its own read access throws instead of waiting")
        {
            ArrayReadAccess read = acquireRead(array);
            CHECK_THROWS_AS(acquireWrite(array), std::runtime_error);
            // The rejected acquisition leaves the storage usable once the reader goes away.
            read.release();
            CHECK_NOTHROW(acquireWrite(array));
        }

        SUBCASE("A writer blocked by its own write access throws instead of waiting")
        {
            ArrayWriteAccess write = acquireWrite(array);
            CHECK_THROWS_AS(acquireWrite(array), std::runtime_error);
            CHECK_THROWS_AS(acquireRead(array), std::runtime_error);
        }

        SUBCASE("Views of one allocation share the check")
        {
            Array view = array.reshape(Shape({ 2, 2 }));
            ArrayReadAccess read = acquireRead(array);
            CHECK_THROWS_AS(acquireWrite(view), std::runtime_error);
        }

        SUBCASE("Concurrent readers on one thread still compose")
        {
            ArrayReadAccess first = acquireRead(array);
            CHECK_NOTHROW(acquireRead(array));
        }
    }

    TEST_CASE("A device-resident operation queues behind its producer without blocking the host")
    {
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);

        checkWithPendingCudaWork(
            [&](std::chrono::milliseconds duration)
            {
                ScopedCudaStream producer(device);
                const std::vector<int32_t> expected{ 5, 6, 7, 8 };
                Array input(expected, Dtype::Int32(), device);
                Array source = empty(Shape({ 4 }), Dtype::Int32(), device);

                ScopedCudaDelay delay(device, producer.get(), duration);
                {
                    auto read = acquireRead(input, producer.value());
                    auto write = acquireWrite(source, producer.value());
                    CudaRuntime::getInstance().copyAsync(write.data(), read.data(), read.nbytes(), producer.get());
                }

                Array produced = source.copy();
                const bool producerPending = !delay.completed();

                ScopedCudaStream consumer(device);
                std::vector<int32_t> observed(expected.size(), 0);
                {
                    ArrayReadAccess access = acquireRead(produced, consumer.value());
                    CudaRuntime::getInstance().copyAsync(
                        observed.data(), access.data(), observed.size() * sizeof(int32_t), consumer.get());
                }
                CHECK_UNARY(CudaRuntime::getInstance().synchronizeStream(consumer.get()));
                CHECK_EQ(observed, expected);
                return producerPending;
            });
    }

    TEST_CASE("tryAcquireWrite()")
    {
        Array array = Array(std::vector<int32_t>{ 1, 2, 3, 4 });

        SUBCASE("Succeeds on an idle allocation")
        {
            std::optional<ArrayWriteAccess> access = tryAcquireWrite(array);
            REQUIRE_UNARY(access.has_value());
            CHECK_EQ(access->nbytes(), 4 * sizeof(int32_t));
        }

        SUBCASE("Reports contention instead of blocking or throwing")
        {
            ArrayReadAccess read = acquireRead(array);
            CHECK_FALSE(tryAcquireWrite(array).has_value());
            read.release();
            CHECK_UNARY(tryAcquireWrite(array).has_value());
        }

        SUBCASE("Rejects a read-only array")
        {
            Array broadcast = array.reshape(Shape({ 1, 4 })).broadcastTo(Shape({ 2, 4 }));
            CHECK_THROWS_AS(tryAcquireWrite(broadcast), std::runtime_error);
        }
    }

    TEST_CASE("acquireWrite()")
    {
        using namespace std::chrono_literals;

        SUBCASE("Retains storage, exposes visible bytes, and releases idempotently")
        {
            bool released = false;
            auto data = std::shared_ptr<std::byte[]>(new std::byte[2 * sizeof(int32_t)],
                                                     [&released](std::byte* pointer)
                                                     {
                                                         released = true;
                                                         delete[] pointer;
                                                     });
            Array array = Array::fromBuffer(data, 2 * sizeof(int32_t), Shape({ 2 }), Dtype::Int32());
            ArrayWriteAccess access = acquireWrite(array);
            auto* values = static_cast<int32_t*>(access.data());
            values[0] = 17;
            values[1] = 23;

            CHECK_UNARY(static_cast<bool>(access));
            CHECK_EQ(access.nbytes(), 2 * sizeof(int32_t));
            data.reset();
            array = Array(0);
            CHECK_FALSE(released);
            access.release();
            CHECK_UNARY(released);
            CHECK_FALSE(static_cast<bool>(access));
            CHECK_NOTHROW(access.release());
        }

        SUBCASE("Serializes readers and writers across views of one allocation")
        {
            Array array(std::vector<int32_t>{ 1, 2, 3 });
            Array view = array.reshape(Shape({ 3, 1 }));
            ArrayReadAccess reader = acquireRead(view);
            std::promise<void> writerStarted;
            auto writerStartedFuture = writerStarted.get_future();
            auto writer = std::async(std::launch::async,
                                     [&]
                                     {
                                         writerStarted.set_value();
                                         ArrayWriteAccess access = acquireWrite(array);
                                         static_cast<int32_t*>(access.data())[0] = 9;
                                     });
            writerStartedFuture.wait();
            CHECK_EQ(writer.wait_for(20ms), std::future_status::timeout);
            reader.release();
            CHECK_EQ(writer.wait_for(1s), std::future_status::ready);
            writer.get();
            CHECK_EQ(array.get<std::vector<int32_t>>(), std::vector<int32_t>{ 9, 2, 3 });

            ArrayWriteAccess activeWriter = acquireWrite(view);
            std::promise<void> readerStarted;
            auto readerStartedFuture = readerStarted.get_future();
            auto blockedReader = std::async(std::launch::async,
                                            [&]
                                            {
                                                readerStarted.set_value();
                                                return acquireRead(array);
                                            });
            readerStartedFuture.wait();
            CHECK_EQ(blockedReader.wait_for(20ms), std::future_status::timeout);
            activeWriter.release();
            CHECK_EQ(blockedReader.wait_for(1s), std::future_status::ready);
            ArrayReadAccess finalReader = blockedReader.get();
            CHECK_UNARY(static_cast<bool>(finalReader));
        }

        SUBCASE("Rejects invalid CPU streams and read-only views")
        {
            Array array(std::vector<int32_t>{ 1, 2, 3 });
            CHECK_THROWS_AS(acquireWrite(array, 1), std::invalid_argument);
            Array readOnly = array.broadcastTo(Shape({ 2, 3 }));
            CHECK_THROWS_AS(acquireWrite(readOnly), std::runtime_error);
        }

        SUBCASE("Orders CUDA producers and consumers across streams")
        {
            const Device device = Device::Cuda();
            SKIP_IF_CUDA_UNAVAILABLE(device);
            ScopedCudaStream producer(device);
            ScopedCudaStream consumer(device);
            std::vector<uint8_t> expected(4096, uint8_t{ 0x5A });
            std::vector<uint8_t> observed(expected.size(), uint8_t{ 0 });
            Array array = empty(Shape({ static_cast<int64_t>(expected.size()) }), Dtype::UInt8(), device);

            {
                ArrayWriteAccess access = acquireWrite(array, producer.value());
                CudaRuntime::getInstance().copyAsync(access.data(), expected.data(), expected.size(), producer.get());
            }
            {
                ArrayReadAccess access = acquireRead(array, consumer.value());
                CudaRuntime::getInstance().copyAsync(observed.data(), access.data(), observed.size(), consumer.get());
            }
            CudaRuntime::getInstance().synchronizeStream(consumer.get());
            CHECK_EQ(observed, expected);

            std::atomic<bool> released{ false };
            std::vector<uint8_t> values(4096, uint8_t{ 1 });
            void* pointer = nullptr;
            {
                DeviceGuard deviceGuard(device);
                CudaRuntime::getInstance().allocate(&pointer, 4096);
            }
            {
                auto allocation =
                    std::shared_ptr<std::byte[]>(static_cast<std::byte*>(pointer),
                                                 [device, &released](std::byte* value) noexcept
                                                 {
                                                     try
                                                     {
                                                         DeviceGuard deviceGuard(device);
                                                         CudaRuntime::getInstance(false).deallocate(value, false);
                                                         released.store(true);
                                                     }
                                                     catch (...)
                                                     {
                                                     }
                                                 });
                Array array = Array::fromBuffer(std::move(allocation), 4096, Shape({ 4096 }), Dtype::UInt8(), device);
                ArrayWriteAccess access = acquireWrite(array, producer.value());
                CudaRuntime::getInstance().copyAsync(access.data(), values.data(), values.size(), producer.get());
            }
            CudaRuntime::getInstance().synchronizeStream(producer.get());
            for (size_t attempt = 0; attempt < 1000 && !released.load(); ++attempt)
            {
                std::this_thread::sleep_for(1ms);
            }
            CHECK_UNARY(released.load());
        }

        SUBCASE("Releases CUDA access from another host thread")
        {
            const Device device = Device::Cuda();
            SKIP_IF_CUDA_UNAVAILABLE(device);
            ScopedCudaStream stream(device);
            Array array(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            ArrayReadAccess access = acquireRead(array, stream.value());
            std::thread releaser([movedAccess = std::move(access)]() mutable { movedAccess.release(); });
            releaser.join();
            DeviceGuard deviceGuard(device);
            CHECK_UNARY(CudaRuntime::getInstance().synchronizeStream(stream.get()));
        }

        // CU_STREAM_PER_THREAD names a different physical stream on every calling thread, while a
        // scope may be released on a thread other than the one that acquired it. Completion would
        // then be recorded on the releasing thread's stream and the allocation could retire while
        // the acquiring thread's work is still pending, so admission refuses the handle outright.
        SUBCASE("Rejects CU_STREAM_PER_THREAD for scoped access but not for recordCudaWrite()")
        {
            const Device device = Device::Cuda();
            SKIP_IF_CUDA_UNAVAILABLE(device);
            const auto perThread = reinterpret_cast<std::uintptr_t>(CU_STREAM_PER_THREAD);
            Array array(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);

            CHECK_THROWS_AS(acquireRead(array, perThread), std::invalid_argument);
            CHECK_THROWS_AS(acquireWrite(array, perThread), std::invalid_argument);
            CHECK_THROWS_AS(tryAcquireWrite(array, perThread), std::invalid_argument);
            CHECK_NOTHROW(recordCudaWrite(array, perThread));

            // The rejected acquisitions must not have left an admission behind.
            ScopedCudaStream stream(device);
            CHECK_UNARY(static_cast<bool>(acquireWrite(array, stream.value())));
        }

        SUBCASE("Releases each allocation queued behind a pending read exactly once, from several threads")
        {
            using namespace std::chrono_literals;

            const Device device = Device::Cuda();
            SKIP_IF_CUDA_UNAVAILABLE(device);
            constexpr size_t kThreads = 8;
            constexpr size_t kIterations = 50;
            // Shared with every owner deleter, so a deleter that runs late never touches a destroyed frame.
            struct Counters
            {
                std::atomic<bool> openRequested{ false };
                std::atomic<bool> gateOpen{ false };
                std::atomic<size_t> released{ 0 };
                std::atomic<size_t> releasedBeforeGate{ 0 };
            };
            auto counters = std::make_shared<Counters>();
            ScopedCudaStream consumer(device);
            DeviceGuard deviceGuard(device);
            void* pointer = nullptr;
            CudaRuntime::getInstance().allocate(&pointer, sizeof(int32_t));
            // The test opens the gate once every drop is done. It also opens by itself after 5 s: a driver call that
            // synchronizes the device, such as another test's deferred free, can stall the drops until it opens.
            CudaRuntime::getInstance().launchHostFunction(
                consumer.get(),
                [](void* userData)
                {
                    std::unique_ptr<std::shared_ptr<Counters>> owned(static_cast<std::shared_ptr<Counters>*>(userData));
                    const auto limit = std::chrono::steady_clock::now() + 5s;
                    while (!(*owned)->openRequested.load() && std::chrono::steady_clock::now() < limit)
                    {
                        std::this_thread::sleep_for(1ms);
                    }
                    (*owned)->gateOpen.store(true);
                },
                new std::shared_ptr<Counters>(counters));

            std::vector<std::thread> threads;
            for (size_t thread = 0; thread < kThreads; ++thread)
            {
                threads.emplace_back(
                    [&]
                    {
                        DeviceGuard threadDeviceGuard(device);
                        for (size_t iteration = 0; iteration < kIterations; ++iteration)
                        {
                            // Each owner aliases the same allocation; only the counters observe its release.
                            auto owner = std::shared_ptr<std::byte[]>(static_cast<std::byte*>(pointer),
                                                                      [counters](std::byte*) noexcept
                                                                      {
                                                                          if (!counters->gateOpen.load())
                                                                          {
                                                                              ++counters->releasedBeforeGate;
                                                                          }
                                                                          ++counters->released;
                                                                      });
                            Array array = Array::fromBuffer(
                                std::move(owner), sizeof(int32_t), Shape({ 1 }), Dtype::Int32(), device);
                            acquireRead(array, consumer.value()).release();
                        }
                    });
            }
            for (std::thread& thread : threads)
            {
                thread.join();
            }
            // Read the count first: if the gate is still closed afterwards, no read had completed when it was read.
            const size_t releasedWhileHeld = counters->released.load();
            if (counters->gateOpen.load())
            {
                MESSAGE("The gate opened by itself before every drop was done; not checking that drops were queued");
            }
            else
            {
                // Every read is still held back, so every drop queued its release with the retirement worker.
                CHECK_EQ(releasedWhileHeld, 0);
            }
            counters->openRequested.store(true);
            CudaRuntime::getInstance().synchronizeStream(consumer.get());
            // No further array calls: only the retirement worker can release the queued owners now.
            const auto deadline = std::chrono::steady_clock::now() + 10s;
            while (counters->released.load() < kThreads * kIterations && std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(1ms);
            }
            CHECK_EQ(counters->released.load(), kThreads * kIterations);
            CHECK_EQ(counters->releasedBeforeGate.load(), 0);
            std::this_thread::sleep_for(20ms);
            CHECK_EQ(counters->released.load(), kThreads * kIterations);
            CudaRuntime::getInstance().deallocate(pointer);
        }

        SUBCASE("Runs release-batch callbacks on the retirement worker after the releases that scheduled them")
        {
            using namespace std::chrono_literals;

            const Device device = Device::Cuda();
            SKIP_IF_CUDA_UNAVAILABLE(device);
            CHECK_FALSE(details::deferUntilReleaseBatchEnds([](void*) {}, nullptr));

            constexpr size_t kOwners = 20;
            // Shared with every owner deleter and callback, so one that runs late never touches a destroyed frame.
            struct Batch
            {
                std::mutex mutex;
                std::vector<std::thread::id> releaseThreads;
                std::vector<std::thread::id> callbackThreads;
                size_t waiting = 0; // releases since the last callback
                size_t releasedAtLastCallback = 0;
                size_t scheduled = 0;
                size_t refused = 0;
                std::atomic<bool> openRequested{ false };
                std::atomic<bool> gateOpen{ false };
            };
            auto batch = std::make_shared<Batch>();
            const auto flush = [](void* context)
            {
                auto* state = static_cast<Batch*>(context);
                std::lock_guard<std::mutex> lock(state->mutex);
                state->callbackThreads.push_back(std::this_thread::get_id());
                state->releasedAtLastCallback = state->releaseThreads.size();
                state->waiting = 0;
            };
            ScopedCudaStream consumer(device);
            DeviceGuard deviceGuard(device);
            void* pointer = nullptr;
            CudaRuntime::getInstance().allocate(&pointer, sizeof(int32_t));
            // Opened by the test once every owner is dropped, or by itself after 5 s (see the subcase above).
            CudaRuntime::getInstance().launchHostFunction(
                consumer.get(),
                [](void* userData)
                {
                    std::unique_ptr<std::shared_ptr<Batch>> owned(static_cast<std::shared_ptr<Batch>*>(userData));
                    const auto limit = std::chrono::steady_clock::now() + 5s;
                    while (!(*owned)->openRequested.load() && std::chrono::steady_clock::now() < limit)
                    {
                        std::this_thread::sleep_for(1ms);
                    }
                    (*owned)->gateOpen.store(true);
                },
                new std::shared_ptr<Batch>(batch));
            for (size_t index = 0; index < kOwners; ++index)
            {
                // Each owner aliases the same allocation; the first release since a callback schedules the next one.
                auto owner =
                    std::shared_ptr<std::byte[]>(static_cast<std::byte*>(pointer),
                                                 [batch, flush](std::byte*) noexcept
                                                 {
                                                     std::lock_guard<std::mutex> lock(batch->mutex);
                                                     batch->releaseThreads.push_back(std::this_thread::get_id());
                                                     if (batch->waiting++ == 0)
                                                     {
                                                         if (details::deferUntilReleaseBatchEnds(flush, batch.get()))
                                                         {
                                                             ++batch->scheduled;
                                                         }
                                                         else
                                                         {
                                                             ++batch->refused;
                                                         }
                                                     }
                                                 });
                Array array = Array::fromBuffer(std::move(owner), sizeof(int32_t), Shape({ 1 }), Dtype::Int32(), device);
                acquireRead(array, consumer.value()).release();
            }
            const bool openedEarly = batch->gateOpen.load();
            batch->openRequested.store(true);
            CudaRuntime::getInstance().synchronizeStream(consumer.get());
            const auto deadline = std::chrono::steady_clock::now() + 10s;
            while (std::chrono::steady_clock::now() < deadline)
            {
                {
                    std::lock_guard<std::mutex> lock(batch->mutex);
                    if (batch->releasedAtLastCallback == kOwners)
                    {
                        break;
                    }
                }
                std::this_thread::sleep_for(1ms);
            }
            std::lock_guard<std::mutex> lock(batch->mutex);
            REQUIRE_EQ(batch->releaseThreads.size(), kOwners);
            if (openedEarly)
            {
                // Without a return: doctest never discovers a subcase after one.
                MESSAGE("The gate opened by itself before every owner was dropped; not checking the batch");
            }
            else
            {
                CHECK_EQ(batch->refused, 0);
                CHECK_EQ(batch->releasedAtLastCallback, kOwners);
                // One callback per scheduling release, never before the releases that scheduled it: reads that complete
                // together are released in one batch, so far fewer callbacks than releases.
                CHECK_EQ(batch->callbackThreads.size(), batch->scheduled);
                CHECK_LT(batch->scheduled, kOwners / 2);
                const std::thread::id worker = batch->releaseThreads.front();
                CHECK_NE(worker, std::this_thread::get_id());
                for (const std::thread::id& thread : batch->releaseThreads)
                {
                    CHECK_EQ(thread, worker);
                }
                for (const std::thread::id& thread : batch->callbackThreads)
                {
                    CHECK_EQ(thread, worker);
                }
            }
            CudaRuntime::getInstance().deallocate(pointer);
        }

        SUBCASE("Retains an allocation while a CUDA consumer is pending")
        {
            using namespace std::chrono_literals;

            const Device device = Device::Cuda();
            SKIP_IF_CUDA_UNAVAILABLE(device);
            checkWithPendingCudaWork(
                [&](std::chrono::milliseconds duration)
                {
                    ScopedCudaStream consumer(device);
                    enum class ReleaseState
                    {
                        eLive,
                        eReleasing,
                        eReleased
                    };
                    auto state = std::make_shared<std::atomic<ReleaseState>>(ReleaseState::eLive);
                    DeviceGuard deviceGuard(device);
                    void* pointer = nullptr;
                    CudaRuntime::getInstance().allocate(&pointer, sizeof(int32_t));
                    auto allocation = std::shared_ptr<std::byte[]>(
                        static_cast<std::byte*>(pointer),
                        [device, state](std::byte* value) noexcept
                        {
                            state->store(ReleaseState::eReleasing);
                            try
                            {
                                DeviceGuard guard(device);
                                if (CudaRuntime::getInstance(false).deallocate(value, false))
                                {
                                    state->store(ReleaseState::eReleased);
                                }
                            }
                            catch (...)
                            {
                            }
                        });
                    ScopedCudaDelay delay(device, consumer.get(), duration);
                    {
                        Array array = Array::fromBuffer(
                            std::move(allocation), sizeof(int32_t), Shape({ 1 }), Dtype::Int32(), device);
                        ArrayReadAccess access = acquireRead(array, consumer.value());
                        // Releasing the read records its completion after the delayed work on this stream.
                    }
                    std::this_thread::sleep_for(10ms);
                    const auto stateDuringDelay = state->load();
                    const bool consumerPending = !delay.completed();
                    if (consumerPending)
                    {
                        CHECK(stateDuringDelay == ReleaseState::eLive);
                    }
                    CudaRuntime::getInstance().synchronizeStream(consumer.get());
                    for (size_t attempt = 0; attempt < 1000 && state->load() != ReleaseState::eReleased; ++attempt)
                    {
                        std::this_thread::sleep_for(1ms);
                    }
                    CHECK(state->load() == ReleaseState::eReleased);
                    return consumerPending;
                });
        }

        // Last: its skip returns from the test case, and doctest never discovers a subcase after a return.
        SUBCASE("Rejects a CUDA stream from another device")
        {
            if (CudaRuntime::getInstance(false).getDeviceCount() < 2)
            {
                MESSAGE("Skipping: two CUDA devices are required");
                return;
            }
            const Device arrayDevice = Device::Cuda(0);
            const Device streamDevice = Device::Cuda(1);
            ScopedCudaStream wrongStream(streamDevice);
            Array array(std::vector<int32_t>{ 1 }, Dtype::Int32(), arrayDevice);
            CHECK_THROWS_AS(acquireRead(array, wrongStream.value()), std::invalid_argument);
            CHECK_THROWS_AS(acquireWrite(array, wrongStream.value()), std::invalid_argument);
        }
    }
}
