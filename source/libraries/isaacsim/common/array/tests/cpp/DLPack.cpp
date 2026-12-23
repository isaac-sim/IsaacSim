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

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cuda.h>
#include <exception>
#include <future>
#include <memory>
#include <stdexcept>
// doctest prints std::thread::id values with operator<<.
#include <ostream> // IWYU pragma: keep
#include <thread>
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

namespace
{

struct DtypeMapping
{
    Dtype dtype;
    DLDataTypeCode code;
    uint8_t bits;
};

struct DeferredTensor
{
    explicit DeferredTensor(const Device& device,
                            std::shared_ptr<std::atomic<bool>> released,
                            bool empty = false,
                            std::shared_ptr<std::promise<std::thread::id>> releasedOn = {})
        : values(empty ? std::vector<int32_t>{} : std::vector<int32_t>{ 7, 11 }, Dtype::Int32(), device),
          released(std::move(released)),
          releasedOn(std::move(releasedOn))
    {
        tensor.version = { DLPACK_MAJOR_VERSION, DLPACK_MINOR_VERSION };
        tensor.manager_ctx = this;
        tensor.dl_tensor = toDLPackBorrowed(values);
        if (empty)
        {
            tensor.dl_tensor.data = nullptr;
        }
        tensor.deleter = [](DLManagedTensorVersioned* tensor)
        {
            auto* owner = static_cast<DeferredTensor*>(tensor->manager_ctx);
            if (owner->releasedOn)
            {
                owner->releasedOn->set_value(std::this_thread::get_id());
            }
            if (owner->releaseGate.valid())
            {
                owner->releaseGate.wait();
            }
            owner->released->store(true);
            delete owner;
        };
    }

    Array values;
    std::shared_ptr<std::atomic<bool>> released;
    std::shared_ptr<std::promise<std::thread::id>> releasedOn;
    std::shared_future<void> releaseGate;
    DLManagedTensorVersioned tensor{};
};

void CUDA_CB waitForConsumer(void* userData)
{
    std::unique_ptr<std::shared_future<void>> ready(static_cast<std::shared_future<void>*>(userData));
    ready->wait();
}

} // namespace

TEST_SUITE("DLPack")
{
    TEST_CASE("fromDLPackDtype maps each supported element type, ignores lanes, and refuses the rest")
    {
        CHECK(fromDLPackDtype({ kDLBool, 8, 1 }) == Dtype::Bool());
        CHECK(fromDLPackDtype({ kDLInt, 8, 1 }) == Dtype::Int8());
        CHECK(fromDLPackDtype({ kDLInt, 64, 1 }) == Dtype::Int64());
        CHECK(fromDLPackDtype({ kDLUInt, 16, 1 }) == Dtype::UInt16());
        CHECK(fromDLPackDtype({ kDLFloat, 16, 1 }) == Dtype::Float16());
        CHECK(fromDLPackDtype({ kDLFloat, 64, 1 }) == Dtype::Float64());
        // A vectorized type maps to the type of one lane.
        CHECK(fromDLPackDtype({ kDLFloat, 32, 3 }) == Dtype::Float32());
        CHECK_FALSE(fromDLPackDtype({ kDLBool, 1, 1 }));
        CHECK_FALSE(fromDLPackDtype({ kDLFloat, 8, 1 }));
        CHECK_FALSE(fromDLPackDtype({ kDLBfloat, 16, 1 }));
        CHECK_FALSE(fromDLPackDtype({ kDLComplex, 64, 1 }));
        CHECK(toString(DLDataType{ kDLBfloat, 16, 1 }) == "code=4 bits=16 lanes=1");
    }

    TEST_CASE("Deferred import gates pixel access while metadata and views remain available")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto* provider = new DeferredTensor(device, released);
        std::promise<void> ready;
        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
        Array view = imported.reshape(Shape({ 1, 2 }));
        CHECK_EQ(view.shape(), Shape({ 1, 2 }));
        CHECK_EQ(std::as_const(view).data(), std::as_const(provider->values).data());
        CHECK_FALSE(tryAcquireWrite(view).has_value());
        std::promise<void> readerStarted;
        auto read = std::async(std::launch::async,
                               [&]
                               {
                                   readerStarted.set_value();
                                   return view.flatten().get<std::vector<int32_t>>();
                               });
        readerStarted.get_future().wait();
        CHECK_EQ(read.wait_for(std::chrono::milliseconds(20)), std::future_status::timeout);
        CHECK_FALSE(released->load());
        // The host signal must follow GPU production, even though import itself never queues a GPU wait.
        CHECK_EQ(provider->values.get<std::vector<int32_t>>(), std::vector<int32_t>{ 7, 11 });
        ready.set_value();
        CHECK_EQ(read.get(), std::vector<int32_t>{ 7, 11 });
        CHECK(tryAcquireWrite(view).has_value());
    }

    TEST_CASE("Deferred owned DLPack export waits for producer completion")
    {
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto* provider = new DeferredTensor(Device::Cpu(), released);
        provider->tensor.flags = DLPACK_FLAG_BITMASK_READ_ONLY;
        std::promise<void> ready;
        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
        auto exported = std::async(std::launch::async, [&] { return toDLPackVersioned(imported); });
        CHECK_EQ(exported.wait_for(std::chrono::milliseconds(20)), std::future_status::timeout);
        CHECK_FALSE(imported.isWriteable());
        ready.set_value();
        auto* tensor = exported.get();
        CHECK((tensor->flags & DLPACK_FLAG_BITMASK_READ_ONLY) != 0);
        CHECK_EQ(*static_cast<const int32_t*>(tensor->dl_tensor.data), 7);
        tensor->deleter(tensor);
    }

    TEST_CASE("Deferred imports block managed writes until producer completion")
    {
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto* provider = new DeferredTensor(Device::Cpu(), released);
        std::promise<void> ready;
        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
        auto write = std::async(std::launch::async,
                                [&]
                                {
                                    auto access = acquireWrite(imported);
                                    *static_cast<int32_t*>(access.data()) = 42;
                                });
        CHECK_EQ(write.wait_for(std::chrono::milliseconds(20)), std::future_status::timeout);
        ready.set_value();
        write.get();
        CHECK_EQ(imported.get<std::vector<int32_t>>(), std::vector<int32_t>{ 42, 11 });
    }

    TEST_CASE("Dropping a completed deferred import releases its owner on the dropping thread")
    {
        const bool empty = GENERATE(false, true);
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto releasedOn = std::make_shared<std::promise<std::thread::id>>();
        auto releasedThread = releasedOn->get_future();
        auto* provider = new DeferredTensor(Device::Cpu(), released, empty, releasedOn);
        std::promise<void> ready;
        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
        ready.set_value();

        imported = Array(std::vector<uint8_t>{});

        CHECK(released->load());
        REQUIRE_EQ(releasedThread.wait_for(std::chrono::seconds(0)), std::future_status::ready);
        CHECK_EQ(releasedThread.get(), std::this_thread::get_id());
    }

    TEST_CASE("Completed CUDA imports release on the dropping thread while retirement is occupied")
    {
        const bool consumed = GENERATE(false, true);
        INFO("completed consumer: " << consumed);
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // Occupy the retirement worker with an unrelated provider. The promise also unblocks the
        // deleter if an assertion unwinds this scope, so a regression cannot strand the worker.
        std::promise<void> allowCleanup;
        auto entered = std::make_shared<std::promise<std::thread::id>>();
        auto enteredThread = entered->get_future();
        auto* blocked = new DeferredTensor(Device::Cpu(), std::make_shared<std::atomic<bool>>(false), false, entered);
        blocked->releaseGate = allowCleanup.get_future().share();
        std::promise<void> ready;
        Array pending = fromDLPackVersionedDeferred(&blocked->tensor, ready.get_future().share());
        pending = Array(std::vector<uint8_t>{});
        ready.set_value();
        REQUIRE_EQ(enteredThread.wait_for(std::chrono::seconds(2)), std::future_status::ready);
        CHECK_NE(enteredThread.get(), std::this_thread::get_id());

        auto released = std::make_shared<std::atomic<bool>>(false);
        auto releasedOn = std::make_shared<std::promise<std::thread::id>>();
        auto releasedThread = releasedOn->get_future();
        auto* provider = new DeferredTensor(device, released, false, releasedOn);
        Array imported = fromDLPackVersioned(&provider->tensor, 0);
        {
            DeviceGuard guard(device);
            CudaRuntime::getInstance().synchronizeStream(nullptr);
        }
        if (consumed)
        {
            DeviceGuard guard(device);
            auto& cuda = CudaRuntime::getInstance();
            isaacsim::common::cuda::Stream stream = nullptr;
            cuda.createStream(&stream, CU_STREAM_NON_BLOCKING);
            const std::shared_ptr<void> streamOwner(
                stream, [](void* value) { CudaRuntime::getInstance(false).destroyStream(value, false); });
            // Declared after streamOwner so unwinding opens the gate before destroying the stream.
            std::promise<void> allowConsumer;
            auto consumerReady = std::make_unique<std::shared_future<void>>(allowConsumer.get_future().share());
            auto read = acquireRead(imported, reinterpret_cast<std::uintptr_t>(stream));
            cuda.launchHostFunction(stream, waitForConsumer, consumerReady.get());
            consumerReady.release();
            // The event recorded by release() cannot finish until the callback is allowed through.
            read.release();
            CHECK_FALSE(released->load());
            allowConsumer.set_value();
            cuda.synchronizeStream(stream);
        }

        imported = Array(std::vector<uint8_t>{});

        CHECK(released->load());
        REQUIRE_EQ(releasedThread.wait_for(std::chrono::seconds(0)), std::future_status::ready);
        CHECK_EQ(releasedThread.get(), std::this_thread::get_id());
        allowCleanup.set_value();
    }

    TEST_CASE("Dropping an unread deferred import retains its owner without blocking")
    {
        const bool empty = GENERATE(false, true);
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto* provider = new DeferredTensor(Device::Cpu(), released, empty);
        std::promise<void> ready;
        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
        auto dropped = std::async(
            std::launch::async, [value = std::move(imported)]() mutable { value = Array(std::vector<uint8_t>{}); });
        const auto droppedStatus = dropped.wait_for(std::chrono::milliseconds(500));
        CHECK_EQ(droppedStatus, std::future_status::ready);
        CHECK_FALSE(released->load());
        ready.set_value();
        dropped.get();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!released->load() && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::yield();
        }
        CHECK(released->load());
    }

    TEST_CASE("Release-batch callbacks run while deferred imports keep completing")
    {
        using namespace std::chrono_literals;

        // Each release schedules a callback for the end of its retirement batch, as the Python caster does.
        struct Counters
        {
            std::atomic<size_t> imported{ 0 };
            std::atomic<size_t> released{ 0 };
            std::atomic<size_t> callbacks{ 0 };
            // Only the worker touches these: releases between two batch ends, at most.
            size_t releasedAtLastCallback = 0;
            size_t largestBatch = 0;
        };
        struct StreamedTensor
        {
            explicit StreamedTensor(std::shared_ptr<Counters> selectedCounters)
                : values(std::vector<int32_t>{ 7 }, Dtype::Int32(), Device::Cpu()), counters(std::move(selectedCounters))
            {
                tensor.version = { DLPACK_MAJOR_VERSION, DLPACK_MINOR_VERSION };
                tensor.manager_ctx = this;
                tensor.dl_tensor = toDLPackBorrowed(values);
                tensor.deleter = [](DLManagedTensorVersioned* released)
                {
                    auto* owner = static_cast<StreamedTensor*>(released->manager_ctx);
                    ++owner->counters->released;
                    // A release takes a while, as dropping a Python object does, so new imports arrive meanwhile.
                    std::this_thread::sleep_for(std::chrono::microseconds(50));
                    // The callback keeps the counters alive until it runs.
                    auto* kept = new std::shared_ptr<Counters>(owner->counters);
                    if (!details::deferUntilReleaseBatchEnds(
                            [](void* context)
                            {
                                std::unique_ptr<std::shared_ptr<Counters>> counters(
                                    static_cast<std::shared_ptr<Counters>*>(context));
                                Counters& state = **counters;
                                const size_t released = state.released.load();
                                state.largestBatch =
                                    std::max(state.largestBatch, released - state.releasedAtLastCallback);
                                state.releasedAtLastCallback = released;
                                ++state.callbacks;
                            },
                            kept))
                    {
                        delete kept;
                    }
                    delete owner;
                };
            }

            Array values;
            std::shared_ptr<Counters> counters;
            DLManagedTensorVersioned tensor{};
        };

        auto counters = std::make_shared<Counters>();
        constexpr size_t kProducers = 4;
        std::atomic<size_t> producing{ kProducers };
        // Imports that become ready right after they are dropped, from several threads, for a while: faster than the
        // worker releases them, so its queue never empties.
        std::vector<std::thread> producers;
        for (size_t index = 0; index < kProducers; ++index)
        {
            producers.emplace_back(
                [&]
                {
                    const auto end = std::chrono::steady_clock::now() + 200ms;
                    while (std::chrono::steady_clock::now() < end)
                    {
                        // About twice the rate the worker releases at, with four producers.
                        std::this_thread::sleep_for(std::chrono::microseconds(100));
                        ++counters->imported;
                        auto* provider = new StreamedTensor(counters);
                        std::promise<void> ready;
                        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
                        imported = Array(std::vector<uint8_t>{});
                        ready.set_value();
                    }
                    --producing;
                });
        }
        // The callbacks of finished batches run while the producer keeps the worker busy.
        size_t callbacksWhileProducing = 0;
        while (producing.load() > 0)
        {
            callbacksWhileProducing = counters->callbacks.load();
            std::this_thread::sleep_for(1ms);
        }
        for (std::thread& producer : producers)
        {
            producer.join();
        }
        CHECK_GT(callbacksWhileProducing, 0);
        // Let the worker finish, so later tests do not wait behind these releases.
        const auto deadline = std::chrono::steady_clock::now() + 30s;
        while (counters->released.load() < counters->imported.load() && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(1ms);
        }
        CHECK_EQ(counters->released.load(), counters->imported.load());
        // The worker ends a batch after at most 64 releases even while its queue keeps growing.
        CHECK_LE(counters->largestBatch, 64);
    }

    TEST_CASE("A deferred import whose producer fails after the drop is quarantined, not released")
    {
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto* provider = new DeferredTensor(Device::Cpu(), released);
        std::promise<void> ready;
        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
        // Dropped while readiness is pending, so the retirement worker owns the release.
        imported = Array(std::vector<uint8_t>{});
        CHECK_FALSE(released->load());
        ready.set_exception(std::make_exception_ptr(std::runtime_error("producer failed")));

        // A later deferred import that succeeds. The worker checks queued jobs in order, so once it releases this
        // one it has also processed the failed one.
        auto laterReleased = std::make_shared<std::atomic<bool>>(false);
        auto* laterProvider = new DeferredTensor(Device::Cpu(), laterReleased);
        std::promise<void> laterReady;
        Array later = fromDLPackVersionedDeferred(&laterProvider->tensor, laterReady.get_future().share());
        later = Array(std::vector<uint8_t>{});
        laterReady.set_value();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (!laterReleased->load() && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        REQUIRE(laterReleased->load());
        // The failed producer did not certify safe reclamation, so the worker quarantined it instead of releasing.
        CHECK_FALSE(released->load());
    }

    TEST_CASE("Exceptional deferred readiness fails accesses and quarantines ownership")
    {
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto* provider = new DeferredTensor(Device::Cpu(), released);
        std::promise<void> ready;
        Array imported = fromDLPackVersionedDeferred(&provider->tensor, ready.get_future().share());
        ready.set_exception(std::make_exception_ptr(std::runtime_error("producer failed")));
        CHECK_THROWS_WITH(acquireRead(imported), "producer failed");
        CHECK_THROWS_WITH(acquireWrite(imported), "producer failed");
        CHECK_THROWS_WITH(tryAcquireWrite(imported), "producer failed");
        CHECK_THROWS_WITH(toDLPackVersioned(imported), "producer failed");
        imported = Array(std::vector<uint8_t>{});
        // The failed producer did not certify safe reclamation. Quarantine intentionally retains it.
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        CHECK_FALSE(released->load());
    }

    TEST_CASE("Deferred import rejects invalid futures without consuming the tensor")
    {
        auto released = std::make_shared<std::atomic<bool>>(false);
        auto* provider = new DeferredTensor(Device::Cpu(), released);
        CHECK_THROWS_AS(fromDLPackVersionedDeferred(&provider->tensor, {}), std::invalid_argument);
        auto deferred = std::async(std::launch::deferred, [] {}).share();
        CHECK_THROWS_AS(fromDLPackVersionedDeferred(&provider->tensor, deferred), std::invalid_argument);
        CHECK_FALSE(released->load());
        provider->tensor.deleter(&provider->tensor);
        CHECK(released->load());
    }

    TEST_CASE("Dtype conversion round-trips every Array dtype")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        const std::array<DtypeMapping, 12> mappings{
            DtypeMapping{ Dtype::Bool(), kDLBool, 8 },      DtypeMapping{ Dtype::Int8(), kDLInt, 8 },
            DtypeMapping{ Dtype::Int16(), kDLInt, 16 },     DtypeMapping{ Dtype::Int32(), kDLInt, 32 },
            DtypeMapping{ Dtype::Int64(), kDLInt, 64 },     DtypeMapping{ Dtype::UInt8(), kDLUInt, 8 },
            DtypeMapping{ Dtype::UInt16(), kDLUInt, 16 },   DtypeMapping{ Dtype::UInt32(), kDLUInt, 32 },
            DtypeMapping{ Dtype::UInt64(), kDLUInt, 64 },   DtypeMapping{ Dtype::Float32(), kDLFloat, 32 },
            DtypeMapping{ Dtype::Float64(), kDLFloat, 64 }, DtypeMapping{ Dtype::Float16(), kDLFloat, 16 },
        };

        for (const DtypeMapping& mapping : mappings)
        {
            Array array(std::vector<int32_t>{ 0, 1 }, mapping.dtype, device);
            const DLTensor tensor = toDLPackBorrowed(array);

            CHECK_EQ(tensor.dtype.code, static_cast<uint8_t>(mapping.code));
            CHECK_EQ(tensor.dtype.bits, mapping.bits);
            CHECK_EQ(tensor.dtype.lanes, 1);

            Array result = fromDLPackBorrowed(tensor);
            CHECK_EQ(result.dtype(), mapping.dtype);
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<int32_t>>(), std::vector<int32_t>{ 0, 1 });
        }
    }

    TEST_CASE("toDLPackBorrowed() exports borrowed metadata and data")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array array = Array(std::vector<float>{ 1.f, 2.f, 3.f, 4.f }, Dtype::Float32(), device).reshape(Shape({ 2, 2 }));
        DLTensor tensor = toDLPackBorrowed(array);

        CHECK_EQ(tensor.data, array.data());
        CHECK_EQ(tensor.device.device_type, device.isCpu() ? kDLCPU : kDLCUDA);
        CHECK_EQ(tensor.device.device_id, device.isCpu() ? 0 : device.ordinal());
        CHECK_EQ(tensor.ndim, 2);
        REQUIRE_NE(tensor.shape, nullptr);
        CHECK_EQ(tensor.shape[0], 2);
        CHECK_EQ(tensor.shape[1], 2);
        CHECK_EQ(tensor.strides, nullptr);
        CHECK_EQ(tensor.byte_offset, 0);

        Array view = fromDLPackBorrowed(tensor);
        view.set(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 30.f, 4.f } });
        CHECK_EQ(array.get<std::vector<std::vector<float>>>(),
                 (std::vector<std::vector<float>>{ { 1.f, 2.f }, { 30.f, 4.f } }));
    }

    TEST_CASE("fromDLPackBorrowed() imports a view with a byte offset")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array source(std::vector<int32_t>{ 10, 20, 30, 40 }, Dtype::Int32(), device);
        std::vector<int64_t> shape{ 3 };
        DLTensor tensor = toDLPackBorrowed(source);
        tensor.shape = shape.data();
        tensor.byte_offset = sizeof(int32_t);

        Array array = fromDLPackBorrowed(tensor);
        CHECK_EQ(array.shape(), Shape({ 3 }));
        CHECK_EQ(array.dtype(), Dtype::Int32());
        CHECK_EQ(array.device(), device);
        CHECK_EQ(array.get<std::vector<int32_t>>(), std::vector<int32_t>{ 20, 30, 40 });

        array.set(std::vector<int32_t>{ 2, 3, 4 });
        CHECK_EQ(source.get<std::vector<int32_t>>(), std::vector<int32_t>{ 10, 2, 3, 4 });
    }

    TEST_CASE("Managed exports round-trip an Array view offset")
    {
        Array source = Array(std::vector<std::vector<int32_t>>{ { 1, 2 }, { 3, 4 } });
        Array row = source.at(1);
        DLManagedTensorVersioned* managed = toDLPackVersioned(row);

        // The export resolves the view offset into `data`, so the re-imported Array addresses the
        // same elements from its own offset 0 rather than inheriting the exporter's offset.
        CHECK_EQ(managed->dl_tensor.data, row.data());
        // A versioned export is read-only, so the import is too: read it through the const overload.
        Array imported = fromDLPackVersioned(managed);
        CHECK_EQ(std::as_const(imported).data(), std::as_const(row).data());
        CHECK_EQ(imported.get<std::vector<int32_t>>(), std::vector<int32_t>{ 3, 4 });
    }

    // DLPack permits a non-zero byte_offset, but most consumers (warp, NumPy, PyTorch) ignore the
    // field and read straight from `data`. Exporting an offset view as base pointer + byte_offset
    // therefore hands those consumers the wrong element, so every export resolves the offset itself.
    TEST_CASE("Exports address element 0 directly rather than through byte_offset")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array source = Array(std::vector<int32_t>{ 1, 2, 3, 4, 5, 6 }, Dtype::Int32(), device).reshape(Shape({ 3, 2 }));
        Array row = source.at(2);
        REQUIRE_NE(row.offset(), 0);

        SUBCASE("toDLPackBorrowed()")
        {
            const DLTensor tensor = toDLPackBorrowed(row);
            CHECK_EQ(tensor.data, row.data());
            CHECK_EQ(tensor.byte_offset, 0);
        }

        SUBCASE("toDLPackManaged()")
        {
            DLManagedTensor* managed = toDLPackManaged(row);
            CHECK_EQ(managed->dl_tensor.data, row.data());
            CHECK_EQ(managed->dl_tensor.byte_offset, 0);
            managed->deleter(managed);
        }

        SUBCASE("toDLPackVersioned()")
        {
            DLManagedTensorVersioned* managed = toDLPackVersioned(row);
            CHECK_EQ(managed->dl_tensor.data, row.data());
            CHECK_EQ(managed->dl_tensor.byte_offset, 0);
            managed->deleter(managed);
        }
    }

    TEST_CASE("Strided tensors round-trip without copying")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array source = Array(std::vector<int32_t>{ 1, 2, 3, 4, 5, 6 }, Dtype::Int32(), device).reshape(Shape({ 2, 3 }));
        Array transposed = transpose(source);
        DLTensor tensor = toDLPackBorrowed(transposed);

        REQUIRE_NE(tensor.strides, nullptr);
        CHECK_EQ(tensor.strides[0], 1);
        CHECK_EQ(tensor.strides[1], 3);

        Array result = fromDLPackBorrowed(tensor);
        CHECK_EQ(result.data(), transposed.data());
        CHECK_EQ(result.strides(), std::vector<int64_t>{ 1, 3 });
        CHECK_EQ(result.get<std::vector<std::vector<int32_t>>>(),
                 std::vector<std::vector<int32_t>>{ { 1, 4 }, { 2, 5 }, { 3, 6 } });
    }

    TEST_CASE("Managed tensors retain data and metadata")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        DLManagedTensor* managed = nullptr;
        {
            Array source =
                Array(std::vector<int32_t>{ 1, 2, 3, 4, 5, 6 }, Dtype::Int32(), device).reshape(Shape({ 2, 3 }));
            managed = toDLPackManaged(transpose(source));
        }

        REQUIRE_NE(managed, nullptr);
        REQUIRE_NE(managed->deleter, nullptr);
        REQUIRE_NE(managed->dl_tensor.shape, nullptr);
        REQUIRE_NE(managed->dl_tensor.strides, nullptr);
        CHECK_EQ(managed->dl_tensor.shape[0], 3);
        CHECK_EQ(managed->dl_tensor.shape[1], 2);
        CHECK_EQ(managed->dl_tensor.strides[0], 1);
        CHECK_EQ(managed->dl_tensor.strides[1], 3);

        Array imported = fromDLPackManaged(managed);
        CHECK_EQ(imported.get<std::vector<std::vector<int32_t>>>(),
                 std::vector<std::vector<int32_t>>{ { 1, 4 }, { 2, 5 }, { 3, 6 } });
    }

    TEST_CASE("Versioned managed tensors propagate read-only state")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        DLManagedTensorVersioned* managed = nullptr;
        {
            Array source =
                Array(std::vector<int32_t>{ 1, 2, 3, 4, 5, 6 }, Dtype::Int32(), device).reshape(Shape({ 2, 3 }));
            managed = toDLPackVersioned(transpose(source));
        }

        REQUIRE_NE(managed, nullptr);
        CHECK_EQ(managed->version.major, DLPACK_MAJOR_VERSION);
        CHECK_EQ(managed->version.minor, DLPACK_MINOR_VERSION);
        CHECK_NE(managed->flags & DLPACK_FLAG_BITMASK_READ_ONLY, 0);
        REQUIRE_NE(managed->dl_tensor.shape, nullptr);
        REQUIRE_NE(managed->dl_tensor.strides, nullptr);
        CHECK_EQ(managed->dl_tensor.shape[0], 3);
        CHECK_EQ(managed->dl_tensor.strides[1], 3);

        Array imported = fromDLPackVersioned(managed);
        CHECK_FALSE(imported.isWriteable());
        CHECK_THROWS_AS(imported.data(), std::runtime_error);
        CHECK_EQ(imported.get<std::vector<std::vector<int32_t>>>(),
                 std::vector<std::vector<int32_t>>{ { 1, 4 }, { 2, 5 }, { 3, 6 } });
    }

    TEST_CASE("Managed tensor validation")
    {
        // Distinct names, so a bare nullptr needs no cast to pick an overload.
        CHECK_THROWS_AS(fromDLPackManaged(nullptr), std::invalid_argument);
        CHECK_THROWS_AS(fromDLPackVersioned(nullptr), std::invalid_argument);

        Array source(std::vector<float>{ 1.f });
        DLManagedTensor* managed = toDLPackManaged(source);
        CHECK_THROWS_AS(fromDLPackManaged(managed, 1), std::invalid_argument);
        // The failed import consumed the managed tensor and called its deleter.
    }

    // The scenario behind a reusable staging buffer: a provider publishes its buffer, the consumer
    // keeps the tensor, and the provider comes back on the same thread to refill it. Blocking there
    // could never succeed, because only this thread can drop the consumer's reference.
    TEST_CASE("A retained export does not let the publishing thread block on its own buffer")
    {
        Array source(std::vector<int32_t>{ 1, 2, 3 });
        DLManagedTensorVersioned* managed = toDLPackVersioned(source);

        CHECK_FALSE(tryAcquireWrite(source).has_value());
        CHECK_THROWS_AS(acquireWrite(source), std::runtime_error);

        managed->deleter(managed);
        CHECK_UNARY(tryAcquireWrite(source).has_value());
    }

    TEST_CASE("Managed export retains read admission until the consumer releases it")
    {
        using namespace std::chrono_literals;

        Array source(std::vector<int32_t>{ 1, 2, 3 });
        DLManagedTensor* managed = toDLPackManaged(source);
        std::promise<void> writerStarted;
        auto writerStartedFuture = writerStarted.get_future();
        auto writer = std::async(std::launch::async,
                                 [&]
                                 {
                                     writerStarted.set_value();
                                     ArrayWriteAccess access = acquireWrite(source);
                                     static_cast<int32_t*>(access.data())[0] = 7;
                                 });
        writerStartedFuture.wait();
        CHECK_EQ(writer.wait_for(20ms), std::future_status::timeout);
        managed->deleter(managed);
        CHECK_EQ(writer.wait_for(1s), std::future_status::ready);
        writer.get();
        CHECK_EQ(source.get<std::vector<int32_t>>(), std::vector<int32_t>{ 7, 2, 3 });
    }

    TEST_CASE("Scalar and empty tensors preserve their shapes")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Scalar")
        {
            Array source(1.5f, Dtype::Float32(), device);
            DLTensor tensor = toDLPackBorrowed(source);

            Array array = fromDLPackBorrowed(tensor);
            CHECK_EQ(array.shape(), Shape());
            CHECK_EQ(array.device(), device);
            CHECK_EQ(array.item<float>(), doctest::Approx(1.5f));

            tensor = toDLPackBorrowed(array);
            CHECK_EQ(tensor.ndim, 0);
            CHECK_EQ(tensor.shape, nullptr);
            CHECK_EQ(tensor.strides, nullptr);
        }

        SUBCASE("Empty")
        {
            Array source(std::vector<float>{}, Dtype::Float32(), device);
            source = source.reshape(Shape({ 0, 3 }));
            DLTensor tensor = toDLPackBorrowed(source);

            Array array = fromDLPackBorrowed(tensor);
            CHECK_EQ(array.shape(), Shape({ 0, 3 }));
            CHECK_EQ(array.device(), device);
            CHECK_EQ(array.size(), 0);
            CHECK_EQ(array.data(), nullptr);

            tensor = toDLPackBorrowed(array);
            CHECK_EQ(tensor.data, nullptr);
            CHECK_EQ(tensor.ndim, 2);
        }
    }

    TEST_CASE("fromDLPackBorrowed() validates layout and metadata")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array source(std::vector<float>(6), Dtype::Float32(), device);
        std::vector<int64_t> shape{ 2, 3 };

        SUBCASE("Explicit C-contiguous strides")
        {
            std::vector<int64_t> strides{ 3, 1 };
            DLTensor tensor = toDLPackBorrowed(source);
            tensor.ndim = 2;
            tensor.shape = shape.data();
            tensor.strides = strides.data();
            CHECK_NOTHROW(fromDLPackBorrowed(tensor));
        }

        SUBCASE("Non-contiguous strides")
        {
            std::vector<int64_t> strides{ 1, 2 };
            DLTensor tensor = toDLPackBorrowed(source);
            tensor.ndim = 2;
            tensor.shape = shape.data();
            tensor.strides = strides.data();
            Array result = fromDLPackBorrowed(tensor);
            CHECK_EQ(result.strides(), strides);
            CHECK_FALSE(result.isContiguous());
        }

        SUBCASE("Negative strides")
        {
            std::vector<int64_t> strides{ 3, -1 };
            DLTensor tensor = toDLPackBorrowed(source);
            tensor.ndim = 2;
            tensor.shape = shape.data();
            tensor.strides = strides.data();
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);
        }

        SUBCASE("Unsupported dtype")
        {
            DLTensor tensor = toDLPackBorrowed(source);
            tensor.dtype = { static_cast<uint8_t>(kDLBfloat), 16, 1 };
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);
            tensor.dtype = { static_cast<uint8_t>(kDLFloat), 32, 2 };
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);
        }

        SUBCASE("Unsupported device")
        {
            DLTensor tensor = toDLPackBorrowed(source);
            tensor.device = { kDLROCM, 0 };
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);
            tensor.device = { kDLCUDA, -1 };
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);
        }

        SUBCASE("Invalid pointers")
        {
            DLTensor tensor = toDLPackBorrowed(source);
            int64_t* shapeData = tensor.shape;
            tensor.shape = nullptr;
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);

            tensor.shape = shapeData;
            tensor.data = nullptr;
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);
        }

        SUBCASE("Invalid dimensions")
        {
            DLTensor tensor = toDLPackBorrowed(source);
            shape[0] = -1;
            tensor.shape = shape.data();
            CHECK_THROWS_AS(fromDLPackBorrowed(tensor), std::invalid_argument);
        }
    }
}
