// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/array/nanobind/DeviceCaster.hpp>
#include <isaacsim/common/array/nanobind/DtypeCaster.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cuda.h>
#include <future>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

namespace
{
using isaacsim::common::array::Array;

/** @brief Test producer whose Array cannot be exported until another Python thread completes it. */
class PendingArray
{
public:
    PendingArray()
        : m_array(isaacsim::common::array::fromDLPackVersionedDeferred(
              isaacsim::common::array::toDLPackVersioned(Array(std::vector<int32_t>{ 42 })), m_ready.get_future().share()))
    {
    }

    Array exportArray()
    {
        m_exportStarted.store(true);
        return m_array;
    }

    bool hasExportStarted() const
    {
        return m_exportStarted.load();
    }

    void complete()
    {
        m_ready.set_value();
    }

private:
    std::promise<void> m_ready;
    Array m_array;
    std::atomic<bool> m_exportStarted{ false };
};

namespace cuda = isaacsim::common::cuda;

/** @brief Keeps an imported Array alive in C++ only, so destroying the Python wrapper drops the import. */
struct NativeHolder
{
    explicit NativeHolder(Array item) : array(std::move(item))
    {
    }

    Array array;
};

std::atomic<bool> g_gateOpen{ false };
std::atomic<bool> g_gateDone{ false };

void CUDA_CB sleepOnStream(void* userData)
{
    const std::unique_ptr<std::chrono::milliseconds> duration(static_cast<std::chrono::milliseconds*>(userData));
    std::this_thread::sleep_for(*duration);
}

// Holds the stream until open_gate() is called, or for at most 5 s: under contention the driver can block a
// recording thread until the stream proceeds, and the gate must not wait for that thread.
void CUDA_CB waitForGate(void*)
{
    const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!g_gateOpen.load() && std::chrono::steady_clock::now() < limit)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    g_gateDone.store(true);
}

cuda::Stream readStream()
{
    static cuda::Stream s_stream = []
    {
        cuda::Stream stream = nullptr;
        cuda::CudaRuntime::getInstance().createStream(&stream, CU_STREAM_NON_BLOCKING);
        return stream;
    }();
    return s_stream;
}

// Imports each CUDA array with the GIL held, then, without it, reads each on a stream held back by `holdBack` and
// drops it while the read is still pending, so its release is left to the retirement worker.
template <typename HoldBack>
void releaseBehindPendingReads(const nanobind::list& items, HoldBack holdBack)
{
    std::vector<Array> arrays;
    for (nanobind::handle item : items)
    {
        arrays.push_back(nanobind::cast<Array>(item));
    }
    nanobind::gil_scoped_release release;
    const isaacsim::common::array::DeviceGuard deviceGuard(arrays.at(0).device());
    for (const Array& array : arrays)
    {
        holdBack();
        isaacsim::common::array::acquireRead(array, reinterpret_cast<std::uintptr_t>(readStream())).release();
    }
    arrays.clear();
}

// All reads wait for one gate, so their releases complete together once it opens. Returns whether the gate was still
// closed once every import was dropped.
bool releaseBehindGate(const nanobind::list& items)
{
    g_gateOpen.store(false);
    g_gateDone.store(false);
    bool launched = false;
    releaseBehindPendingReads(items,
                              [&launched]
                              {
                                  if (!launched)
                                  {
                                      cuda::CudaRuntime::getInstance().launchHostFunction(
                                          readStream(), waitForGate, nullptr);
                                      launched = true;
                                  }
                              });
    return !g_gateDone.load();
}

// Each read waits `delayMilliseconds` more, so the releases complete that far apart.
void releaseEveryDelay(const nanobind::list& items, int64_t delayMilliseconds)
{
    releaseBehindPendingReads(items,
                              [delayMilliseconds]
                              {
                                  auto delay = std::make_unique<std::chrono::milliseconds>(delayMilliseconds);
                                  cuda::CudaRuntime::getInstance().launchHostFunction(
                                      readStream(), sleepOnStream, delay.get());
                                  (void)delay.release();
                              });
}

std::atomic<bool> g_sentinelReleased{ false };

// Queues a C++-owned CUDA release behind the gate, after the imports, then opens the gate only after interpreter
// finalization. The worker checks queued releases in order, so once it releases the sentinel it has reached the
// imports. Reports, from after finalization, whether the gate was still closed and whether the worker got there.
void openGateAfterFinalization()
{
    const isaacsim::common::array::Device device = isaacsim::common::array::Device::Cuda(0);
    const isaacsim::common::array::DeviceGuard deviceGuard(device);
    void* pointer = nullptr;
    cuda::CudaRuntime::getInstance().allocate(&pointer, sizeof(int32_t));
    auto sentinel = std::shared_ptr<std::byte[]>(static_cast<std::byte*>(pointer),
                                                 [](std::byte* released) noexcept
                                                 {
                                                     cuda::CudaRuntime::getInstance(false).deallocate(released, false);
                                                     g_sentinelReleased.store(true);
                                                 });
    {
        Array array = Array::fromBuffer(std::move(sentinel), sizeof(int32_t), isaacsim::common::array::Shape({ 1 }),
                                        isaacsim::common::array::Dtype::Int32(), device);
        isaacsim::common::array::acquireRead(array, reinterpret_cast<std::uintptr_t>(readStream())).release();
    }
    Py_AtExit(
        []()
        {
            if (!g_gateDone.load())
            {
                std::printf("GATE_HELD_THROUGH_FINALIZATION\n");
            }
            g_gateOpen.store(true);
            const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(30);
            while (!g_sentinelReleased.load() && std::chrono::steady_clock::now() < limit)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            if (g_sentinelReleased.load())
            {
                std::printf("WORKER_REACHED_RELEASES\n");
            }
            std::fflush(stdout);
        });
}

std::vector<Array>* g_throughExit = nullptr;
std::thread* g_throughExitThread = nullptr;

// Drops the imports one at a time on a native thread, `spacingMicroseconds` apart, while the interpreter exits. The
// thread is joined after finalization.
void releaseOnNativeThreadThroughExit(const nanobind::list& items, int64_t spacingMicroseconds)
{
    g_throughExit = new std::vector<Array>();
    for (nanobind::handle item : items)
    {
        g_throughExit->push_back(nanobind::cast<Array>(item));
    }
    g_throughExitThread = new std::thread(
        [spacingMicroseconds]
        {
            while (!g_throughExit->empty())
            {
                g_throughExit->pop_back();
                std::this_thread::sleep_for(std::chrono::microseconds(spacingMicroseconds));
            }
        });
    Py_AtExit(
        []()
        {
            g_throughExitThread->join();
            delete g_throughExitThread;
            delete g_throughExit;
        });
}
}

NB_MODULE(_array_caster_test, module)
{
    module.doc() = "Test-only bindings that exercise the Array type caster.";
    nanobind::class_<PendingArray>(
        module, "PendingArray", "One-element int32 array whose producer has not yet signaled completion.")
        .def(nanobind::init<>(), "Create the array with its producer still pending.")
        // Do not add a GIL-releasing call guard: this test must exercise ArrayCaster itself.
        .def("export_array", &PendingArray::exportArray,
             "Return the array to Python.\n\nReturns:\n    The pending array converted by the Array caster.")
        .def_prop_ro("export_started", &PendingArray::hasExportStarted, "Whether ``export_array()`` has been called.")
        .def("complete", &PendingArray::complete, "Signal that the producer has finished writing the array.");
    module.def(
        "round_trip_dtype", [](isaacsim::common::array::Dtype dtype) { return dtype; }, nanobind::arg("dtype"),
        "Return the Warp scalar type after both Dtype conversions.");
    // Round-trips an Array through both caster directions.
    module.def(
        "round_trip", [](const Array& array) { return array; },
        "Return the given array unchanged.\n\nArgs:\n    array: Array to convert in and out.\n\n"
        "Returns:\n    The same array, converted back to Python.");
    module.def(
        "dtype_name", [](const Array& array) { return array.dtype().toString(); },
        "Return the dtype name of the given array.\n\nArgs:\n    array: Array to inspect.\n\n"
        "Returns:\n    The array's dtype name.");
    nanobind::class_<NativeHolder>(module, "NativeHolder", "Keeps an imported Array alive in C++ only.")
        .def(nanobind::init<Array>(), nanobind::arg("item"), "Import ``item`` and keep it.");
    module.def("release_behind_gate", &releaseBehindGate, nanobind::arg("items"),
               "Import CUDA arrays and drop them while reads of them wait for ``open_gate()``.\n\n"
               "Args:\n    items: CUDA array-like objects to import.\n\n"
               "Returns:\n    Whether the gate was still closed once every import was dropped.");
    module.def(
        "open_gate", [] { g_gateOpen.store(true); }, "Let the reads held back by ``release_behind_gate()`` run.");
    module.def("release_every_delay", &releaseEveryDelay, nanobind::arg("items"), nanobind::arg("delay_ms"),
               "Import CUDA arrays and drop them while reads of them complete ``delay_ms`` apart.\n\n"
               "Args:\n    items: CUDA array-like objects to import.\n"
               "    delay_ms: Delay before each read, in milliseconds.");
    module.def("open_gate_after_finalization", &openGateAfterFinalization,
               "Open the gate only after interpreter finalization, and wait for the retirement worker.");
    module.def("release_on_native_thread_through_exit", &releaseOnNativeThreadThroughExit, nanobind::arg("items"),
               nanobind::arg("spacing_us"),
               "Import arrays and drop them on a native thread while the interpreter exits.\n\n"
               "Args:\n    items: Array-like objects to import.\n"
               "    spacing_us: Pause between drops, in microseconds.");
    // Round-trips a Device through both caster directions.
    module.def(
        "round_trip_device", [](const isaacsim::common::array::Device& device) { return device; },
        "Return the given device unchanged.\n\nArgs:\n    device: Device string or ordinal to convert in.\n\n"
        "Returns:\n    The device's canonical string.");
}
