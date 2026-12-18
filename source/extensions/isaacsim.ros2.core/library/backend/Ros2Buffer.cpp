// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "Ros2BufferImpl.hpp"

#if defined(ISAACSIM_ROS2_HAS_BUFFER)
#    include <rosidl_buffer/buffer.hpp>
#endif

#if defined(ISAACSIM_ROS2_HAS_CUDA_BUFFER)
#    include <cuda_buffer/cuda_buffer_api.hpp>
#    include <rcutils/logging_macros.h>
#    include <rmw/rmw.h>
#    include <rosidl_buffer_backend_registry/buffer_backend_registry.hpp>
#endif

#include <atomic>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace isaacsim
{
namespace ros2
{
namespace core
{
namespace
{

#if defined(ISAACSIM_ROS2_HAS_BUFFER)
using Buffer = rosidl::Buffer<uint8_t>;

#    if defined(ISAACSIM_ROS2_HAS_CUDA_BUFFER)
cudaStream_t toCudaStream(void* stream)
{
    // ROSIDL treats nullptr as no stream and skips event waits/records.
    return stream ? static_cast<cudaStream_t>(stream) : cudaStreamLegacy;
}

class CudaWriteAccess : public Ros2BufferAccess
{
public:
    CudaWriteAccess(std::shared_ptr<Buffer> buffer, cuda_buffer_backend::WriteHandle handle)
        : m_buffer(std::move(buffer)), m_handle(std::move(handle))
    {
    }

    void* getWritableData() override
    {
        return m_handle.get_ptr();
    }

private:
    // Release the access (and record its event) before releasing its storage.
    std::shared_ptr<Buffer> m_buffer;
    cuda_buffer_backend::WriteHandle m_handle;
};

class ScopedCudaDevice
{
public:
    explicit ScopedCudaDevice(int device)
    {
        if (cudaGetDevice(&m_previousDevice) != cudaSuccess || cudaSetDevice(device) != cudaSuccess)
        {
            throw std::runtime_error("Unable to select CUDA device for ROSIDL buffer");
        }
    }

    ~ScopedCudaDevice()
    {
        cudaSetDevice(m_previousDevice);
    }

private:
    int m_previousDevice = 0;
};
#    endif

class BufferImpl : public Ros2Buffer
{
public:
    explicit BufferImpl(std::shared_ptr<Buffer> buffer) : m_buffer(std::move(buffer))
    {
    }

    int getDeviceIndex() const override
    {
#    if defined(ISAACSIM_ROS2_HAS_CUDA_BUFFER)
        if (auto* implementation = dynamic_cast<cuda_buffer_backend::CudaBufferImpl<uint8_t>*>(m_buffer->get_impl()))
        {
            return implementation->get_device_id();
        }
#    endif
        return -1;
    }

    size_t getSize() const override
    {
        return m_buffer->size();
    }

    std::unique_ptr<Ros2BufferAccess> acquireWrite(void* stream) override
    {
#    if defined(ISAACSIM_ROS2_HAS_CUDA_BUFFER)
        if (getSize())
        {
            return std::make_unique<CudaWriteAccess>(
                m_buffer, cuda_buffer_backend::from_output_buffer(*m_buffer, toCudaStream(stream)));
        }
#    endif
        return nullptr;
    }

    Buffer* getBuffer() const
    {
        return m_buffer.get();
    }

private:
    std::shared_ptr<Buffer> m_buffer;
};
#endif

} // namespace

std::shared_ptr<Ros2Buffer> createCudaBuffer(size_t size, int device)
{
#if defined(ISAACSIM_ROS2_HAS_CUDA_BUFFER)
    const char* middleware = rmw_get_implementation_identifier();
    if (device < 0 || !size || !middleware || std::strcmp(middleware, "rmw_fastrtps_cpp") != 0)
    {
        return nullptr;
    }
    try
    {
        // Keep the registry alive for the lifetime of the plugin instance.
        static rosidl_buffer_backend_registry::BufferBackendRegistry registry;
        static auto backend = []()
        {
            try
            {
                auto instance = registry.create_backend_instance("cuda");
                if (!instance)
                {
                    RCUTILS_LOG_WARN_NAMED(
                        "isaacsim.ros2.core",
                        "ROSIDL registry found no CUDA buffer backend. Publishing CPU buffers. "
                        "Source a Lyrical prefix containing cuda_buffer_backend before starting Isaac Sim.");
                }
                return instance;
            }
            catch (const std::exception& error)
            {
                RCUTILS_LOG_WARN_NAMED(
                    "isaacsim.ros2.core", "ROSIDL CUDA plugin unavailable; using CPU storage: %s", error.what());
                return std::shared_ptr<rosidl::BufferBackend>{};
            }
        }();
        if (!backend)
        {
            return nullptr;
        }
        ScopedCudaDevice scopedDevice(device);
        auto buffer = std::make_shared<BufferImpl>(std::make_shared<Buffer>(cuda_buffer_backend::allocate_buffer(size)));
        // The backend's process-wide pool can belong to a different sensor's device.
        if (buffer->getDeviceIndex() != device)
        {
            return nullptr;
        }
        return buffer;
    }
    catch (const std::exception& error)
    {
        static std::atomic<bool> warned{ false };
        if (!warned.exchange(true))
        {
            RCUTILS_LOG_WARN_NAMED(
                "isaacsim.ros2.core", "ROSIDL CUDA buffer unavailable; using CPU storage: %s", error.what());
        }
    }
#endif
    return nullptr;
}

void clearBorrowedBuffer(rosidl_runtime_c__uint8__Sequence& sequence)
{
    sequence = {};
}

void attachBuffer(rosidl_runtime_c__uint8__Sequence& sequence, const std::shared_ptr<Ros2Buffer>& buffer)
{
#if defined(ISAACSIM_ROS2_HAS_BUFFER)
    auto* implementation = dynamic_cast<BufferImpl*>(buffer.get());
    if (!implementation)
    {
        throw std::invalid_argument("ROSIDL buffer belongs to a different backend implementation");
    }
    sequence.data = reinterpret_cast<uint8_t*>(implementation->getBuffer());
    sequence.size = buffer->getSize();
    sequence.capacity = sequence.size;
    sequence.is_rosidl_buffer = true;
    sequence.owns_rosidl_buffer = false;
#else
    throw std::runtime_error("This ROS distribution does not support native buffers");
#endif
}

} // namespace core
} // namespace ros2
} // namespace isaacsim
