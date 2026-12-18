// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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


#include <carb/logging/Log.h>
#include <carb/profiler/Profile.h>

#include <isaacsim/ros2/nodes/FillPointCloudBufferHost.hpp>
#include <isaacsim/ros2/nodes/PointCloudPublisher.hpp>

using namespace isaacsim::ros2::core;

namespace isaacsim
{
namespace ros2
{
namespace nodes
{
namespace
{

bool validatePointCloudInput(const void* data, size_t size)
{
    if (!data)
    {
        CARB_LOG_ERROR("PointCloudPublisher: data pointer is null");
        return false;
    }
    if (!size || size % kPointCloudXyzBytes != 0)
    {
        CARB_LOG_ERROR("PointCloudPublisher: input size %zu is not a nonzero multiple of %zu-byte XYZ points", size,
                       kPointCloudXyzBytes);
        return false;
    }
    return true;
}

} // namespace

PointCloudPublisher::~PointCloudPublisher()
{
    PointCloudPublisher::reset();
}

const void* PointCloudPublisher::onCreateMessage()
{
    m_message = m_factory->createPointCloudMessage();
    return m_message ? m_message->getTypeSupportHandle() : nullptr;
}

bool PointCloudPublisher::prepareFromHost(const void* data,
                                          size_t dataSize,
                                          double timestamp,
                                          const PointCloudMetadata& metadata,
                                          const PointCloudShape& shape)
{
    CARB_PROFILE_ZONE(1, "[IsaacSim] PointCloudPublisher::prepareFromHost");

    if (!m_publisher)
    {
        return false;
    }

    m_tasks.wait();

    if (!shouldPublish())
    {
        return false;
    }

    if (!validatePointCloudInput(data, dataSize))
    {
        return false;
    }

    if (m_message->getNativeBuffer())
    {
        m_message = m_factory->createPointCloudMessage();
    }
    m_message->setBufferAllocationDevice(-1);
    m_message->setUsePinnedBuffer(false);
    m_message->setIsDense(shape.isDense);
    m_message->setDimensions(shape.height, shape.width);
    m_message->generateBuffer(timestamp, m_frameId, dataSize, metadata.intensityPtr, metadata.timestampPtr,
                              metadata.emitterIdPtr, metadata.channelIdPtr, metadata.materialIdPtr, metadata.tickIdPtr,
                              metadata.hitNormalPtr, metadata.velocityPtr, metadata.objectIdPtr, metadata.echoIdPtr,
                              metadata.tickStatePtr, metadata.radialVelocityMSPtr);

    if (!m_message->getTotalBytes())
    {
        return false;
    }
    fillPointCloudBufferHost(static_cast<uint8_t*>(m_message->getBufferPtr()), static_cast<const float*>(data),
                             m_message->getOrderedFields(), m_message->getPointStep(), m_message->getNumPoints());
    return true;
}

bool PointCloudPublisher::publishFromHost(const void* data,
                                          size_t dataSize,
                                          double timestamp,
                                          const PointCloudMetadata& metadata,
                                          const PointCloudShape& shape)
{
    if (!prepareFromHost(data, dataSize, timestamp, metadata, shape))
    {
        return false;
    }
    send();
    return true;
}

bool PointCloudPublisher::prepareFromDevice(const void* devicePtr,
                                            size_t bufferSize,
                                            double timestamp,
                                            int cudaDeviceIndex,
                                            const PointCloudMetadata& metadata,
                                            const PointCloudShape& shape)
{
    CARB_PROFILE_ZONE(1, "[IsaacSim] PointCloudPublisher::prepareFromDevice");

    if (!m_publisher)
    {
        return false;
    }

    m_tasks.wait();

    if (!shouldPublish())
    {
        return false;
    }

    const bool nativeBuffersSupported = m_publisher->supportsNativeBuffers();
    if (!validatePointCloudInput(devicePtr, bufferSize))
    {
        return false;
    }

    if (!initializeCudaProperties(cudaDeviceIndex))
    {
        return false;
    }

    isaacsim::core::includes::ScopedDevice scopedDev(cudaDeviceIndex);
    ensureCudaStream(cudaDeviceIndex);

    if (nativeBuffersSupported && m_message->getNativeBuffer())
    {
        m_message = m_factory->createPointCloudMessage();
    }
    if (nativeBuffersSupported)
    {
        m_message->setBufferAllocationDevice(cudaDeviceIndex);
    }
    m_message->setUsePinnedBuffer(true);
    m_message->setIsDense(shape.isDense);
    m_message->setDimensions(shape.height, shape.width);
    m_message->generateBuffer(timestamp, m_frameId, bufferSize, metadata.intensityPtr, metadata.timestampPtr,
                              metadata.emitterIdPtr, metadata.channelIdPtr, metadata.materialIdPtr, metadata.tickIdPtr,
                              metadata.hitNormalPtr, metadata.velocityPtr, metadata.objectIdPtr, metadata.echoIdPtr,
                              metadata.tickStatePtr, metadata.radialVelocityMSPtr);

    if (!m_message->getTotalBytes())
    {
        return false;
    }

    auto buffer = m_message->getNativeBuffer();
    auto access = buffer ? buffer->acquireWrite(m_stream) : nullptr;
    if (buffer && !access)
    {
        CARB_LOG_ERROR("PointCloudPublisher: native buffer write access is unavailable");
        return false;
    }
    void* outputPtr = access ? access->getWritableData() : m_message->getBufferPtr();

    if (m_message->getOrderedFields().empty())
    {
        CUDA_CHECK(cudaMemcpyAsync(outputPtr, devicePtr, access ? m_message->getTotalBytes() : bufferSize,
                                   access ? cudaMemcpyDeviceToDevice : cudaMemcpyDeviceToHost, m_stream));
    }
    else if (access)
    {
        fillPointCloudBuffer(static_cast<uint8_t*>(outputPtr), reinterpret_cast<const float3*>(devicePtr),
                             m_message->getOrderedFields(), m_message->getPointStep(), m_message->getNumPoints(),
                             m_maxThreadsPerBlock, m_multiProcessorCount, cudaDeviceIndex, m_stream);
    }
    else
    {
        if (m_deviceBufferSize < m_message->getTotalBytes())
        {
            CUDA_CHECK(cudaFree(m_deviceBuffer));
            m_deviceBuffer = nullptr;
            m_deviceBufferSize = 0;
        }
        if (m_deviceBuffer == nullptr)
        {
            m_deviceBufferSize = m_message->getTotalBytes();
            CUDA_CHECK(cudaMalloc(&m_deviceBuffer, m_deviceBufferSize));
        }
        fillPointCloudBuffer(m_deviceBuffer, reinterpret_cast<const float3*>(devicePtr), m_message->getOrderedFields(),
                             m_message->getPointStep(), m_message->getNumPoints(), m_maxThreadsPerBlock,
                             m_multiProcessorCount, cudaDeviceIndex, m_stream);
        CUDA_CHECK(
            cudaMemcpyAsync(outputPtr, m_deviceBuffer, m_message->getTotalBytes(), cudaMemcpyDeviceToHost, m_stream));
    }
    CUDA_CHECK(cudaStreamSynchronize(m_stream));

    return true;
}

bool PointCloudPublisher::publishFromDevice(const void* devicePtr,
                                            size_t bufferSize,
                                            double timestamp,
                                            int cudaDeviceIndex,
                                            const PointCloudMetadata& metadata,
                                            const PointCloudShape& shape)
{
    if (!prepareFromDevice(devicePtr, bufferSize, timestamp, cudaDeviceIndex, metadata, shape))
    {
        return false;
    }
    send();
    return true;
}

bool PointCloudPublisher::initializeCudaProperties(int cudaDeviceIndex)
{
    if (m_maxThreadsPerBlock > 0)
    {
        return true;
    }

    if (cudaDeviceIndex == -1)
    {
        return true;
    }

    isaacsim::core::includes::ScopedDevice scopedDev(cudaDeviceIndex);
    try
    {
        cudaDeviceProp prop;
        CUDA_CHECK(cudaGetDeviceProperties(&prop, cudaDeviceIndex));
        m_maxThreadsPerBlock = prop.maxThreadsPerBlock;
        m_multiProcessorCount = prop.multiProcessorCount;
    }
    catch (const std::exception& e)
    {
        CARB_LOG_ERROR(
            "PointCloudPublisher: failed to get CUDA device properties for GPU %d: %s", cudaDeviceIndex, e.what());
        return false;
    }
    return true;
}

void PointCloudPublisher::ensureCudaStream(int cudaDeviceIndex)
{
    if (m_streamDevice != cudaDeviceIndex && !m_streamNotCreated)
    {
        CUDA_CHECK(cudaStreamDestroy(m_stream));
        m_streamNotCreated = true;
        m_streamDevice = -1;
    }
    if (m_streamNotCreated)
    {
        CUDA_CHECK(cudaStreamCreate(&m_stream));
        m_streamNotCreated = false;
        m_streamDevice = cudaDeviceIndex;
    }
}

void PointCloudPublisher::destroyCudaStream()
{
    if (!m_streamNotCreated)
    {
        isaacsim::core::includes::ScopedDevice scopedDev(m_streamDevice);
        CUDA_CHECK(cudaStreamDestroy(m_stream));
        m_streamDevice = -1;
        m_streamNotCreated = true;
    }
}

void PointCloudPublisher::reset()
{
    m_tasks.wait();
    destroyCudaStream();

    if (m_deviceBuffer)
    {
        CUDA_CHECK(cudaFree(m_deviceBuffer));
        m_deviceBuffer = nullptr;
        m_deviceBufferSize = 0;
    }

    m_maxThreadsPerBlock = 0;
    m_multiProcessorCount = 0;

    m_message.reset();
    PublisherBase::reset();
}

} // namespace nodes
} // namespace ros2
} // namespace isaacsim
