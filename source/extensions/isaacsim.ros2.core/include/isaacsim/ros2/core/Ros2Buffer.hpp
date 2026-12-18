// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <memory>

namespace isaacsim
{
namespace ros2
{
namespace core
{

/** @brief Scoped write access to a payload. Destruction records completion on the supplied CUDA stream. */
class Ros2BufferAccess
{
public:
    virtual ~Ros2BufferAccess() = default;

    /** @brief Get the writable address in the buffer's memory domain. */
    virtual void* getWritableData() = 0;
};

/**
 * @brief Owns a ROS payload independently of its message and hides distribution-specific container types.
 * @note Release write access before publishing.
 */
class Ros2Buffer
{
public:
    virtual ~Ros2Buffer() = default;

    /** @brief Get the CUDA device index, or -1 for a backend without a CUDA device. */
    virtual int getDeviceIndex() const = 0;

    /** @brief Get the payload length in bytes. */
    virtual size_t getSize() const = 0;

    /**
     * @brief Acquire exclusive native write access to a fresh buffer.
     * @param[in] stream CUDA stream as an opaque pointer; nullptr selects the legacy default stream.
     * @return Scoped access, or nullptr when native access to this backend is unavailable.
     * @note CUDA buffers allow one write acquisition. Allocate a fresh buffer for each sample.
     * Select getDeviceIndex() before native access and keep the stream alive until access is released.
     */
    virtual std::unique_ptr<Ros2BufferAccess> acquireWrite(void* stream = nullptr) = 0;
};

/** @brief Optional native-buffer capability implemented by compatible message backends. */
class Ros2NativeBufferMessage
{
public:
    virtual ~Ros2NativeBufferMessage() = default;
    virtual void setBufferAllocationDevice(int device) = 0;
    virtual std::shared_ptr<Ros2Buffer> getNativeBuffer() const = 0;
};

/** @brief Optional capability implemented by publishers that can publish native buffer descriptors. */
class Ros2NativeBufferPublisher
{
public:
    virtual ~Ros2NativeBufferPublisher() = default;
    virtual bool supportsNativeBuffers() const = 0;
};

} // namespace core
} // namespace ros2
} // namespace isaacsim
