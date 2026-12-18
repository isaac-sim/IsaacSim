// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Detect capabilities from the selected ROS headers, including future distributions.
#if __has_include(<rosidl_buffer/buffer.hpp>)
#    define ISAACSIM_ROS2_HAS_BUFFER 1
#    if __has_include(<cuda_buffer/cuda_buffer_api.hpp>) && \
        __has_include(<rosidl_buffer_backend_registry/buffer_backend_registry.hpp>)
#        define ISAACSIM_ROS2_HAS_CUDA_BUFFER 1
#    endif
#endif

#include <isaacsim/ros2/core/Ros2Buffer.hpp>
#include <rosidl_runtime_c/primitives_sequence.h>

namespace isaacsim
{
namespace ros2
{
namespace core
{

/** @brief Allocate a CUDA payload, or return nullptr when the runtime/backend/device cannot provide one. */
std::shared_ptr<Ros2Buffer> createCudaBuffer(size_t size, int device);

/** @brief Attach a borrowed payload; its shared owner must outlive the sequence. */
void attachBuffer(rosidl_runtime_c__uint8__Sequence& sequence, const std::shared_ptr<Ros2Buffer>& buffer);

/** @brief Clear a borrowed sequence without releasing the externally owned storage. */
void clearBorrowedBuffer(rosidl_runtime_c__uint8__Sequence& sequence);

} // namespace core
} // namespace ros2
} // namespace isaacsim
