// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "frame_storage.h"
#include <stdexcept>

namespace ovrtx_ovgl_detail {
inline constexpr const char *cudaMappingDisabledMessage =
    "CUDA output mapping was disabled at build time (OVR_ENABLE_CUDA_INTEROP=OFF)";
struct CudaMappedOutput {
    uint64_t pointer;
    int device;
};
#ifdef OVR_ENABLE_CUDA_INTEROP
inline constexpr bool cudaMappingEnabled = true;
CudaMappedOutput mapCuda(const FrameBuffer &);
void synchronizeCuda(const FrameBuffer &, uintptr_t stream, uintptr_t event);
#else
inline constexpr bool cudaMappingEnabled = false;
inline CudaMappedOutput mapCuda(const FrameBuffer &) {
    throw std::runtime_error(cudaMappingDisabledMessage);
}
inline void synchronizeCuda(const FrameBuffer &, uintptr_t, uintptr_t) {
    throw std::runtime_error(cudaMappingDisabledMessage);
}
#endif
} // namespace ovrtx_ovgl_detail
