// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "cuda_mapping.h"
#include <ovr/interop/cuda_output.h>

namespace ovrtx_ovgl_detail {
namespace {
struct CudaMapping final : FrameMapping {
    explicit CudaMapping(ovr::ColorBuffer color) : output(std::move(color)) {}
    CudaMapping(const void *host, size_t bytes) : output(host, bytes) {}
    ovr::CudaOutput output;
};
} // namespace

CudaMappedOutput mapCuda(const FrameBuffer &frame) {
    auto mapping = std::dynamic_pointer_cast<CudaMapping>(frame.mapping);
    if (!mapping) {
        mapping = frame.gpu ? std::make_shared<CudaMapping>(frame.gpu)
                            : std::make_shared<CudaMapping>(frame.data(), frame.size());
        // Cache only a successfully imported/uploaded mapping.
        mapping->output.pointer();
        frame.mapping = mapping;
    }
    return {mapping->output.pointer(), mapping->output.device()};
}

void synchronizeCuda(const FrameBuffer &frame, uintptr_t stream, uintptr_t event) {
    auto mapping = std::dynamic_pointer_cast<CudaMapping>(frame.mapping);
    if (!mapping)
        throw std::runtime_error("No CUDA mapping for this frame");
    mapping->output.synchronize(stream, event);
}
} // namespace ovrtx_ovgl_detail
