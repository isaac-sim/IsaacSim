// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <memory>
#include <ovr/frame.h>

namespace ovr {
// Lazily imports an immutable OPAQUE_FD snapshot, or uploads a host-only output.
// Built only with OVR_ENABLE_CUDA_INTEROP. Loads the driver on the first CUDA
// mapping request; host readback belongs to ColorBuffer and its backend.
class CudaOutput {
public:
  explicit CudaOutput(ColorBuffer color);
  CudaOutput(const void *host, size_t bytes);
  ~CudaOutput();
  CudaOutput(const CudaOutput &) = delete;
  CudaOutput &operator=(const CudaOutput &) = delete;
  uint64_t pointer();
  int device();
  void synchronize(uintptr_t stream, uintptr_t event);

private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
} // namespace ovr
