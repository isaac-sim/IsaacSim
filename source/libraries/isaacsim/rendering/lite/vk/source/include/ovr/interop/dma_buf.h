// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/frame.h>

namespace ovr {
// Linux DMA-BUF pixmap for local presentation. The Vulkan buffer has linear,
// tightly packed top-down RGBA8 pixels (DRM_FORMAT_ABGR8888 on little endian).
// Caller owns fd and must close it. The ColorBuffer must outlive consumer GPU
// reads if the producer may recycle it; abandonDmaBuf forbids such reuse on
// unacknowledged import retirement. The producer has completed before the
// synchronous export returns.
struct ExportedDmaBuf {
  int fd{-1};
  uint32_t width{}, height{}, rowPitchBytes{};
  uint32_t drmFormat{};
  uint64_t modifier{}, allocationBytes{};
  std::array<uint8_t, 16> deviceUUID{};
};
// Storage that implements DmaBufColor supports wait, copyToHost,
// abandonDmaBuf and the release of its last owner from any thread, concurrently
// with the owning backend's submissions: presentation threads call them through
// DMA-BUF output leases. Consumer GPU reads of the exported image must still
// finish before copyToHost, which may read or take back that allocation.
class DmaBufColor {
public:
  virtual ~DmaBufColor() = default;
  virtual ExportedDmaBuf exportDmaBuf() const = 0;
  // The consumer must call ColorBuffer::wait before importing or reading.
  virtual ExportedDmaBuf exportDmaBufDeferred() const = 0;
  // An unacknowledged import may still read this allocation. Do not return it
  // to the producer pool when the final lease is released.
  virtual void abandonDmaBuf() = 0;
};
inline ExportedDmaBuf exportDmaBuf(const ColorBuffer &color) {
  auto *interop = color.interface<DmaBufColor>();
  if (!interop)
    throw std::runtime_error("Color storage does not support DMA-BUF");
  return interop->exportDmaBuf();
}
inline ExportedDmaBuf exportDmaBufDeferred(const ColorBuffer &color) {
  auto *interop = color.interface<DmaBufColor>();
  if (!interop)
    throw std::runtime_error("Color storage does not support DMA-BUF");
  return interop->exportDmaBufDeferred();
}
inline void abandonDmaBuf(const ColorBuffer &color) {
  auto *interop = color.interface<DmaBufColor>();
  if (!interop)
    throw std::runtime_error("Color storage does not support DMA-BUF");
  interop->abandonDmaBuf();
}
} // namespace ovr
