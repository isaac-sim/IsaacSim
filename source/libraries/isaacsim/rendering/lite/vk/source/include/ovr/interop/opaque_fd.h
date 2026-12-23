// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/renderer.h>

namespace ovr {
// Optional Linux OPAQUE_FD interop. Caller closes each returned fd or transfers
// it to an importer. Import on the matching UUID with dedicated-memory
// semantics.
struct ExportedColor {
  int fd{-1};
  uint64_t allocationBytes{}, pixelBytes{};
  uint32_t memoryTypeIndex{}; // Vulkan imports must use the original type.
  std::array<uint8_t, 16> deviceUUID{};
};
class OpaqueFdColor {
public:
  virtual ~OpaqueFdColor() = default;
  virtual ExportedColor exportMemory() const = 0;
  // Cache an import with the allocation, without retaining its ColorBuffer.
  // Caller serializes access. Destroy the import before the native allocation.
  virtual std::shared_ptr<void> cachedExternalMapping() const = 0;
  virtual void cacheExternalMapping(std::shared_ptr<void>) = 0;
};
class OpaqueFdRenderer {
public:
  virtual ~OpaqueFdRenderer() = default;
  // Borrowed slot export. Reads must finish before slot reuse; imports must be
  // destroyed before resize/destruction. Use a ColorBuffer for independent
  // life.
  virtual ExportedColor exportColor(Frame) = 0;
};
inline ExportedColor exportOpaqueFd(const ColorBuffer &color) {
  auto *interop = color.interface<OpaqueFdColor>();
  if (!interop)
    throw std::runtime_error("Color storage does not support OPAQUE_FD");
  return interop->exportMemory();
}
inline ExportedColor exportOpaqueFd(Renderer &renderer, Frame frame) {
  auto *interop = renderer.backendInterface<OpaqueFdRenderer>();
  if (!interop)
    throw std::runtime_error("Backend does not support OPAQUE_FD");
  return interop->exportColor(frame);
}
} // namespace ovr
