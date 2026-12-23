// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/immutable_bytes.h>

namespace ovr {
// Optional storage capability, independent of any graphics API. copy consumes
// borrowed source bytes synchronously and publishes independent immutable
// storage. Default/absent output requests the caller's ordinary vector copy.
// A successful empty allocation remains truthy. Callers may retain outputs
// after the allocator or renderer is destroyed; there is no source SDK lease.
class ImmutableByteAllocator {
public:
  virtual ~ImmutableByteAllocator() = default;
  virtual ImmutableBytes copy(std::span<const uint8_t>) = 0;
};

// Queried through Renderer::backendInterface; unsupported backends need not
// implement it. Allocation is a capability, not a source-validity assertion.
class HostByteStorage {
public:
  virtual ~HostByteStorage() = default;
  virtual std::shared_ptr<ImmutableByteAllocator> hostByteAllocator() = 0;
};
} // namespace ovr
