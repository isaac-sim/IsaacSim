// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#include <emmintrin.h>
#define OVR_UPLOAD_COPY_HAS_SSE2 1
#endif

namespace ovr::vulkan {
// memcpy ownership/range/non-overlap contract. Large aligned destinations are
// intended for CPU-written, GPU-read upload storage; this is not a replacement
// for general CPU-working-set copies. The caller still supplies the ordinary
// synchronization needed to publish these bytes to another thread or queue.
inline void copyToUpload(void* destination, const void* source, size_t bytes) noexcept {
  if (!bytes) return;
#if defined(OVR_UPLOAD_COPY_HAS_SSE2)
  // Complete cache-line writes avoid partial write-combining lines. SSE2 is a
  // CPU baseline here, independent of the graphics vendor; other targets use
  // their platform memcpy. No runtime CPU dispatch or wider ISA is required.
  if (bytes >= 64 * 1024 && (reinterpret_cast<uintptr_t>(destination) & 63u) == 0) {
    auto* output = static_cast<uint8_t*>(destination);
    const auto* input = static_cast<const uint8_t*>(source);
    const size_t whole = bytes & ~size_t(63);
    for (size_t at = 0; at < whole; at += 64) {
      const auto a = _mm_loadu_si128(reinterpret_cast<const __m128i*>(input + at));
      const auto b = _mm_loadu_si128(reinterpret_cast<const __m128i*>(input + at + 16));
      const auto c = _mm_loadu_si128(reinterpret_cast<const __m128i*>(input + at + 32));
      const auto d = _mm_loadu_si128(reinterpret_cast<const __m128i*>(input + at + 48));
      _mm_stream_si128(reinterpret_cast<__m128i*>(output + at), a);
      _mm_stream_si128(reinterpret_cast<__m128i*>(output + at + 16), b);
      _mm_stream_si128(reinterpret_cast<__m128i*>(output + at + 32), c);
      _mm_stream_si128(reinterpret_cast<__m128i*>(output + at + 48), d);
    }
    // Non-temporal stores are weakly ordered. Complete them before the cached
    // tail, return, and any later publication of the immutable payload. The
    // tail occupies a different cache line and never reads beyond the source.
    // Intel Optimization Reference Manual, vol. 1, non-temporal stores:
    // https://cdrdv2-public.intel.com/821612/248966-Optimization-Reference-Manual-V1-050.pdf
    _mm_sfence();
    if (whole != bytes) std::memcpy(output + whole, input + whole, bytes - whole);
    return;
  }
#endif
  std::memcpy(destination, source, bytes);
}
} // namespace ovr::vulkan

#if defined(OVR_UPLOAD_COPY_HAS_SSE2)
#undef OVR_UPLOAD_COPY_HAS_SSE2
#endif
