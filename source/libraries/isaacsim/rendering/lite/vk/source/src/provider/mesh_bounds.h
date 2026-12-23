// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstring>

// Local min/max needs no floating-point multiply/add or extra CPU feature.
#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace ovr {

struct LocalMeshBounds {
    float min[3], max[3];
};

// Local bounds of every emitted vertex. World bounds are derived once from
// this box, matching the conservative bounds used by transform-only updates.
// Returns false without changing result when the implementation is unavailable.
inline bool trySimdLocalMeshBounds(const float* points, size_t count,
                                  LocalMeshBounds& result) {
#if defined(__SSE2__)
    __m128 localMin = _mm_set1_ps(1e30f), localMax = _mm_set1_ps(-1e30f);
    for (size_t vertex = 0; vertex < count; ++vertex) {
        const float* p = points + vertex * 3;
        // Read exactly three floats; the last vertex needs no padding.
        const __m128 position = _mm_set_ps(0, p[2], p[1], p[0]);
        // SSE MIN/MAX return the second operand on equality or NaN. Keeping
        // the accumulator second preserves the scalar loop's first equal
        // value (including signed zero) and ignores NaN coordinates.
        localMin = _mm_min_ps(position, localMin);
        localMax = _mm_max_ps(position, localMax);
    }
    float values[4];
    _mm_storeu_ps(values, localMin); std::memcpy(result.min, values, 12);
    _mm_storeu_ps(values, localMax); std::memcpy(result.max, values, 12);
    return true;
#else
    (void)points; (void)count; (void)result;
    return false;
#endif
}

} // namespace ovr
