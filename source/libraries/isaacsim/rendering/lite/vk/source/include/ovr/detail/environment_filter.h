// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_ENVIRONMENT_FILTER_H
#define OVR_ENVIRONMENT_FILTER_H
#if defined(__cplusplus) && !defined(__METAL_VERSION__)
#include <algorithm>
#include <cmath>
namespace ovr::detail {
using std::clamp;
using std::floor;
using std::min;
#define ENV_FILTER_INLINE inline
#else
#define ENV_FILTER_INLINE
#endif

// Normalized cosine-cap density: max(z-c,0) / (pi*(1-c)^2),
// c=1-width^2. Its mean cosine is (c+2)/3. Width zero is a delta.
ENV_FILTER_INLINE float environmentKernelMeanCosine(float width) {
    return 1.0f - width * width / 3.0f;
}

// Levels are evenly spaced in cap width. Interpolate their angular moments
// (equivalently squared widths) to preserve concentration between levels.
ENV_FILTER_INLINE float environmentSpecularLod(float width,float maxLod) {
    if(maxLod<=0) return 0.0;
    float r=clamp(width,0.0f,1.0f)*maxLod;
    float lo=floor(r),hi=min(lo+1.0f,maxLod);
    if(hi<=lo) return lo;
    return lo+clamp((r*r-lo*lo)/(hi*hi-lo*lo),0.0f,1.0f);
}

#undef ENV_FILTER_INLINE
#if defined(__cplusplus) && !defined(__METAL_VERSION__)
} // namespace ovr::detail
#endif
#endif
