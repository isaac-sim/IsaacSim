// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_IRRADIANCE_INTERPOLATION_H
#define OVR_IRRADIANCE_INTERPOLATION_H
#if defined(__cplusplus) && !defined(__METAL_VERSION__)
namespace ovr::detail {
#define IRR_INLINE inline
#else
#define IRR_INLINE
#endif
// Weighted sin/cos of interpolation offsets (-f*step, (1-f)*step).
// Bounded Taylor evaluation avoids extra shader transcendental operations.
// The largest supported longitude interval is pi/4 (eight columns).
IRR_INLINE float irradianceCircleCosine(float f,float step) {
    float t=f*(1-f),s=step*step;
    return 1+t*s*(-.5f+s*((1-3*t)/24.0f
        +s*(-(1-5*t+5*t*t)/720.0f+s*(1-7*t+14*t*t-7*t*t*t)/40320.0f)));
}
IRR_INLINE float irradianceCircleSine(float f,float step) {
    float t=f*(1-f),s=step*step;
    return t*(1-2*f)*s*step*(-1.0f/6.0f+s*((1-2*t)/120.0f
        -s*(1-4*t+3*t*t)/5040.0f));
}
#undef IRR_INLINE
#if defined(__cplusplus) && !defined(__METAL_VERSION__)
} // namespace ovr::detail
#endif
#endif
