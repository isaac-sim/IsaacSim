// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Scaled half-float RGB plus an integral base-2 exponent. Retains HDR range
// beyond half's 65504 ceiling without clipping radiance before composition.
// Exponent is exact in FP16 over the finite FP32 input range. RGB precision is
// still half precision; neighbors must be decoded before reconstruction.
vec4 encodeDirectRadiance(vec3 value) {
    float peak=max(max(value.x,value.y),value.z);
    if(peak<=0) return vec4(0);
    int exponent;
    frexp(peak,exponent);
    exponent-=15;
    return vec4(ldexp(value,ivec3(-exponent)),float(exponent));
}
vec3 decodeDirectRadiance(vec4 value) {
    // Half rounding at the largest finite FP32 value can round up to infinity.
    return min(ldexp(value.rgb,ivec3(int(value.a))),vec3(uintBitsToFloat(0x7f7fffffu)));
}
#ifdef OVR_DIRECT_LIGHT_READ
layout(set=6,binding=0) uniform sampler2D directDiffuseSignal;
layout(set=6,binding=1) uniform sampler2D directSpecularSignal;
#endif
