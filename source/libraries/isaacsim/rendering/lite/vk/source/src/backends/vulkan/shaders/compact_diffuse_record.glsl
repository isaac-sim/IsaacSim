// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// A task's pixel key is dead after integration. Reuse both words for three
// signed floats with 8 exponent and 12 mantissa bits each. This halves the
// record stride without half-float's HDR clamp or a shared RGB exponent.
// Normal values round to nearest/even; the largest finite bin stays finite.
uint diffuseFloat21(float value) {
    uint bits=floatBitsToUint(value),magnitude=bits&0x7fffffffu;
    uint encoded=magnitude>=0x7f800000u
        ?(magnitude==0x7f800000u?0xff000u:0xff800u)
        :min((magnitude+0x3ffu+((magnitude>>11)&1u))>>11,0xfefffu);
    return encoded|((bits>>11)&0x100000u);
}
uvec2 packDiffuseIrradiance(vec3 value) {
    uvec3 encoded=uvec3(diffuseFloat21(value.x),diffuseFloat21(value.y),diffuseFloat21(value.z));
    return uvec2(encoded.x|(encoded.y<<21),(encoded.y>>11)|(encoded.z<<10));
}
vec3 unpackDiffuseIrradiance(uvec2 value) {
    uvec3 encoded=uvec3(value.x&0x1fffffu,
        (value.x>>21)|((value.y&0x3ffu)<<11),(value.y>>10)&0x1fffffu);
    return uintBitsToFloat(encoded<<11);
}
