// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Diffuse irradiance history. The compact evaluator's irradiance has no
// visibility term: it depends only on the surface position, its normal and
// the light set, so a value evaluated at a nearby point with the same normal
// stays valid while lights are unchanged (CompactDiffuse invalidates history
// on any light or lighting change). Reuse is bounded by the distance to the
// point where the value was actually evaluated, so repeated reuse never
// drifts. Requires compact_diffuse_inputs.glsl and compact_diffuse_control.glsl.
const uint kHistoryWork=0x40000000u;
const uint kNoSource=0xffffffffu;
// Nearest previous-frame texel of a current camera-relative position, or -1.
ivec2 historyTexel(vec3 p,ivec2 size) {
    vec4 clip=control.previousViewProjection*vec4(p+control.eyeDelta.xyz,1);
    if(!(clip.w>0))return ivec2(-1);
    vec2 ndc=clip.xy/clip.w;
    ndc.y=-ndc.y;
    vec2 texel=floor((ndc*.5+.5)*vec2(size));
    if(any(lessThan(texel,vec2(0))) || any(greaterThanEqual(texel,vec2(size))))return ivec2(-1);
    return ivec2(texel);
}
bool historyMatch(vec3 p,vec2 normal,float footprint,ivec2 size,out uvec2 value,out uvec4 source) {
    value=uvec2(0);source=uvec4(kNoSource);
    ivec2 h=historyTexel(p,size);
    if(h.x<0)return false;
    uvec4 stored=imageLoad(historySource,h);
    if(stored.x==kNoSource)return false;
    vec3 evaluated=uintBitsToFloat(stored.xyz)-control.eyeDelta.xyz;
    if(any(greaterThan(abs(unpackSnorm2x16(stored.w)-normal),vec2(1.5/32767.))) ||
       !(distance(evaluated,p)<=control.eyeDelta.w*footprint))
        return false;
    value=imageLoad(historyIrradiance,h).xy;
    // Re-express the evaluated point relative to this frame's eye.
    source=uvec4(floatBitsToUint(evaluated),stored.w);
    return true;
}
