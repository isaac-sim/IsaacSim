// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "reflection_layout.glsl"
#ifndef OVR_REFLECTION_SET
#define OVR_REFLECTION_SET 0
#endif
#ifndef OVR_REFLECTION_BINDING
#define OVR_REFLECTION_BINDING 0
#endif
#ifdef OVR_REFLECTION_READONLY
layout(set=OVR_REFLECTION_SET,binding=OVR_REFLECTION_BINDING,std430) readonly
#else
layout(set=OVR_REFLECTION_SET,binding=OVR_REFLECTION_BINDING,std430)
#endif
buffer ReflectionBuffer { uint reflectionWords[]; };
// Immutable pipeline/resource choice, shared by shading, trace and display.
layout(constant_id=510) const uint reflectionWordStride=8u;
// A mirror guide is eight words. Sampled lobes append F0, geometric normal
// and half-precision directional albedo/AO/coat; no extra storage in mirror mode.
ReflectionGuide reflectionRead(uint at) {
    uint p=at*reflectionWordStride;
    return ReflectionGuide(reflectionWords[p],reflectionWords[p+1],reflectionWords[p+2],reflectionWords[p+3],
        reflectionWords[p+4],reflectionWords[p+5],reflectionWords[p+6],reflectionWords[p+7]);
}
vec3 reflectionCoatResponse(uint word){return reflectionUnpack(word);}
#ifndef OVR_REFLECTION_READONLY
void reflectionWriteShading(uint at,ReflectionGuide value) {
    uint p=at*reflectionWordStride;
    reflectionWords[p]=value.normal;reflectionWords[p+1]=value.roughness;
    reflectionWords[p+2]=value.baseWeight;reflectionWords[p+3]=value.coatWeight;
    reflectionWords[p+4]=value.baseFallback;reflectionWords[p+5]=value.coatFallback;
    // Classification owns result initialization; shade only its six inputs.
}
void reflectionWriteResult(uint at,uint rg,uint bFlags) {
    uint p=at*reflectionWordStride;
    reflectionWords[p+6]=rg;reflectionWords[p+7]=bFlags;
}
void reflectionClearEligibility(uint at) {
    // Classification clears results for every current opaque identity before
    // display consumes them. Unlit/early-exit shading only needs this sentinel.
    reflectionWords[at*reflectionWordStride+1u]=packHalf2x16(vec2(-1));
}
void reflectionWriteMaterial(uint at,vec3 f0,vec3 geometric,float albedo,float ao,float coat) {
    if(reflectionWordStride<=8u)return;
    uint p=at*reflectionWordStride+8u;
    reflectionWords[p]=reflectionPack(f0);
    reflectionWords[p+1]=packSnorm2x16(reflectionOct(geometric));
    reflectionWords[p+2]=packHalf2x16(vec2(albedo,ao));
    reflectionWords[p+3]=packHalf2x16(vec2(coat,0));
}
#endif
