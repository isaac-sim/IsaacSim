// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_MATERIAL_TEXTURES_DECLARED
layout(set=1,binding=3) uniform sampler2D textures[];
#endif
#include "sparse_udim.glsl"
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
#ifndef OVR_MATERIAL_INSTANCE_ID
#ifndef OVR_SURFACE_RESOLVE
layout(location=12,component=2) flat in int materialInstance;
#endif
#define OVR_MATERIAL_INSTANCE_ID materialInstance
#endif
uint ovrMaterialInstance() {return uint(OVR_MATERIAL_INSTANCE_ID);}
#endif
#if defined(OVR_COMMON_MATERIAL_RECORDS) && !defined(OVR_MATERIAL_PROGRAM)
#include "common_material.glsl"
#endif
#ifdef OVR_COMMON_MATERIAL_RECORD_SOURCE
OvrCommonCoordinates ovrFragmentCoordinates(vec2 uv) {
#ifdef OVR_SURFACE_RESOLVE
    return ovrCommonCoordinates(uv,materialUvDx,materialUvDy);
#else
    return ovrCommonCoordinates(uv,dFdxFine(uv),dFdyFine(uv));
#endif
}
#ifdef OVR_MATERIAL_PROGRAM
OvrCommonCoordinates ovrMaterialCoordinates(vec2 uv) {
    OvrCommonCoordinates result=ovrFragmentCoordinates(uv);
#ifdef OVR_SURFACE_RESOLVE
    result.dx*=ovrMaterialUvScale();result.dy*=ovrMaterialUvScale();
#endif
    return result;
}
#endif
#endif
// Fix the material footprint across forward, coverage and reconstructed paths.
#ifndef OVR_MATERIAL_SAMPLE
#define OVR_MATERIAL_SAMPLE(index,uv) ovrSampleGrad(index,uv,dFdxFine(uv),dFdyFine(uv),vec4(0))
#endif
#ifdef OVR_MATERIAL_PROGRAM
// Supplied by the backend for the current draw/visible material record.
uint ovrMaterialArgumentBase();
vec2 ovrMaterialUv(vec2 uv);
#ifdef OVR_RASTER_MATERIAL_DISPATCH
uint ovrMaterialClass();
bool ovrRasterHasProgram(uint classId);
vec3 ovrRasterDispatchColor(vec2 uv,uint base,uint classId);
float ovrRasterDispatchOpacity(vec2 uv,uint base,uint classId);
#else
vec3 ovrDiffuseColor(vec2 uv,uint baseWord);
float ovrDiffuseOpacity(vec2 uv,uint baseWord);
#endif
#endif
vec3 materialBaseColor(vec2 uv,int textureIndex) {
#if defined(OVR_MATERIAL_PROGRAM) && defined(OVR_RASTER_MATERIAL_DISPATCH)
    uint classId=ovrMaterialClass();
    return ovrRasterHasProgram(classId)
        ? ovrRasterDispatchColor(ovrMaterialUv(uv),ovrMaterialArgumentBase(),classId)
        : textureIndex>=0 ? OVR_MATERIAL_SAMPLE(textureIndex,uv).rgb : vec3(1);
#elif defined(OVR_MATERIAL_PROGRAM) && !defined(OVR_STANDARD_MATERIAL)
    return ovrDiffuseColor(ovrMaterialUv(uv),ovrMaterialArgumentBase());
#else
#ifdef OVR_COMMON_MATERIAL_BINDINGS
    OvrCommonMaterial material=ovrCommonMaterialAt(ovrMaterialInstance());
    if(material.kind!=OVR_MATERIAL_INSTANCE_FALLBACK)
        return ovrCommonBaseColor(ovrFragmentCoordinates(uv),material);
#endif
    return textureIndex>=0 ? OVR_MATERIAL_SAMPLE(textureIndex,uv).rgb : vec3(1);
#endif
}
layout(constant_id=0) const bool evaluateOpacity = true;
#ifdef OVR_DEFER_OPACITY_DISCARD
bool materialCovered=true;
#endif
// x: scalar opacity, y: binary cutoff (zero blends), z: base/tint alpha.
float materialAlpha(vec2 uv, vec3 params, ivec2 map) {
#if defined(OVR_MATERIAL_PROGRAM) && defined(OVR_RASTER_MATERIAL_DISPATCH)
    uint classId=ovrMaterialClass();
    float sampled=ovrRasterHasProgram(classId)
        ? ovrRasterDispatchOpacity(ovrMaterialUv(uv),ovrMaterialArgumentBase(),classId)
        : map.x>=0 ? OVR_MATERIAL_SAMPLE(map.x,uv)[map.y] : 1;
#elif defined(OVR_MATERIAL_PROGRAM) && !defined(OVR_STANDARD_MATERIAL)
    // Program bindings, not legacy texture indices, determine coverage.
    float sampled = ovrDiffuseOpacity(ovrMaterialUv(uv),ovrMaterialArgumentBase());
#else
    if(!evaluateOpacity) return 1;
#ifdef OVR_COMMON_MATERIAL_BINDINGS
    OvrCommonMaterial material=ovrCommonMaterialAt(ovrMaterialInstance());
    float sampled=material.kind!=OVR_MATERIAL_INSTANCE_FALLBACK
        ? ovrCommonOpacity(ovrFragmentCoordinates(uv),material) : map.x >= 0
#else
    float sampled=map.x >= 0
#endif
        ? OVR_MATERIAL_SAMPLE(map.x,uv)[map.y] : 1;
#endif
    float coverage = params.x * sampled;
#ifndef OVR_SURFACE_RESOLVE
    // The identity pass already established coverage. Reconstructed texture
    // gradients must never discard its winner and leave a hole in the resolve.
    bool covered=params.z>0 && coverage>0 && (params.y<=0 || coverage>=params.y);
#ifdef OVR_DEFER_OPACITY_DISCARD
    materialCovered=covered;
#else
    if(!covered) discard;
#endif
#endif
    return clamp(params.z * coverage, 0, 1);
}
