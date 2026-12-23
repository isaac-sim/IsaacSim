#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
#include "../../../../include/ovr/detail/surface_identity_layout.h"
#ifdef OVR_REGIONAL_GEOMETRY
#include "geometry/regional_vertex.glsl"
#ifndef OVR_REGIONAL_PROVOKING
layout(set=4,binding=12,std430) readonly buffer RegionalPassData { uint regionalPassData[]; };
layout(location=4) flat out uint regionalTriangleOffset;
#endif
#endif
// Direct and indirect variants must rasterize the same position expression.
invariant gl_Position;
#ifndef OVR_REGIONAL_GEOMETRY
layout(location=0) in vec3 position;
layout(location=2) in mat4 instanceTransform;
#if !defined(OVR_ID_OPAQUE) || defined(OVR_MATERIAL_INSTANCE_BINDINGS)
layout(location=6) in vec4 instanceTint;
layout(location=10) in vec2 uv;
layout(location=13) in vec4 instanceFactors;
layout(location=14) in ivec4 instanceExtraTextures;
#endif
#endif
#ifdef OVR_ID_AO
layout(location=7) in vec3 normal;
layout(location=6) out vec3 worldNormal;
#endif
layout(location=0) flat out uvec2 identity;
layout(location=1) out vec2 texcoord;
layout(location=2) flat out vec3 opacityParams;
layout(location=3) flat out ivec2 opacityMap;
layout(location=5) flat out uint rasterReflection;
layout(push_constant) uniform Camera {
    mat4 viewProjection; uint firstIndex;
#ifdef OVR_REGIONAL_GEOMETRY
    uint workCapacity,vertexCount,rasterControl;
#else
    layout(offset=OVR_RASTER_CONTROL_OFFSET) uint rasterControl;
#endif
} camera;
#if defined(OVR_GPU_CAMERA_CULL) && !defined(OVR_REGIONAL_GEOMETRY)
layout(set=0,binding=2,std430) readonly buffer Commands { uint commands[]; };
#endif
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
layout(location=12,component=2) flat out int materialInstance;
#endif

void main() {
#ifdef OVR_REGIONAL_GEOMETRY
#ifdef OVR_REGIONAL_IMMUTABLE
#ifdef OVR_REGIONAL_PROVOKING
    RegionalAddress address=regionalProvokingAddress(uint(gl_VertexIndex),uint(gl_InstanceIndex));
#else
    RegionalAddress address=regionalAddress(uint(gl_VertexIndex),uint(gl_InstanceIndex));
#endif
#else
    uint work=uint(gl_VertexIndex)>>7u;
    RegionalAddress address=regionalAddress(uint(gl_VertexIndex),camera.workCapacity);
#endif
    SurfaceInstance instance=regionalInstance(address.instance);
    bool splitVertices=(camera.rasterControl&OVR_RASTER_SPLIT_VERTICES_BIT)!=0u;
    vec3 position=regionalPosition(address,splitVertices);
    mat4 instanceTransform=instance.transform;
    vec2 uv=regionalUv(address,camera.vertexCount,splitVertices);
    vec4 instanceTint=instance.tint,instanceFactors=instance.factors;
    ivec4 instanceExtraTextures=instance.extraTextures;
    uint sourceInstance=address.instance;
#else
    uint sourceInstance=uint(gl_InstanceIndex);
#endif
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
    materialInstance=int(sourceInstance);
#endif

    vec4 world=instanceTransform*vec4(position,1);
#ifdef OVR_ID_AO
    // Match ao.vert, including the singular transform fallback.
    mat3 model=mat3(instanceTransform);
    worldNormal=abs(determinant(model))>1e-12 ? transpose(inverse(model))*normal : vec3(0);
#endif
    rasterReflection=(camera.rasterControl&OVR_RASTER_CORRECT_REFLECTION_BIT)!=0u &&
                     determinant(mat3(instanceTransform))<0 ? 1u : 0u;
    gl_Position=camera.viewProjection*world;
#ifdef OVR_REGIONAL_GEOMETRY
#ifdef OVR_REGIONAL_PROVOKING
    // Vulkan triangle lists use the first vertex as provoking vertex. Its low
    // seven bits are the local triangle; no fragment PrimitiveId is needed.
    identity=uvec2(0x80000000u|(address.cluster<<7u)|(uint(gl_VertexIndex)&127u),sourceInstance);
#else
    identity=uvec2(address.cluster<<7u,sourceInstance);
#ifdef OVR_REGIONAL_IMMUTABLE
    // Published pages and source instances are independent of selected-work
    // reservation order. Merged draws can cross several padded cluster pages.
    uint first=regionalPassData[(camera.firstIndex+uint(gl_DrawID))*5u+2u];
    regionalTriangleOffset=(regionalClusters[address.cluster].ancestry.z-first)/3u;
#else
    regionalTriangleOffset=regionalPassData[regionalPassData[camera.firstIndex*8u+7u]+work]/3u;
#endif
#endif
#elif defined(OVR_GPU_CAMERA_CULL)
    identity=uvec2(commands[(camera.firstIndex+uint(gl_DrawID))*5u+2u],gl_InstanceIndex);
#else
    identity=uvec2(camera.firstIndex,gl_InstanceIndex);
#endif
#if defined(OVR_ID_OPAQUE) && !defined(OVR_MATERIAL_INSTANCE_BINDINGS)
    texcoord=vec2(0); opacityParams=vec3(1,0,1); opacityMap=ivec2(-1,0);
#else
    texcoord=uv;
    opacityParams=vec3(instanceFactors.yz,instanceTint.a);
    opacityMap=instanceExtraTextures.zw;
#endif
}
