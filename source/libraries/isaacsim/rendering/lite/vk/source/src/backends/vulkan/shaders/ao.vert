#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
// The same position arithmetic as mesh.vert and depth.vert: the WebGPU depth prepass also writes these normals, and
// the colour pass's depth test against it relies on identical positions.
invariant gl_Position;
#ifdef OVR_REGIONAL_GEOMETRY
#include "geometry/regional_vertex.glsl"
#else
layout(location=0) in vec3 position;
layout(location=2) in mat4 instanceTransform;
layout(location=7) in vec3 normal;
layout(location=6) in vec4 instanceTint;
layout(location=10) in vec2 uv;
layout(location=13) in vec4 instanceFactors;
layout(location=14) in ivec4 instanceExtraTextures;
#endif
layout(location=0) out vec3 worldNormal;
layout(location=1) out vec2 texcoord;
layout(location=2) flat out vec3 opacityParams;
layout(location=3) flat out ivec2 opacityMap;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
#ifdef OVR_REGIONAL_GEOMETRY
    uvec4 regional;
#endif
} camera;
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
layout(location=12,component=2) flat out int materialInstance;
#endif

void main() {
#ifdef OVR_REGIONAL_GEOMETRY
    RegionalAddress address=regionalRasterAddress(uint(gl_VertexIndex),uint(gl_InstanceIndex),camera.regional.w);
    SurfaceInstance instance=regionalInstance(address.instance);
    vec3 position=regionalPosition(address,camera.regional.z!=0u);
    vec3 normal=regionalNormal(address,camera.regional.y,camera.regional.z!=0u);
    vec2 uv=regionalUv(address,camera.regional.y,camera.regional.z!=0u);
    mat4 instanceTransform=instance.transform;
    vec4 instanceTint=instance.tint,instanceFactors=instance.factors;
    ivec4 instanceExtraTextures=instance.extraTextures;
#endif
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
    materialInstance=gl_InstanceIndex;
#endif

    vec4 world=instanceTransform*vec4(position,1);
    gl_Position=camera.viewProjection*world;
    mat3 model=mat3(instanceTransform);
    worldNormal=abs(determinant(model))>1e-12 ? transpose(inverse(model))*normal : vec3(0);
    texcoord=uv;
    opacityParams=vec3(instanceFactors.yz,instanceTint.a);
    opacityMap=instanceExtraTextures.zw;
}
