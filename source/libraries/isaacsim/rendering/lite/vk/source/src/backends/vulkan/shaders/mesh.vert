#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
#include "../../../../include/ovr/detail/surface_identity_layout.h"
// Match surface-ID and depth coverage across separately compiled passes.
invariant gl_Position;
#ifdef OVR_REGIONAL_GEOMETRY
#include "geometry/regional_vertex.glsl"
#else
layout(location=0) in vec3 position;
#ifndef OVR_PULL_DIFFUSE_GEOMETRY
layout(location=1) in vec3 color;
#endif
#ifdef OVR_PULL_INSTANCE_TRANSFORM
#include "../../../../include/ovr/detail/diffuse_vertex_layout.h"
layout(set=0,binding=OVR_DIFFUSE_INSTANCE_TRANSFORMS_BINDING,std430) readonly buffer DiffuseInstanceTransforms {
    mat4 diffuseInstanceTransforms[];
};
#ifdef OVR_PULL_DIFFUSE_GEOMETRY
layout(set=0,binding=OVR_DIFFUSE_GEOMETRY_BINDING,std430) readonly buffer DiffuseGeometry {
    float diffuseVertexWords[];
};
#endif
#else
layout(location=2) in mat4 instanceTransform;
#endif
layout(location=6) in vec4 instanceTint;
#ifndef OVR_PULL_DIFFUSE_GEOMETRY
layout(location=7) in vec3 normal;
#endif
layout(location=8) in vec4 instanceSurface;
layout(location=9) in vec4 instanceEmission;
#ifndef OVR_PULL_DIFFUSE_GEOMETRY
layout(location=10) in vec2 uv;
#endif
layout(location=11) in ivec4 instanceTextures;
layout(location=12) in vec4 instanceTextureParams;
layout(location=13) in vec4 instanceFactors;
layout(location=14) in ivec4 instanceExtraTextures;
layout(location=15) in vec4 instancePbr;
#endif
layout(location=13) flat out vec4 pbr;
layout(location=14) flat out float normalMipVariance;
layout(location=15) out vec3 derivativePosition;
// The instance-buffer index: the GI receiver cache keys by it, and the visibility receiver prepass records it so
// area-shadow denoising can follow moving receivers (visibility_receiver.frag).
layout(location=16) flat out uint receiverInstance;
layout(location=0) out vec3 vertexColor;
layout(location=1) out vec3 worldPosition;
layout(location=2) out vec3 worldNormal;
layout(location=3) flat out vec4 surface;
layout(location=4) flat out vec4 emission;
layout(location=5) out vec2 texcoord;
layout(location=6) flat out ivec4 textureIndices;
layout(location=7) flat out vec4 textureParams;
layout(location=8) flat out float materialOcclusion;
layout(location=9) flat out int occlusionTexture;
layout(location=10) flat out int emissiveTexture;
layout(location=11) flat out vec3 opacityParams;
layout(location=12) flat out ivec2 opacityMap;
layout(location=12,component=3) flat out int rasterReflection;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
#ifdef OVR_REGIONAL_GEOMETRY
    uvec4 regional; // selected-work capacity, source vertex count, split layout, raster control
#else
#ifdef OVR_PULL_DIFFUSE_GEOMETRY
    layout(offset=OVR_DIFFUSE_GEOMETRY_COUNT_OFFSET) uint vertexCount;
    layout(offset=OVR_DIFFUSE_GEOMETRY_LAYOUT_OFFSET) uint splitVertices;
#endif
    layout(offset=OVR_RASTER_CONTROL_OFFSET) uint rasterControl;
#endif
} camera;
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
layout(location=12,component=2) flat out int materialInstance;
#endif

void main() {
#ifdef OVR_REGIONAL_GEOMETRY
#ifdef OVR_REGIONAL_IMMUTABLE
    RegionalAddress address=regionalRasterAddress(uint(gl_VertexIndex),uint(gl_InstanceIndex),camera.regional.w);
#else
    RegionalAddress address=regionalAddress(uint(gl_VertexIndex),camera.regional.x);
#endif
    SurfaceInstance instance=regionalInstance(address.instance);
    vec3 position=regionalPosition(address,camera.regional.z!=0u);
    vec3 color=regionalColor(address,camera.regional.y,camera.regional.z!=0u);
    vec3 normal=regionalNormal(address,camera.regional.y,camera.regional.z!=0u);
    vec2 uv=regionalUv(address,camera.regional.y,camera.regional.z!=0u);
    mat4 instanceTransform=instance.transform;
    vec4 instanceTint=instance.tint,instanceSurface=instance.surface,instanceEmission=instance.emission;
    ivec4 instanceTextures=instance.textures,instanceExtraTextures=instance.extraTextures;
    vec4 instanceTextureParams=instance.textureParams,instanceFactors=instance.factors,instancePbr=instance.pbr;
    uint sourceInstance=address.instance;
#else
    uint sourceInstance=uint(gl_InstanceIndex);
#ifdef OVR_PULL_INSTANCE_TRANSFORM
    // Same resident matrix and index as the instance-rate attributes. Keep the
    // position expression below unchanged across separately compiled passes.
    mat4 instanceTransform=diffuseInstanceTransforms[sourceInstance];
#endif
#ifdef OVR_PULL_DIFFUSE_GEOMETRY
    // Indexed Vulkan draws include baseVertex in gl_VertexIndex. These are the
    // same float words as the ordinary split/interleaved vertex attributes.
    uint vertex=uint(gl_VertexIndex);
    uint colorOffset=camera.splitVertices!=0u
        ? camera.vertexCount*6u+vertex*5u : vertex*11u+3u;
    uint normalOffset=camera.splitVertices!=0u
        ? camera.vertexCount*3u+vertex*3u : vertex*11u+6u;
    uint uvOffset=camera.splitVertices!=0u ? colorOffset+3u : vertex*11u+9u;
    vec3 color=vec3(diffuseVertexWords[colorOffset],diffuseVertexWords[colorOffset+1u],
                    diffuseVertexWords[colorOffset+2u]);
    vec3 normal=vec3(diffuseVertexWords[normalOffset],diffuseVertexWords[normalOffset+1u],
                     diffuseVertexWords[normalOffset+2u]);
    vec2 uv=vec2(diffuseVertexWords[uvOffset],diffuseVertexWords[uvOffset+1u]);
#endif
#endif
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
    materialInstance=int(sourceInstance);
#endif

    receiverInstance=sourceInstance;
    vec4 world = instanceTransform * vec4(position, 1);
    gl_Position = camera.viewProjection * world;
    vertexColor = color * instanceTint.rgb;
    worldPosition = world.xyz;
    // Inverse transpose preserves normals under non-uniform model scale.
    mat3 model = mat3(instanceTransform);
    float modelDeterminant = determinant(model);
#ifdef OVR_REGIONAL_GEOMETRY
    uint rasterControl = camera.regional.w;
#else
    uint rasterControl = camera.rasterControl;
#endif
    rasterReflection = (rasterControl&OVR_RASTER_CORRECT_REFLECTION_BIT)!=0u &&
                       modelDeterminant<0 ? 1 : 0;
    // Differentiate the linear transform before adding the instance origin.
    derivativePosition = model * position;
    worldNormal = abs(modelDeterminant) > 1e-12 ? transpose(inverse(model)) * normal : vec3(0);
    pbr=instancePbr;
    normalMipVariance=instanceFactors.w;
    surface = instanceSurface;
    emission = instanceEmission;
    texcoord = uv;
    textureIndices = instanceTextures;
    textureParams = instanceTextureParams;
    materialOcclusion = instanceFactors.x;
    occlusionTexture = instanceExtraTextures.x;
    emissiveTexture = instanceExtraTextures.y;
    opacityParams = vec3(instanceFactors.yz, instanceTint.a);
    opacityMap = instanceExtraTextures.zw;
}
