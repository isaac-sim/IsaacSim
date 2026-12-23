#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// The Vulkan mesh.vert instance-attribute path. WebGPU allows 16 inter-stage
// locations and no component packing, so scalar and paired flat outputs share
// vectors; mesh.frag unpacks them. Everything else matches the Vulkan source.
#extension GL_GOOGLE_include_directive : require
#include "../../../../include/ovr/detail/surface_identity_layout.h"
invariant gl_Position;
layout(location=0) in vec3 position;
layout(location=1) in vec3 color;
layout(location=2) in mat4 instanceTransform;
layout(location=6) in vec4 instanceTint;
layout(location=7) in vec3 normal;
layout(location=8) in vec4 instanceSurface;
layout(location=9) in vec4 instanceEmission;
layout(location=10) in vec2 uv;
layout(location=11) in ivec4 instanceTextures;
layout(location=12) in vec4 instanceTextureParams;
layout(location=13) in vec4 instanceFactors;
layout(location=14) in ivec4 instanceExtraTextures;
layout(location=15) in vec4 instancePbr;
layout(location=0) out vec3 vertexColor;
layout(location=1) out vec3 worldPosition;
layout(location=2) out vec3 worldNormal;
layout(location=3) flat out vec4 surface;
layout(location=4) flat out vec4 emission;
layout(location=5) out vec2 texcoord;
layout(location=6) flat out ivec4 textureIndices;
layout(location=7) flat out vec4 textureParams;
layout(location=8) flat out vec2 occlusionFactors; // material occlusion, normal mip variance
layout(location=9) flat out ivec2 extraTextures;   // occlusion, emissive
layout(location=11) flat out vec3 opacityParams;
layout(location=12) flat out ivec3 opacityMap;     // texture, channel, raster reflection
layout(location=13) flat out vec4 pbr;
layout(location=15) out vec3 derivativePosition;
// The Vulkan push-constant block; WebGPU binds it as a dynamic-offset uniform.
layout(set=2,binding=0,std140) uniform Camera {
    mat4 viewProjection;
    layout(offset=OVR_RASTER_CONTROL_OFFSET) uint rasterControl;
} camera;

void main() {
    vec4 world = instanceTransform * vec4(position, 1);
    gl_Position = camera.viewProjection * world;
    vertexColor = color * instanceTint.rgb;
    worldPosition = world.xyz;
    // Inverse transpose preserves normals under non-uniform model scale.
    mat3 model = mat3(instanceTransform);
    float modelDeterminant = determinant(model);
    int rasterReflection = (camera.rasterControl&OVR_RASTER_CORRECT_REFLECTION_BIT)!=0u &&
                           modelDeterminant<0 ? 1 : 0;
    // Differentiate the linear transform before adding the instance origin.
    derivativePosition = model * position;
    worldNormal = abs(modelDeterminant) > 1e-12 ? transpose(inverse(model)) * normal : vec3(0);
    pbr = instancePbr;
    surface = instanceSurface;
    emission = instanceEmission;
    texcoord = uv;
    textureIndices = instanceTextures;
    textureParams = instanceTextureParams;
    occlusionFactors = vec2(instanceFactors.x, instanceFactors.w);
    extraTextures = instanceExtraTextures.xy;
    opacityParams = vec3(instanceFactors.yz, instanceTint.a);
    opacityMap = ivec3(instanceExtraTextures.zw, rasterReflection);
}
