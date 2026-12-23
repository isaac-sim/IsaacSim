#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Selection queries: depth.vert's position and cutout varyings, plus the instance and the query's draw ordinal,
// which the camera record's rasterControl word carries.
#extension GL_GOOGLE_include_directive : require
#include "../../../../include/ovr/detail/surface_identity_layout.h"
invariant gl_Position;
layout(location=0) in vec3 position;
layout(location=2) in mat4 instanceTransform;
layout(location=6) in vec4 instanceTint;
layout(location=10) in vec2 uv;
layout(location=13) in vec4 instanceFactors;
layout(location=14) in ivec4 instanceExtraTextures;
layout(location=1) out vec2 texcoord;
layout(location=2) flat out vec3 opacityParams;
layout(location=3) flat out ivec2 opacityMap;
layout(location=4) flat out uvec2 identity;
layout(set=2,binding=0,std140) uniform Camera {
    mat4 viewProjection;
    layout(offset=OVR_RASTER_CONTROL_OFFSET) uint rasterControl;
} camera;

void main() {
    vec4 world = instanceTransform * vec4(position, 1);
    gl_Position = camera.viewProjection * world;
    texcoord = uv;
    opacityParams = vec3(instanceFactors.yz, instanceTint.a);
    opacityMap = instanceExtraTextures.zw;
    identity = uvec2(uint(gl_InstanceIndex), camera.rasterControl);
}
