#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

invariant gl_Position;
// Camera depth uses the same position arithmetic as mesh.vert, without the
// normal/material varyings. The fragment shares shadow.frag's cutout rule.
layout(location=0) in vec3 position;
layout(location=2) in mat4 instanceTransform;
layout(location=6) in vec4 instanceTint;
layout(location=10) in vec2 uv;
layout(location=13) in vec4 instanceFactors;
layout(location=14) in ivec4 instanceExtraTextures;
layout(location=1) out vec2 texcoord;
layout(location=2) flat out vec3 opacityParams;
layout(location=3) flat out ivec2 opacityMap;
layout(push_constant) uniform Camera { mat4 viewProjection; } camera;
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
layout(location=12,component=2) flat out int materialInstance;
#endif

void main() {
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
    materialInstance=gl_InstanceIndex;
#endif

    vec4 world = instanceTransform * vec4(position, 1);
    gl_Position = camera.viewProjection * world;
    texcoord = uv;
    opacityParams = vec3(instanceFactors.yz, instanceTint.a);
    opacityMap = instanceExtraTextures.zw;
}
