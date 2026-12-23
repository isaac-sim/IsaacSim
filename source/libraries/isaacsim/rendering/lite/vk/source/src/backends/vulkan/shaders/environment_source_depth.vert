#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
#define OVR_FIELD_COMPUTE
#include "environment_field.glsl"
#define OVR_ENVIRONMENT_MATRIX_ONLY
#include "environment_sampling.glsl"
layout(location=0) in vec3 position;
layout(location=2) in mat4 instanceTransform;
layout(location=6) in vec4 instanceTint;
layout(location=10) in vec2 uv;
layout(location=13) in vec4 instanceFactors;
layout(location=14) in ivec4 instanceExtraTextures;
layout(location=1) out vec2 texcoord;
layout(location=2) flat out vec3 opacityParams;
layout(location=3) flat out ivec2 opacityMap;
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
layout(location=12,component=2) flat out int materialInstance;
#endif
layout(push_constant) uniform SourceView { layout(offset=64) uint layer; } source;
void main() {
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
    materialInstance=gl_InstanceIndex;
#endif
    // Rebase the transform before multiplying vertices, as in native captures.
    mat4 model=instanceTransform;
    for(int c=0;c<4;++c) model[c].xyz-=field.origin.xyz*model[c].w;
    gl_Position=environmentSourceMatrix(source.layer)*(model*vec4(position,1));
    texcoord=uv;
    opacityParams=vec3(instanceFactors.yz,instanceTint.a);
    opacityMap=instanceExtraTextures.zw;
}
