#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#include "opacity.glsl"
#include "lighting.glsl"
layout(location=1) in vec3 worldPosition;
layout(location=15) in vec3 derivativePosition;
layout(location=2) in vec3 worldNormal;
layout(location=5) in vec2 texcoord;
layout(location=11) flat in vec3 opacityParams;
layout(location=12) flat in ivec2 opacityMap;
layout(location=16) flat in uint receiverInstance;
layout(location=0) out vec4 position;
layout(location=1) out vec4 normal;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20 ? value*inversesqrt(magnitude) : fallback;
}
void main() {
    float farDepth=gl_FragCoord.z-.5*fwidth(gl_FragCoord.z)-1e-5;
    materialAlpha(texcoord,opacityParams,opacityMap);
    vec3 geometric=cross(dFdx(derivativePosition),dFdy(derivativePosition));
    vec3 N=safeNormalize(worldNormal,safeNormalize(geometric,vec3(0,0,1)));
    vec3 V=safeNormalize(lighting.eye.xyz-worldPosition,N);
    vec3 receiver=safeNormalize(geometric,N);
    if(dot(receiver,V)<0)receiver=-receiver;
    // W > 0 marks a receiver; 2 + the instance-buffer index lets area-shadow denoising follow it when it moves
    // (area_shadow_temporal.comp; other receiver writers store 1, an unknown instance).
    position=vec4(worldPosition,2+float(receiverInstance));
    // Depth is affine over a rasterized triangle. Bound every possible MSAA
    // location in this pixel, retaining a guard for float interpolation error.
    // XYZ remains the visibility normal; the unused W carries this far bound.
    normal=vec4(receiver,farDepth);
}
