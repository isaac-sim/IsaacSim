#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
layout(location=0) out vec4 color;
layout(set=1,binding=0) uniform sampler2D materialBase;
layout(set=1,binding=1) uniform sampler2D materialNormal;
layout(set=1,binding=2) uniform sampler2D materialDepth;
#define OVR_PIXEL_COORD gl_FragCoord
#include "lighting.glsl"
const float PI=3.141592653589793;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20?value*inversesqrt(magnitude):fallback;
}
#include "../../../shaders/cluster.h"
#define OVR_AREA_DIFFUSE_ONLY
#include "../../../shaders/area_light.h"
#include "../../../shaders/diffuse_light.h"
layout(set=0,binding=8,std430) readonly buffer LightData { LightRecord lights[]; };
layout(set=0,binding=9,std430) readonly buffer Counts { uint counts[]; };
layout(set=0,binding=10,std430) readonly buffer Indices { uint indices[]; };
layout(set=0,binding=11,std140) uniform Parameters { ClusterParams clusters; };
vec3 worldPosition;
#include "minimal_diffuse.glsl"
vec3 decodeNormal(vec2 encoded) {
    vec3 normal=vec3(encoded,1-abs(encoded.x)-abs(encoded.y));
    normal.xy+=mix(vec2(1),vec2(-1),greaterThanEqual(normal.xy,vec2(0)))*max(-normal.z,0);
    return normalize(normal);
}
void main() {
    ivec2 pixel=ivec2(gl_FragCoord.xy);
    float depth=texelFetch(materialDepth,pixel,0).r;
    if(depth<=0) {color=lighting.background;return;}
    vec2 ndc=gl_FragCoord.xy/vec2(textureSize(materialDepth,0))*2-1;
    ndc.y=-ndc.y;
    vec4 relative=lighting.inverseViewProjection*vec4(ndc,depth,1);
    worldPosition=relative.xyz/relative.w+lighting.eye.xyz;
    vec4 base=texelFetch(materialBase,pixel,0);
    vec3 normal=decodeNormal(texelFetch(materialNormal,pixel,0).xy);
    color=vec4(minimalDiffuse(normal,base.rgb),base.a);
}
