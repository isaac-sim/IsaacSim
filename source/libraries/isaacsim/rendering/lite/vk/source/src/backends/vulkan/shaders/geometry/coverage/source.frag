// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#version 460
#extension GL_GOOGLE_include_directive:require
#extension GL_EXT_nonuniform_qualifier:require
layout(location=0)in vec3 vertexColor;
layout(location=1)in vec3 worldPosition;
layout(location=2)in vec3 derivativePosition;
layout(location=3)in vec2 texcoord;
layout(location=4)flat in vec3 opacityParams;
layout(location=5)flat in ivec2 opacityMap;
layout(location=6)flat in int baseTexture;
layout(location=7)flat in uvec2 face;
layout(location=0)out vec4 color;
layout(location=1)out vec4 linearSceneColor;
#define OVR_DEFER_OPACITY_DISCARD
#include "../../opacity.glsl"
#include "../../lighting.glsl"
#include "../../../../../shaders/cluster.h"
const float PI=3.141592653589793;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float squared=dot(value,value);return squared>1e-20?value*inversesqrt(squared):fallback;
}
#define OVR_AREA_DIFFUSE_ONLY
#include "../../../../../shaders/area_light.h"
#include "../../../../../shaders/diffuse_light.h"
layout(set=0,binding=8,std430)readonly buffer LightData {LightRecord lights[];};
layout(set=0,binding=9,std430)readonly buffer Counts {uint counts[];};
layout(set=0,binding=10,std430)readonly buffer Indices {uint indices[];};
layout(set=0,binding=11,std140)uniform Parameters {ClusterParams clusters;};
#define OVR_PIXEL_COORD gl_FragCoord
#define OVR_HDR_SCENE_COLOR
void captureLinearColor(vec3 value,float alpha) {linearSceneColor=vec4(clamp(value,vec3(0),vec3(65504)),alpha);}
#define OVR_COVERAGE_CLUSTER_LIST
#include "../../minimal_diffuse.glsl"
void main() {
    float alpha=materialAlpha(texcoord,opacityParams,opacityMap);
    vec3 albedo=vertexColor*materialBaseColor(texcoord,baseTexture);
    vec3 N=safeNormalize(cross(dFdxFine(derivativePosition),dFdyFine(derivativePosition)),vec3(0,0,1));
    if(dot(N,lighting.eye.xyz-worldPosition)<0)N=-N;
    // Keep helper invocations through gradients and material sampling.
    if(!materialCovered || (face.x!=0u && gl_FrontFacing==(face.y!=0u)))discard;
    color=vec4(minimalDiffuse(N,max(albedo,vec3(0))),alpha);
    linearSceneColor.a=alpha;
}
