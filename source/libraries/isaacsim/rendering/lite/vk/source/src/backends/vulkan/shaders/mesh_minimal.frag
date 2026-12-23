#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
// Direct-MDL color pass for the three minimal modes. The general lighting
// shader is deliberately absent from this module, including on a cold driver.
layout(location=0) in vec3 vertexColor;
layout(location=1) in vec3 worldPosition;
layout(location=2) in vec3 worldNormal;
layout(location=3) flat in vec4 surface;
layout(location=4) flat in vec4 emission;
layout(location=5) in vec2 texcoord;
layout(location=6) flat in ivec4 textureIndices;
layout(location=11) flat in vec3 opacityParams;
layout(location=12) flat in ivec2 opacityMap;
layout(location=15) in vec3 derivativePosition;
layout(location=0) out vec4 color;
#define OVR_PIXEL_COORD gl_FragCoord
#define OVR_DEFER_OPACITY_DISCARD
#include "opacity.glsl"
#include "lighting.glsl"
const float PI=3.141592653589793;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20 ? value*inversesqrt(magnitude) : fallback;
}
#include "../../../shaders/cluster.h"
#define OVR_AREA_DIFFUSE_ONLY
#include "../../../shaders/area_light.h"
#include "../../../shaders/diffuse_light.h"
layout(set=0,binding=8,std430) readonly buffer LightData { LightRecord lights[]; };
layout(set=0,binding=9,std430) readonly buffer Counts { uint counts[]; };
layout(set=0,binding=10,std430) readonly buffer Indices { uint indices[]; };
layout(set=0,binding=11,std140) uniform Parameters { ClusterParams clusters; };
#include "minimal_diffuse.glsl"
#include "shading_frame.glsl"
void main() {
    float alpha=materialAlpha(texcoord,opacityParams,opacityMap);
    vec3 albedo=vertexColor*materialBaseColor(texcoord,textureIndices.x);
    if(lighting.renderControl.x>1.5) {
        vec3 dx=dFdxFine(derivativePosition),dy=dFdyFine(derivativePosition);
        vec3 geometric=safeNormalize(cross(dx,dy),vec3(0,0,1));
        vec3 N=lighting.renderControl.x>2.5
            ? geometric : safeNormalize(worldNormal,geometric);
        if(dot(N,lighting.eye.xyz-worldPosition)<0)N=-N;
        // Diffuse (not FlatDiffuse) bends the shading normal by the instance
        // normal map with Lit's tangent frame (shading_frame.glsl).
        if(lighting.renderControl.x<=2.5 && textureIndices.w>=0) {
            vec2 ux=dFdxFine(texcoord),uy=dFdyFine(texcoord);
            mat3 frame;
            if(shadingTangentFrame(N,dx,dy,ux,uy,uint(int(emission.w)),1.0,frame)) {
                vec3 mapN=ovrSampleGrad(textureIndices.w,texcoord,ux,uy,vec4(.5,.5,1,0)).xyz*2-1;
                mapN.xy*=surface.w;
                N=shadingNormalize(frame*mapN,N);
            }
        }
        if(!materialCovered) discard;
        color=vec4(minimalDiffuse(N,max(albedo,vec3(0))),alpha);
        return;
    }
    // Direct programs are installed only for minimal shading. A material may
    // still be marked unlit within that scene; both cases share this path.
    if(!materialCovered) discard;
    albedo=lighting.display.z>0
        ? pow(max(albedo,vec3(0)),vec3(lighting.display.z))
        : srgb(max(albedo,vec3(0)));
    color=vec4(albedo,alpha);
}
