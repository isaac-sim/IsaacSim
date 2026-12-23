#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
// Material and coverage only. Ordinary depth writes select the same winner as
// forward shading, including ties and cutouts. No light integration per layer.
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
layout(location=0) out vec4 baseAlpha;
layout(location=1) out vec2 encodedNormal;
#define OVR_DEFER_OPACITY_DISCARD
#include "opacity.glsl"
#include "lighting.glsl"
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20?value*inversesqrt(magnitude):fallback;
}
#include "shading_frame.glsl"
vec2 encodeNormal(vec3 normal) {
    normal/=abs(normal.x)+abs(normal.y)+abs(normal.z);
    return normal.z>=0?normal.xy:(1-abs(normal.yx))*mix(vec2(-1),vec2(1),greaterThanEqual(normal.xy,vec2(0)));
}
void main() {
    // Only retained, proven-opaque GPU batches select specialization false.
    // Keep this local: custom/forward/depth modules do not share that proof.
    float alpha=evaluateOpacity?materialAlpha(texcoord,opacityParams,opacityMap):1;
    vec3 albedo=vertexColor*materialBaseColor(texcoord,textureIndices.x);
    vec3 dx=dFdxFine(derivativePosition),dy=dFdyFine(derivativePosition);
    vec3 geometric=safeNormalize(cross(dx,dy),vec3(0,0,1));
    vec3 normal=lighting.renderControl.x>2.5?geometric:safeNormalize(worldNormal,geometric);
    if(dot(normal,lighting.eye.xyz-worldPosition)<0)normal=-normal;
    // Diffuse (not FlatDiffuse) bends the normal by the instance normal map
    // with Lit's tangent frame (shading_frame.glsl).
    if(lighting.renderControl.x<=2.5 && textureIndices.w>=0) {
        vec2 ux=dFdxFine(texcoord),uy=dFdyFine(texcoord);
        mat3 frame;
        if(shadingTangentFrame(normal,dx,dy,ux,uy,uint(int(emission.w)),1.0,frame)) {
            vec3 mapN=ovrSampleGrad(textureIndices.w,texcoord,ux,uy,vec4(.5,.5,1,0)).xyz*2-1;
            mapN.xy*=surface.w;
            normal=shadingNormalize(frame*mapN,normal);
        }
    }
    if(evaluateOpacity && !materialCovered)discard;
    baseAlpha=vec4(clamp(albedo,vec3(0),vec3(65504)),alpha);
    encodedNormal=encodeNormal(normal);
}
