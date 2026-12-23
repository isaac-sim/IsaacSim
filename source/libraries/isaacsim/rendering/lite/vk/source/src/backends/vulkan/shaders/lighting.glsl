// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_LIGHTING_SET
#define OVR_LIGHTING_SET 0
#endif
layout(set=OVR_LIGHTING_SET,binding=0,std140) uniform Lighting {
    vec4 eye;
    vec4 keyDirection;
    vec4 keyRadiance;
    vec4 fillDirection;
    vec4 fillRadiance;
    vec4 display;
    vec4 background;
    mat4 shadowMatrix;
    vec4 shadowParams;
    vec4 ambient;
    vec4 ssao;
    vec4 environmentControl;
    vec4 environmentTint;
    vec4 environmentRotation[3];
    vec4 environmentSH[9];
    vec4 environmentLobes;
    vec4 environmentDiffuseControl;
    vec4 environmentDiffuseRadiance;
    vec4 renderControl;
    vec4 displayControl; // x: 1 = no tone curve (ovrToneCurve); y: frame serial bits (sample seeds)
    // AO matrices map positions relative to eye; all other lighting stays in world space.
    mat4 viewProjection;
    mat4 inverseViewProjection;
} lighting;
// Fast Diffuse dome term as the reflected radiance of a white Lambertian
// surface: the constant tint (environmentTint.a = 1), or world-basis order-2 SH
// of textured domes (a = 2, provider frameLighting), or nothing (a = 0).
vec3 diffuseDomeRadiance(vec3 N) {
    if(lighting.environmentTint.a<1.5)return lighting.environmentTint.rgb*lighting.environmentTint.a;
    float y[9]=float[9](.282095,.488603*N.y,.488603*N.z,.488603*N.x,1.092548*N.x*N.y,
        1.092548*N.y*N.z,.315392*(3*N.z*N.z-1),1.092548*N.x*N.z,.546274*(N.x*N.x-N.y*N.y));
    vec3 result=vec3(0);
    for(int k=0;k<9;++k)result+=y[k]*lighting.environmentSH[k].rgb;
    return max(result,vec3(0));
}
// Display tone curve (ovr::ToneCurve) for exposed linear radiance: the fitted
// ACES curve, or a clamp when displayControl.x selects None.
vec3 ovrToneCurve(vec3 linear) {
    if(lighting.displayControl.x>.5)return clamp(linear,0,1);
    return clamp((linear*(2.51*linear+.03))/(linear*(2.43*linear+.59)+.14),0,1);
}
