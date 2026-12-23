#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
#include "surface_identity.glsl"
#include "lighting.glsl"
#include "surface_instance.glsl"
layout(set=1,binding=0) uniform sampler2D radianceSource;
layout(set=1,binding=1) uniform usampler2D identities;
layout(set=1,binding=2) uniform sampler2D depthSource;
layout(set=1,binding=3,std430) readonly buffer Instances { uvec4 instances[]; };
SurfaceInstance displayInstance(uint index) { return OVR_INSTANCE_LOAD(instances,index); }
#ifdef OVR_REFLECTION_GUIDES
#define OVR_REFLECTION_SET 1
#define OVR_REFLECTION_BINDING 4
#define OVR_REFLECTION_READONLY
#include "reflection_buffer.glsl"
layout(push_constant) uniform Camera { mat4 inverseProjection; uint reflectionsEnabled; } camera;
#else
layout(push_constant) uniform Camera { mat4 inverseProjection; } camera;
#endif
layout(location=0) out vec4 color;
vec3 srgb(vec3 value) {
    return mix(12.92*value,1.055*pow(value,vec3(1/2.4))-.055,greaterThan(value,vec3(.0031308)));
}
void main() {
    ivec2 pixel=ivec2(gl_FragCoord.xy);
    uvec2 identity=texelFetch(identities,pixel,0).xy;
    if(identity.x==0xffffffffu)discard; // Preserve the authored background.
    vec3 linear=texelFetch(radianceSource,pixel,0).rgb;
    // The auxiliary half source saturates extreme emission. Preserve the
    // original full-precision display result instead of recompositing it.
    if(any(greaterThanEqual(linear,vec3(65504))))discard;
    bool diffuse=lighting.renderControl.x>1.5;
    bool unlit=!diffuse && (displayInstance(surfaceInstanceIndex(identity)).surface.z<.5 || lighting.renderControl.x>.5);
#ifdef OVR_REFLECTION_GUIDES
    if(camera.reflectionsEnabled!=0u && !unlit && !diffuse) {
        uint at=uint(pixel.y)*uint(textureSize(radianceSource,0).x)+uint(pixel.x);
        ReflectionGuide guide=reflectionRead(at);
        uint flags=guide.resultBFlags>>16u;
        if(flags!=0u) {
            vec3 replaced=vec3(0);
            if((flags&1u)!=0u)replaced+=reflectionUnpack(guide.baseFallback);
            if((flags&2u)!=0u)replaced+=reflectionUnpack(guide.coatFallback);
            vec3 response=vec3(unpackHalf2x16(guide.resultRG),unpackHalf2x16(guide.resultBFlags&65535u).x);
            linear=max(linear-replaced+response,vec3(0));
        }
    }
#endif
    vec3 displayColor=linear;
    if(!unlit) {
        linear*=lighting.display.x;
        vec3 mapped=ovrToneCurve(linear);
        displayColor=lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):srgb(mapped);
    } else if(lighting.renderControl.x>.5)
        displayColor=lighting.display.z>0?pow(linear,vec3(lighting.display.z)):srgb(linear);
    if(!unlit && !diffuse && lighting.display.y>0) {
        vec2 ndc=(gl_FragCoord.xy/vec2(textureSize(depthSource,0))-.5)*vec2(2,-2);
        vec4 world=camera.inverseProjection*vec4(ndc,texelFetch(depthSource,pixel,0).r,1);
        float distance=length(lighting.eye.xyz-world.xyz/world.w)/lighting.display.y;
        float haze=clamp((distance-1.125)/5,0,1)*.55;
        displayColor=mix(displayColor,lighting.background.rgb,haze);
    }
    // Alpha remains the full-precision opaque pass's existing RGBA8 value.
    color=vec4(displayColor,1);
}
