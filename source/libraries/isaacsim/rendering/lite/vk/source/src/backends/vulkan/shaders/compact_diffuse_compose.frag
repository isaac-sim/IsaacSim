#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_GOOGLE_include_directive : require
layout(location=0) out vec4 color;
layout(set=1,binding=0) uniform sampler2D materialBase;
layout(set=1,binding=1) uniform sampler2D materialNormal;
layout(set=1,binding=2) uniform sampler2D materialDepth;
layout(set=2,binding=0,r32ui) readonly uniform uimage2D workMap;
layout(set=2,binding=4,rg32ui) readonly uniform uimage2D irradianceOut;
#include "compact_diffuse_control.glsl"
#include "lighting.glsl"
#include "compact_diffuse_record.glsl"
#include "../../../shaders/layer_weight.h"
vec3 srgb(vec3 value) {
    return mix(12.92*value,1.055*pow(value,vec3(1/2.4))-.055,greaterThan(value,vec3(.0031308)));
}
void main() {
    ivec2 pixel=ivec2(gl_FragCoord.xy);
    if(any(lessThan(pixel,ivec2(0))) || any(greaterThanEqual(pixel,textureSize(materialDepth,0)))) {
        color=vec4(0);return;
    }
    if(texelFetch(materialDepth,pixel,0).r<=0) {
        color=(control.options&2u)!=0u?vec4(0,1,0,1):lighting.background;return;
    }
    if((control.options&2u)!=0u) {
        // Mask: history yellow, coarse red, fine blue.
        uint mappedWork=imageLoad(workMap,pixel/2).r;
        color=mappedWork==0x40000000u?vec4(1,1,0,1):
              (mappedWork&0x80000000u)!=0u?vec4(1,0,0,1):vec4(0,0,1,1);
        return;
    }
    vec3 irradiance=unpackDiffuseIrradiance(imageLoad(irradianceOut,pixel).xy);
    // The irradiance (and its history) is view-independent; apply the layer
    // weight of minimal_diffuse.glsl here.
    {
        vec2 ndc=(vec2(pixel)+.5)/vec2(textureSize(materialDepth,0))*2-1;
        ndc.y=-ndc.y;
        vec4 relative=lighting.inverseViewProjection*vec4(ndc,texelFetch(materialDepth,pixel,0).r,1);
        vec2 encoded=texelFetch(materialNormal,pixel,0).xy;
        vec3 N=vec3(encoded,1-abs(encoded.x)-abs(encoded.y));
        N.xy+=mix(vec2(1),vec2(-1),greaterThanEqual(N.xy,vec2(0)))*max(-N.z,0);
        float nv=clamp(dot(normalize(N),-normalize(relative.xyz/relative.w)),0.0,1.0);
        irradiance*=layerBaseWeight(.04,nv);
    }
    vec4 base=texelFetch(materialBase,pixel,0);
    vec3 linear=max(base.rgb*irradiance,vec3(0))*lighting.display.x;
    vec3 mapped=ovrToneCurve(linear);
    color=vec4(lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):srgb(mapped),base.a);
}
