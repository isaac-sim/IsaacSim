// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#version 460
#extension GL_GOOGLE_include_directive:require
#include "../../lighting.glsl"
layout(set=1,binding=0)uniform sampler2D radianceSource;
layout(set=1,binding=2)uniform sampler2D depthSource;
layout(set=1,binding=3,std430)readonly buffer Control {uvec4 counts;};
layout(set=1,binding=4,std430)readonly buffer Heads {uint heads[];};
layout(location=0)out vec4 color;
vec3 display(vec3 radiance) {
    vec3 linear=max(radiance,vec3(0))*lighting.display.x;
    vec3 mapped=ovrToneCurve(linear);
    return lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):
        mix(12.92*mapped,1.055*pow(mapped,vec3(1/2.4))-.055,greaterThan(mapped,vec3(.0031308)));
}
void main() {
    // Preserve the exact ordinary result, including transparent color, wherever
    // there is no aggregate work. Empty/failed transactions never read old heads.
    if(counts.y==0u||counts.z!=0u)discard;
    ivec2 pixel=ivec2(gl_FragCoord.xy);uint width=uint(textureSize(radianceSource,0).x);
    if(heads[uint(pixel.y)*width+uint(pixel.x)]==0xffffffffu)discard;
    vec4 value=texelFetch(radianceSource,pixel,0);
    if(texelFetch(depthSource,pixel,0).r==0) {
        float coverage=clamp(value.a,0,1);
        if(coverage==0)discard;
        color=vec4(mix(lighting.background.rgb,display(value.rgb/coverage),coverage),
            coverage+(1-coverage)*lighting.background.a);
    } else color=vec4(display(value.rgb),value.a);
}
