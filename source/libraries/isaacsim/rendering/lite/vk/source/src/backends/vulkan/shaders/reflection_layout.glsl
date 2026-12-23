// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// 32 bytes per surface pixel. RGB9E5 is used only for lighting guides; the
// source and reflected response retain half-float radiance.
struct ReflectionGuide {
    uint normal,roughness,baseWeight,coatWeight;
    uint baseFallback,coatFallback,resultRG,resultBFlags;
};
uint reflectionPack(vec3 v) {
    v=clamp(v,vec3(0),vec3(65408));
    float peak=max(v.x,max(v.y,v.z));
    if(!(peak>0))return 0u;
    int exponent=max(-16,int(floor(log2(peak))))+16;
    float scale=exp2(float(exponent)-24);
    if(floor(peak/scale+.5)>=512){++exponent;scale*=2;}
    uvec3 m=uvec3(floor(v/scale+.5));
    return m.x|(m.y<<9u)|(m.z<<18u)|(uint(exponent)<<27u);
}
vec3 reflectionUnpack(uint v) {
    return vec3(v&511u,(v>>9u)&511u,(v>>18u)&511u)*exp2(float(v>>27u)-24);
}
vec2 reflectionOct(vec3 n) {
    n/=abs(n.x)+abs(n.y)+abs(n.z);
    return n.z>=0?n.xy:(1-abs(n.yx))*mix(vec2(-1),vec2(1),greaterThanEqual(n.xy,vec2(0)));
}
vec3 reflectionNormal(uint word) {
    vec2 p=unpackSnorm2x16(word);
    vec3 n=vec3(p,1-abs(p.x)-abs(p.y));
    if(n.z<0)n.xy=(1-abs(n.yx))*mix(vec2(-1),vec2(1),greaterThanEqual(n.xy,vec2(0)));
    return normalize(n);
}
