// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_PHOTOMETRIC_LIGHT_GLSL
#define OVR_PHOTOMETRIC_LIGHT_GLSL
// Alias the existing light descriptor; no extra fragment storage binding.
layout(set=0,binding=8,std430) readonly buffer PhotometricLightWords {uint photometricWords[];};
#define PHOTOMETRY_FETCH(i) uintBitsToFloat(photometricWords[i])
#include "../../../shaders/photometry.h"
#undef PHOTOMETRY_FETCH
float photometricLightFactor(uint index, vec3 position) {
    uint header=clusters.counts.x*OVR_LIGHT_RECORD_WORDS;
    if(photometricWords[header]==0u)return 1.0;
    uint at=photometricWords[header+1u]+index*4u;
    uint offset=photometricWords[at];
    if(offset==0xffffffffu)return 1.0;
    LightRecord light=lights[index];
    // The profile's polar axis: the light's direction, or the encoded axis of the light it approximates
    // (encodePhotometricPolar), such as a cylinder's for each of its facets.
    vec3 polar=light.directionOuter.xyz;
    uint encoded=photometricWords[at+3u];
    if((encoded&0x80000000u)!=0u) {
        vec2 e=vec2(float(encoded&0x7fffu),float((encoded>>15)&0x7fffu))/32767.0*2.0-1.0;
        vec3 n=vec3(e,1.0-abs(e.x)-abs(e.y));
        if(n.z<0.0)n.xy=(1.0-abs(n.yx))*vec2(n.x>=0.0?1.0:-1.0,n.y>=0.0?1.0:-1.0);
        polar=normalize(n);
    }
    vec3 delta=position-light.positionRange.xyz;
    float distanceSquared=dot(delta,delta);
    if(distanceSquared<1e-20)return 0.0;
    vec3 direction=delta*inversesqrt(distanceSquared);
    // Azimuth zero: the light's local +X (any light type), else a rectangle's
    // first edge; y completes the frame about the emission axis.
    vec3 axis=dot(light.shapingAxis.xyz,light.shapingAxis.xyz)>0?light.shapingAxis.xyz:light.axisU.xyz;
    vec3 x=normalize(axis-polar*dot(axis,polar));
    vec3 y=cross(x,polar);
    float theta=acos(clamp(dot(direction,polar),-1.0,1.0));
    float dx=dot(direction,x),dy=dot(direction,y);
    float phi=abs(dx)+abs(dy)>1e-20?atan(dy,dx):0.0;
    return photometryLookup(photometricWords[header+2u]+offset,
        photometricWords[at+1u],photometricWords[at+2u],theta,phi,0.0);
}
#endif
