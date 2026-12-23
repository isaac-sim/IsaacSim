// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_ANGULAR_H
#define OVR_DIFFUSE_ANGULAR_H
float diffuseAngularBasis(uint i,vec3 n) {
    if(i==0u)return .282094792;
    if(i==1u)return .488602512*n.y;
    if(i==2u)return .488602512*n.z;
    if(i==3u)return .488602512*n.x;
    if(i==4u)return 1.092548431*n.x*n.y;
    if(i==5u)return 1.092548431*n.y*n.z;
    if(i==6u)return .315391565*(3.*n.z*n.z-1.);
    if(i==7u)return 1.092548431*n.x*n.z;
    return .546274215*(n.x*n.x-n.y*n.y);
}
// Symmetric 26-point spherical quadrature. Weights sum to one; multiply by
// 4*pi to project irradiance itself (no second Lambert convolution).
vec4 diffuseAngularDirection(uint i) {
    if(i<6u) {vec3 n=vec3(0);n[i/2u]=(i&1u)==0u?1.:-1.;return vec4(n,1./21.);}
    if(i<18u) {
        uint j=i-6u,axis=j/4u;vec3 n=vec3(0);
        n[(axis+1u)%3u]=(j&1u)==0u?.707106781:-.707106781;
        n[(axis+2u)%3u]=(j&2u)==0u?.707106781:-.707106781;
        return vec4(n,4./105.);
    }
    uint j=i-18u;
    return vec4(vec3((j&1u)==0u?1.:-1.,(j&2u)==0u?1.:-1.,(j&4u)==0u?1.:-1.)*.577350269,9./280.);
}
#endif
