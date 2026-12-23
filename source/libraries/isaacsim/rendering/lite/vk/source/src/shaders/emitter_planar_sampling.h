// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_EMITTER_PLANAR_SAMPLING_H
#define OVR_EMITTER_PLANAR_SAMPLING_H
// Uniform area proposal on the illuminated part of a parallelogram. The
// returned area is the inverse PDF; clipping discards only zero-BRDF support.
// This inexpensive alternative to spherical-triangle sampling has no scene,
// material, texture or traversal dependency.
#ifdef __METAL_VERSION__
#define EP_VEC2 float2
#define EP_VEC3 float3
#else
#define EP_VEC2 vec2
#define EP_VEC3 vec3
#endif
struct PlanarEmitterProposal {
    EP_VEC3 vertices[5];
    float areas[3];
    float area;
    uint count;
};
PlanarEmitterProposal preparePlanarEmitterProposal(EP_VEC3 center,EP_VEC3 u,
                                                  EP_VEC3 v,EP_VEC3 normal) {
    PlanarEmitterProposal result;
    result.area=0;result.count=0u;
    EP_VEC3 corners[4];
    corners[0]=center-u-v;corners[1]=center+u-v;
    corners[2]=center+u+v;corners[3]=center-u+v;
    uint count=0u;
    for(uint i=0u;i<4u;++i) {
        EP_VEC3 a=corners[i],b=corners[(i+1u)&3u];
        float da=dot(normal,a),db=dot(normal,b);
        if(da>0)result.vertices[count++]=a;
        if((da>0)!=(db>0))result.vertices[count++]=mix(a,b,da/(da-db));
    }
    if(count<3u)return result;
    result.count=count-2u;
    for(uint i=0u;i<result.count;++i) {
        result.areas[i]=.5*length(cross(result.vertices[i+1u]-result.vertices[0],
                                       result.vertices[i+2u]-result.vertices[0]));
        result.area+=result.areas[i];
    }
    if(!(result.area>0))result.count=0u;
    return result;
}
EP_VEC3 samplePlanarEmitterPoint(PlanarEmitterProposal proposal,EP_VEC2 xi) {
    float target=clamp(xi.x,0.0,1.0)*proposal.area;
    uint selected=0u;
    for(uint i=0u;i<proposal.count;++i) {
        if(proposal.areas[i]<=0)continue;
        selected=i;
        if(target<=proposal.areas[i])break;
        target-=proposal.areas[i];
    }
    float root=sqrt(clamp(target/proposal.areas[selected],0.0,1.0));
    return (1-root)*proposal.vertices[0]+root*(1-xi.y)*proposal.vertices[selected+1u]+
           root*xi.y*proposal.vertices[selected+2u];
}
#undef EP_VEC2
#undef EP_VEC3
#endif
