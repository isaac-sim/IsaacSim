// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_RECEIVER_CACHE_GLSL
#define OVR_DIFFUSE_RECEIVER_CACHE_GLSL
#include "surface_identity.glsl"
// 192 bytes of metadata per patch; directional irradiance lives in a filtered
// octahedral atlas. The texture units perform the normal-direction gather.
struct DiffuseReceiverPatch {
    uvec4 identity;                 // instance, triangle index, plane grid x/y
    uvec4 control;                  // published state, axis/side, age, request lock
    vec4 anchor, geometric;
    uvec4 probes[2];
    uvec4 versions[4];              // eight pairs: probe generation/iteration
    vec4 weights[2];                // retained geometric probe connectivity
};
layout(set=0,binding=23,std430) coherent buffer DiffuseReceiverArena {
    uvec4 receiverConfig;           // capacity, budget, reserved, active frame
    vec4 receiverParams;           // world patch size
    uvec4 receiverDispatch;
    uvec4 receiverWork;             // selected, ready, pending, fresh connections
    uvec4 receiverDemand;           // lookups, ready hits, misses, hash overflows
    uvec4 receiverHealth;           // allocated, evicted, geometry/radiance dirty
    uvec4 receiverControl;          // fair queue cursor, reserved
    uvec4 receiverReserved;
    uvec4 receiverClassifyDispatch;
    uint receiverQueue[1024];
    uint receiverGroups[16384];     // one prefix/count per 64-entry workgroup
    DiffuseReceiverPatch receiverPatches[];
};
layout(constant_id=51) const bool receiverProfile=false;
uint receiverHash(uint x) {
    x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;return x^(x>>16);
}
uint receiverAddress(uvec4 key,uint orientation) {
    uint h=receiverHash(key.x)^receiverHash(key.y+1031u);
    h^=receiverHash(key.z+719u)^receiverHash(key.w+179u)^receiverHash(orientation);
    return receiverHash(h)&(receiverConfig.x-1u);
}
#ifdef OVR_DIFFUSE_RECEIVER_UPDATE
#ifdef OVR_DIFFUSE_RECEIVER_PAGES
#include "diffuse_receiver_pages.glsl"
#endif
#endif
#ifndef OVR_DIFFUSE_RECEIVER_UPDATE
layout(set=0,binding=24) uniform sampler2D receiverAtlas;
#ifdef OVR_DIFFUSE_RECEIVER_COMPUTE
vec2 receiverPixel;
#else
#define receiverPixel gl_FragCoord.xy
#endif
#ifdef OVR_DIFFUSE_RECEIVER_PAGES
#include "diffuse_receiver_pages.glsl"
#else
vec3 receiverIrradiance(uint entry,vec2 direction) {
    uint columns=uint(receiverParams.w);
    // 10x10 pages: the 8x8 irradiance map (diffuse_irradiance.glsl) and a mirrored border.
    vec2 page=vec2(entry%columns,entry/columns)*10;
    vec2 uv=(page+1+direction*8)*receiverParams.yz;
    return textureLod(receiverAtlas,uv,0).rgb*receiverPatches[entry].geometric.w;
}
vec3 receiverLookup(uvec4 key,uint orientation,vec2 direction) {
    if(receiverProfile)atomicAdd(receiverDemand.x,1u);
    uint start=receiverAddress(key,orientation),empty=0xffffffffu;
    // Scan past holes left by eviction. Never spin on an initializing entry:
    // fragment invocations in the same wave cannot safely wait for each other.
    for(uint attempt=0u;attempt<8u;++attempt) {
        uint entry=(start+attempt)&(receiverConfig.x-1u);
        // Published states/keys are immutable during shading. Only misses
        // touch the atomic request lock; ready lookups are ordinary reads.
        uint state=receiverPatches[entry].control.x;
        if(state==0u) {
            uint request=atomicAdd(receiverPatches[entry].control.w,0u);
            if(request==0u) {if(empty==0xffffffffu)empty=entry;continue;}
            if(request==1u)continue;
            memoryBarrierBuffer(); // Acquire the separately published demand.
            if(receiverPatches[entry].control.y==orientation &&
               all(equal(receiverPatches[entry].identity,key))) {
                if(receiverProfile)atomicAdd(receiverDemand.z,1u);
                return vec3(0);
            }
            continue;
        }
        if(receiverPatches[entry].control.y!=orientation ||
           any(notEqual(receiverPatches[entry].identity,key)))continue;
        // Sampled age updates avoid an atomic write for every covered pixel.
        // Frame-varying selection also touches small, stationary primitives.
        uvec2 pixel=uvec2(receiverPixel);
        if(((pixel.x+pixel.y*17u+receiverConfig.w)&31u)==0u)
            atomicMax(receiverPatches[entry].control.z,receiverConfig.w);
        if(state>=3u) {
            if(receiverProfile)atomicAdd(receiverDemand.y,1u);
            return receiverIrradiance(entry,direction);
        }
        if(receiverProfile)atomicAdd(receiverDemand.z,1u);
        return vec3(0);
    }
    if(receiverProfile)atomicAdd(receiverDemand.z,1u);
    if(empty==0xffffffffu || atomicCompSwap(receiverPatches[empty].control.w,0u,1u)!=0u) {
        if(receiverProfile)atomicAdd(receiverDemand.w,1u);
        return vec3(0);
    }
    receiverPatches[empty].identity=key;
    receiverPatches[empty].control.y=orientation;
    atomicExchange(receiverPatches[empty].control.z,receiverConfig.w);
    // Interpret geometry only for the compact fresh queue, never on a miss
    // at every pixel. The compute updater reconstructs anchor and hemisphere.
    receiverPatches[empty].anchor.w=0;
    memoryBarrierBuffer();
    atomicExchange(receiverPatches[empty].control.w,2u);
    atomicAdd(receiverHealth.x,1u); // GPU demand also gates next-frame scheduling.
    return vec3(0);
}
#endif
vec3 cachedDiffuseIrradiance(uvec2 surfaceId,vec3 position,vec3 normal,vec3 geometric) {
    if(diffuseSchedule.z==0u)return vec3(0);
#ifndef OVR_DIFFUSE_RECEIVER_COMPUTE
    if(gl_HelperInvocation)return vec3(0);
#endif
    vec3 magnitude=abs(geometric);
    uint axis=magnitude.x>magnitude.y?(magnitude.x>magnitude.z?0u:2u):
                                   (magnitude.y>magnitude.z?1u:2u);
    uint a=(axis+1u)%3u,b=(axis+2u)%3u;
    uint orientation=axis+(geometric[axis]<0?4u:0u);
    vec2 coordinate=vec2(position[a],position[b])/receiverParams.x;
    if(any(isnan(coordinate)) || any(isinf(coordinate)) ||
       any(greaterThan(abs(coordinate),vec2(2147480000))))return vec3(0);
    ivec2 base=ivec2(floor(coordinate));vec2 f=fract(coordinate);vec3 result=vec3(0);
    vec2 direction=diffuseOct(normal)*.5+.5;
#ifdef OVR_DIFFUSE_RECEIVER_PAGES
    uint pages[4];bool searched[4];for(uint i=0u;i<4u;++i)searched[i]=false;
#endif
    for(int y=0;y<2;++y)for(int x=0;x<2;++x) {
        float weight=(x==0?1-f.x:f.x)*(y==0?1-f.y:f.y);
        if(weight==0)continue;
        ivec2 grid=base+ivec2(x,y);
#ifdef OVR_DIFFUSE_RECEIVER_PAGES
        uvec2 overflow=uvec2(uvec2(base)&3u)+uvec2(x,y);
        uint group=uint(overflow.x>=4u)+2u*uint(overflow.y>=4u);
        if(!searched[group]) {
            pages[group]=receiverFindPage(receiverPageKey(uvec4(surfaceInstanceIndex(surfaceId),surfaceId.x,uvec2(grid))),orientation);
            searched[group]=true;
        }
        result+=receiverPageLookup(pages[group],uvec2(grid),direction)*weight;
#else
        result+=receiverLookup(uvec4(surfaceInstanceIndex(surfaceId),surfaceId.x,uvec2(grid)),orientation,direction)*weight;
#endif
    }
    return result;
}
#endif
#endif
