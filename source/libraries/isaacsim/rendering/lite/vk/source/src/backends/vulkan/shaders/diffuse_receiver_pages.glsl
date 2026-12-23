// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_RECEIVER_PAGES_GLSL
#define OVR_DIFFUSE_RECEIVER_PAGES_GLSL
// Hot surface pages are separate from cold 192-byte visibility records.
// Header: capacities/free count/request count; consumed count; indirect ingest.
// Then free physical IDs, compact demands, and 40-word pages:
// identity[4], state/orientation/live/age[4], corner IDs[16], FP32 scales[16].
layout(set=0,binding=35,std430) coherent buffer ReceiverPages {uint receiverPageWords[];};
const uint receiverPagePending=0xffffffffu,receiverPageReady=0x80000000u;
uint receiverPageAddress(uint page) {return 16u+2u*receiverConfig.x+page*40u;}
uint receiverPageCell(uvec2 grid) {return (grid.x&3u)+4u*(grid.y&3u);}
uint receiverPageOwner(uint entry) {return (receiverPatches[entry].control.y>>3u)-1u;}
uvec4 receiverPageKey(uvec4 key) {return uvec4(key.xy,uvec2(ivec2(key.zw)>>2));}
uvec4 receiverPageIdentity(uint p) {return uvec4(receiverPageWords[p],receiverPageWords[p+1u],receiverPageWords[p+2u],receiverPageWords[p+3u]);}
#ifdef OVR_DIFFUSE_RECEIVER_UPDATE
void receiverPageRetire(uint entry) {
    uint p=receiverPageAddress(receiverPageOwner(entry));
    uint cell=receiverPageCell(receiverPatches[entry].identity.zw);
    receiverPageWords[p+8u+cell]=0u;receiverPageWords[p+24u+cell]=0u;
    uint remaining=atomicAdd(receiverPageWords[p+6u],0xffffffffu);
    if(remaining==1u)receiverPageWords[p+4u]=0u;
    uint free=atomicAdd(receiverPageWords[2],1u);
    receiverPageWords[16u+free]=entry;
}
void receiverPageDirty(uint entry) {
    uint p=receiverPageAddress(receiverPageOwner(entry));
    uint cell=receiverPageCell(receiverPatches[entry].identity.zw);
    receiverPageWords[p+8u+cell]=entry+1u;
}
void receiverPagePublish(uint entry) {
    uint p=receiverPageAddress(receiverPageOwner(entry));
    uint cell=receiverPageCell(receiverPatches[entry].identity.zw);
    receiverPageWords[p+24u+cell]=floatBitsToUint(receiverPatches[entry].geometric.w);
    memoryBarrierBuffer();
    receiverPageWords[p+8u+cell]=(entry+1u)|receiverPageReady;
}
void receiverPageIngest(uint request) {
    if(request>=receiverPageWords[4])return;
    uint demand=receiverPageWords[16u+receiverConfig.x+request];
    uint page=demand>>4u,cell=demand&15u,p=receiverPageAddress(page);
    receiverPageWords[p+4u]=3u; // Keys are immutable during subsequent shading.
    uint free=atomicAdd(receiverPageWords[2],0u),entry=0xffffffffu;
    while(free!=0u) {
        uint previous=atomicCompSwap(receiverPageWords[2],free,free-1u);
        if(previous==free){entry=receiverPageWords[16u+free-1u];break;}
        free=previous;
    }
    if(entry==0xffffffffu) {
        receiverPageWords[p+8u+cell]=0u;
        if(receiverProfile)atomicAdd(receiverDemand.w,1u);
        return;
    }
    uvec4 key=receiverPageIdentity(p);
    key.zw=(key.zw<<2u)+uvec2(cell&3u,cell>>2u);
    receiverPatches[entry].identity=key;
    receiverPatches[entry].control=uvec4(2u,receiverPageWords[p+5u]+((page+1u)<<3u),receiverConfig.w,0u);
    receiverPatches[entry].anchor.w=0;
    receiverPageWords[p+8u+cell]=entry+1u;
    atomicAdd(receiverPageWords[p+6u],1u);
}
#else
uint receiverFindPage(uvec4 key,uint orientation) {
    if(receiverProfile)atomicAdd(receiverPageWords[5],1u);
    uint start=receiverAddress(key,orientation),empty=0xffffffffu;
    for(uint attempt=0u;attempt<8u;++attempt) {
        if(receiverProfile)atomicAdd(receiverPageWords[6],1u);
        uint page=(start+attempt)&(receiverConfig.x-1u),p=receiverPageAddress(page);
        uint state=receiverPageWords[p+4u];
        if(state==0u){if(empty==0xffffffffu)empty=page;continue;}
        // Do not create a duplicate page while its colliding key is being
        // initialized. Waiting inside a wave would be unsafe; retry next frame.
        if(state==1u)return 0xffffffffu;
        // New fragment requests publish keys separately; settled pages avoid
        // both an atomic load and the acquire barrier in their hot lookup.
        if(state==2u)memoryBarrierBuffer();
        if(receiverPageWords[p+5u]==orientation && all(equal(receiverPageIdentity(p),key)))return page;
    }
    if(empty==0xffffffffu)return 0xffffffffu;
    uint p=receiverPageAddress(empty);
    if(atomicCompSwap(receiverPageWords[p+4u],0u,1u)!=0u)return 0xffffffffu;
    for(uint i=0u;i<4u;++i)receiverPageWords[p+i]=key[i];
    receiverPageWords[p+5u]=orientation;receiverPageWords[p+6u]=0u;receiverPageWords[p+7u]=receiverConfig.w;
    memoryBarrierBuffer();atomicExchange(receiverPageWords[p+4u],2u);
    if(receiverProfile)atomicAdd(receiverPageWords[7],1u);
    return empty;
}
vec3 receiverPageLookup(uint page,uvec2 grid,vec2 direction) {
    if(receiverProfile)atomicAdd(receiverDemand.x,1u);
    if(page==0xffffffffu){if(receiverProfile){atomicAdd(receiverDemand.z,1u);atomicAdd(receiverDemand.w,1u);}return vec3(0);}
    uint p=receiverPageAddress(page),cell=receiverPageCell(grid);
    uint value=receiverPageWords[p+8u+cell];
    if(value!=receiverPagePending && (value&receiverPageReady)!=0u) {
        if(receiverProfile)atomicAdd(receiverDemand.y,1u);
        uint entry=(value&~receiverPageReady)-1u;
        uvec2 pixel=uvec2(receiverPixel);
        if(((pixel.x+pixel.y*17u+receiverConfig.w)&31u)==0u) {
            atomicMax(receiverPatches[entry].control.z,receiverConfig.w);
            atomicMax(receiverPageWords[p+7u],receiverConfig.w);
        }
        uint columns=uint(receiverParams.w);vec2 atlasPage=vec2(entry%columns,entry/columns)*10;
        vec2 uv=(atlasPage+1+direction*8)*receiverParams.yz;
        return textureLod(receiverAtlas,uv,0).rgb*uintBitsToFloat(receiverPageWords[p+24u+cell]);
    }
    if(receiverProfile)atomicAdd(receiverDemand.z,1u);
    if(value==0u && atomicCompSwap(receiverPageWords[p+8u+cell],0u,receiverPagePending)==0u) {
        uint request=atomicAdd(receiverPageWords[3],1u);
        if(request<receiverConfig.x) {
            receiverPageWords[16u+receiverConfig.x+request]=(page<<4u)|cell;
            atomicAdd(receiverHealth.x,1u);
        } else {
            atomicExchange(receiverPageWords[p+8u+cell],0u);
            if(receiverProfile)atomicAdd(receiverDemand.w,1u);
        }
    }
    return vec3(0);
}
#endif
#endif
