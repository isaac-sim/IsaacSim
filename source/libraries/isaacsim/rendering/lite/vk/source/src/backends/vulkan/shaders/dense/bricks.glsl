// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Direct-mapped world-space cache. A collision, a different lobe, or a
// different common span always falls through to the full light loop.
const uint brickCount=4096u;
const uint nearLimit=64u;
const float brickEdge=.25;
struct Brick {
    ivec4 cell;                 // xyz integer world cell, w: 1 ready, -1 rejected
    uvec4 span;                 // common begin, length, near length, unused
    PanelReceiver receiver;
    vec4 corners[8];
    uvec2 nearList[64];         // original light and emitter-run indices
};
layout(set=6,binding=2,std430) buffer BrickCache {
    uint builds,hits,misses,rejected;
    uint requests[4096];
    Brick bricks[4096];
};
ivec3 brickCell(vec3 p) {return ivec3(floor(p/brickEdge));}
uint brickIndex(ivec3 key) {
    uvec3 h=uvec3(key)*uvec3(73856093u,19349663u,83492791u);
    return (h.x^h.y^h.z)&(brickCount-1u);
}
bool sameResponse(PanelReceiver a,PanelReceiver b) {
    if(densePlan.x!=densePanels)
        return a.position.w==b.position.w && a.normal==b.normal && a.tangent==b.tangent &&
               a.diffuse==b.diffuse && a.specular==b.specular && a.matrix==b.matrix && a.coat==b.coat;
    // Glossy reuse requires a matching view-dependent LTC transform,
    // Fresnel response and normal. No roughness threshold or lobe removal.
    if(a.position.w!=b.position.w || a.normal!=b.normal ||
       a.diffuse!=b.diffuse || a.specular!=b.specular)return false;
    if(a.tangent.w!=b.tangent.w)return false;
    if(a.normal.w>0 || a.tangent.w>0)
        return a.tangent==b.tangent && a.matrix==b.matrix && a.coat==b.coat;
    return true;
}
bool matchesBrick(uint index,ivec3 cell,PanelReceiver receiver) {
    // A gathered prefix can change membership without changing length.
    // Cache only consecutive spans with a stable response format.
    return densePlan.z==0u && bricks[index].span.w==densePlan.x &&
           bricks[index].cell.xyz==cell &&
           bricks[index].span.xy==panelHeader.xy &&
           sameResponse(bricks[index].receiver,receiver);
}
vec3 brickLookup(uint index,vec3 st) {
    return mix(mix(mix(bricks[index].corners[0].rgb,bricks[index].corners[1].rgb,st.x),
                   mix(bricks[index].corners[2].rgb,bricks[index].corners[3].rgb,st.x),st.y),
               mix(mix(bricks[index].corners[4].rgb,bricks[index].corners[5].rgb,st.x),
                   mix(bricks[index].corners[6].rgb,bricks[index].corners[7].rgb,st.x),st.y),st.z);
}
vec3 singlePanel(PanelReceiver r,uint i,uint g) {
#if defined(OVR_DENSE_LOCAL) || defined(OVR_BRICK_BUILD)
    if(densePlan.x!=densePanels) {
        AreaReceiver area=localSurface(r);
        return localLight(r,area,lights[i],i,true);
    }
#endif
#ifndef OVR_DENSE_LOCAL
    PanelRun run=panelRuns[g];
    vec3 N=r.normal.xyz,T=r.tangent.xyz,B=cross(N,T);
    Shape axes=Shape(areaProject(run.u.xyz,N,T,B),areaProject(run.v.xyz,N,T,B));
    return panelLight(r,run,axes,transformed(axes,r.matrix),transformed(axes,r.coat),
                      lights[i].positionRange,lights[i].intensityType.rgb);
#else
    return vec3(0);
#endif
}
