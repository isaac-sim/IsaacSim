// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Compute-only finite diffuse transport. Retained surface-to-probe connections
// separate visibility/material work from cheap propagation through the field.
// The camera still reads the ordinary final DiffuseField representation.
layout(set=0,binding=40,std430) buffer DiffuseTransport { uvec4 diffuseTransport[]; };
uint diffuseTransportLink(uint probe,uint capture,uint lane) {
    return (probe*256u+capture*64u+lane)*2u;
}
uint diffuseTransportDirect() {
    return diffuseDependencies[0].y*512u;
}
uint diffuseTransportIntermediate() {
    return diffuseTransportDirect()+diffuseDependencies[0].y*64u;
}
uint diffuseTransportId(uint cell,uint corner) {
    return cell+(corner&1u)+((corner>>1u)&1u)*diffuseCounts.x+
           ((corner>>2u)&1u)*diffuseCounts.x*diffuseCounts.y;
}
void diffuseClearTransport(uint probe,uint capture,uint lane) {
    uint at=diffuseTransportLink(probe,capture,lane);
    diffuseTransport[at]=uvec4(0);
    diffuseTransport[at+1u]=uvec4(0,0,0,0xffffffffu);
}
void diffuseBuildTransport(uint probe,uint capture,uint lane,SoftwareSurface surface,vec3 direction) {
    diffuseClearTransport(probe,capture,lane);
    SoftwareInputInstance instance=swInstance(surface.instance);
    if(instance.surface.z<.5)return;
    vec3 response=swSurfaceResponse(surface,direction);
    // This finite diffuse approximation has passive scattering. HDR emission
    // remains unmodified in the direct source term, outside this reflectance.
    response=clamp(response,vec3(0),vec3(1));
    if(!any(greaterThan(response,vec3(0))))return;
    float bias=min(min(diffuseSpacing.x,diffuseSpacing.y),diffuseSpacing.z)*.02;
    vec3 position=surface.worldPosition;
    vec3 coordinate=(position+surface.geometric*bias-diffuseOrigin.xyz)/diffuseSpacing.xyz;
    if(any(lessThan(coordinate,vec3(0))) ||
       any(greaterThan(coordinate,vec3(diffuseCounts.xyz-1u))))return;
    uvec3 cell=min(uvec3(coordinate),diffuseCounts.xyz-2u);
    // All eight cell corners provide hemisphere support on tilted surfaces.
    // A single cell index replaces four explicit probe IDs, retaining the
    // 32-byte record while making room for eight half-precision weights.
    uint cellIndex=diffuseIndex(cell);
    vec3 fraction=coordinate-vec3(cell);
    vec4 low=vec4(0),high=vec4(0);
    uint eligible=0u;
    for(uint i=0u;i<8u;++i) {
        uint id=diffuseTransportId(cellIndex,i);
        uvec3 corner=uvec3(i&1u,(i>>1u)&1u,(i>>2u)&1u);
        vec3 delta=position-diffuseProbePosition(id);
        float distance=length(delta);
        vec3 direction=distance>1e-10?delta/distance:surface.normal;
        float weight=diffuseCellWeight(fraction,corner)*max(0,dot(surface.geometric,-direction));
        if(weight>0) {
            eligible|=1u<<i;
            if(diffuseProfile)++diffuseConnections;
            if(raySegmentVisibilityWorld(diffuseProbePosition(id),direction,
                                    max(distance*(1-1e-6),0))>0) {
                if(i<4u)low[i]=weight;else high[i-4u]=weight;
            }
        }
    }
    float sum=max(dot(low+high,vec4(1)),1e-20);
    low/=sum;high/=sum;
    uint at=diffuseTransportLink(probe,capture,lane);
    diffuseTransport[at]=uvec4(packHalf2x16(low.xy),packHalf2x16(low.zw),
                             packHalf2x16(high.xy),packHalf2x16(high.zw));
    diffuseTransport[at+1u]=uvec4(packSnorm2x16(diffuseOct(surface.normal)),
        packHalf2x16(response.xy),packHalf2x16(vec2(response.z,0))|(eligible<<16u),cellIndex);
}
bool diffuseTransportAffected(uint probe,uint capture,uint lane,vec3 hit,SoftwareNode bounds) {
    uint at=diffuseTransportLink(probe,capture,lane);
    uvec4 surface=diffuseTransport[at+1u];
    uint cell=surface.w,eligible=surface.z>>16u;
    if(cell==0xffffffffu)return false;
    // Retain blocked as well as visible candidates: removal can open a link.
    // The mask records positive interpolation/hemisphere support before the
    // visibility test, in the unused upper half of the blue-reflectance word.
    // No normal/texture decoding or geometry reconstruction in classification.
    for(uint i=0u;i<8u;++i) {
        if((eligible&(1u<<i))==0u)continue;
        vec3 origin=diffuseProbePosition(diffuseTransportId(cell,i));
        vec3 delta=hit-origin;
        float maximum=length(delta);
        vec3 direction=maximum>1e-10?delta/maximum:vec3(0,0,1);
        if(swBox(bounds,origin,direction,maximum) &&
           diffuseChangeSegment(origin,direction,maximum,true))return true;
    }
    return false;
}
vec3 diffuseTransportGather(uint inputBase,uint probe,vec3 normal) {
    if(diffuseProbes[probe].state.x==0u)return vec3(0);
    vec2 coordinate=(diffuseOct(normal)*.5+.5)*8-.5;
    ivec2 p=ivec2(floor(coordinate));vec2 f=fract(coordinate);
    vec3 result=vec3(0);
    for(int y=0;y<2;++y)for(int x=0;x<2;++x) {
        ivec2 q=diffuseTexel(p+ivec2(x,y),8);
        result+=uintBitsToFloat(diffuseTransport[inputBase+probe*64u+uint(q.y*8+q.x)]).rgb*
                (x==0?1-f.x:f.x)*(y==0?1-f.y:f.y);
    }
    return result;
}
vec3 diffuseTransportSource(uint inputBase,uint probe,uint capture,uint lane) {
    uint connection=diffuseConnection(probe,capture,lane);
    if((diffuseDependencies[connection+2u].w&32u)==0u)return vec3(0);
    uint at=diffuseTransportLink(probe,capture,lane);
    uvec4 record=diffuseTransport[at],surface=diffuseTransport[at+1u];
    if(surface.w==0xffffffffu)return vec3(0);
    vec4 low=vec4(unpackHalf2x16(record.x),unpackHalf2x16(record.y));
    vec4 high=vec4(unpackHalf2x16(record.z),unpackHalf2x16(record.w));
    // Half conversion must never turn a passive stencil into energy gain.
    float sum=max(dot(low+high,vec4(1)),1);
    low/=sum;high/=sum;
    vec3 normal=diffuseDirection(unpackSnorm2x16(surface.x));
    vec3 result=vec3(0);
    for(uint i=0u;i<8u;++i) {
        float weight=i<4u?low[i&3u]:high[i&3u];
        uint id=diffuseTransportId(surface.w,i);
        if(weight>0 && id<diffuseDependencies[0].y)
            result+=diffuseTransportGather(inputBase,id,normal)*weight;
    }
    return result*vec3(unpackHalf2x16(surface.y),unpackHalf2x16(surface.z).x);
}
shared vec3 transportRadiance[256],transportDirection[256];
shared float transportSolidAngle[256];
void diffusePropagateTransport(uint lane) {
    if(diffuseBounceCount<2u)return;
    uint probe=gl_WorkGroupID.x;
    uint total=diffuseCounts.x*diffuseCounts.y*diffuseCounts.z;
    // Workgroups with nothing to propagate still reach the barrier: WGSL requires it in workgroup-uniform control
    // flow, and the dispatch, grid extent and probe state are buffer data.
    bool propagate=diffuseDispatch.x!=0u && probe<total;
    bool supported=propagate && diffuseProbes[probe].state.x!=0u;
    if(propagate && !supported)diffuseProbes[probe].irradiance[lane]=vec4(0);
    uint captures=supported?min(diffuseProbes[probe].state.z,4u):0u;
    uint inputBase=update.phase==66u?diffuseTransportDirect():diffuseTransportIntermediate();
    for(uint capture=0u;capture<captures;++capture) {
        uint at=capture*64u+lane;
        vec3 direction=diffuseRay(lane,capture,probe);
        transportRadiance[at]=diffuseTransportSource(inputBase,probe,capture,lane);
        transportDirection[at]=direction;
        transportSolidAngle[at]=pow(abs(direction.x)+abs(direction.y)+abs(direction.z),3);
    }
    barrier();
    if(!supported)return;
    vec3 normal=diffuseDirection((vec2(lane%8u,lane/8u)+.5)*.25-1);
    vec3 added=vec3(0);
    for(uint capture=0u;capture<captures;++capture) {
        vec3 sum=vec3(0);float weights=0;
        for(uint ray=0u;ray<64u;++ray) {
            uint at=capture*64u+ray;
            float weight=max(dot(normal,transportDirection[at]),0)*transportSolidAngle[at];
            sum+=transportRadiance[at]*weight;weights+=weight;
        }
        added+=sum/max(weights,1e-20);
    }
    vec4 stored=uintBitsToFloat(diffuseTransport[diffuseTransportDirect()+probe*64u+lane]);
    // The sky reaches the probe only directly: the bounces are scene (.a, diffuse_irradiance_update.comp).
    vec3 direct=stored.rgb;float sky=stored.a;
    vec3 value=direct+added/float(max(captures,1u));
    // Orders past the last are a geometric series: with r = E3/E2 for this
    // probe direction, E4 + E5 + ... ~= E3 r / (1 - r). r is the share of
    // light the surroundings return per bounce: near 0 outdoors, where light
    // escapes, large in a closed room (core/indirect/interior_window was dark
    // with three orders; one order darker still). r is capped by
    // diffuseBounceTail (OVR_GI_BOUNCE_TAIL, 0 disables).
    if(update.phase==67u && diffuseBounceTail>0) {
        vec3 intermediate=uintBitsToFloat(diffuseTransport[diffuseTransportIntermediate()+probe*64u+lane]).rgb;
        vec3 second=max(intermediate-direct,vec3(0)),third=max(value-intermediate,vec3(0));
        vec3 r=clamp(third/max(second,vec3(1e-12)),vec3(0),vec3(diffuseBounceTail));
        value+=mix(vec3(0),third*r/(1-r),greaterThan(second,vec3(1e-9)));
    }
    if(update.phase==66u && diffuseBounceCount>2u)
        diffuseTransport[diffuseTransportIntermediate()+probe*64u+lane]=floatBitsToUint(vec4(value,sky));
    else diffuseProbes[probe].irradiance[lane]=vec4(value,sky);
}
