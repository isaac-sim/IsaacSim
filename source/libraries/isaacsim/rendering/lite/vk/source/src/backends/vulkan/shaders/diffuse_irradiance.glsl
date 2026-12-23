// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_IRRADIANCE_GLSL
#define OVR_DIFFUSE_IRRADIANCE_GLSL
#if !defined(OVR_DIFFUSE_FIELD_WRITE) && !defined(OVR_DIFFUSE_VISIBILITY_MASK)
#include "software_surface.glsl"
#endif
// Irradiance/pi and directional distance are separate: color interpolation
// alone cannot distinguish neighboring probes on opposite sides of a wall.
// connectivity: nearest blocker per direction of a 32x32 octahedral map,
// connectivityState.x the grid fingerprint it was traced for (0: stale);
// see diffuse_connectivity_map.glsl.
// irradiance: an 8x8 octahedral map. At 4x4 the texels nearest a floor's normal were tilted 35 degrees, so
// interpolating their cosine lobes took ~4.5% of a receiver's light from below its horizon: probes above a lit floor
// brightened the floor's own umbras ~10x past a path tracer's. At 8x8 they are tilted ~10 degrees (~0.1%).
// High bit in camera witness flags. The source dependency keeps its original
// geometry flags and object identity for relighting and invalidation.
const uint diffuseTriangleOnly=0x80000000u;
struct DiffuseProbe {
    vec4 irradiance[64];
    vec2 distance[64];
    uvec4 candidates[64];
    uvec4 state;
    float connectivity[1024];
    uvec4 connectivityState;
};
layout(set=0,binding=21,std430)
#if !defined(OVR_DIFFUSE_FIELD_WRITE) && !defined(OVR_DIFFUSE_CONNECTIVITY_MAP)
readonly
#endif
buffer DiffuseField {
    uvec4 diffuseCounts;
    vec4 diffuseOrigin;
    vec4 diffuseSpacing;
    uvec4 diffuseSchedule;
    uvec4 diffuseWork;
    uvec4 diffuseDispatch;
    uvec4 diffuseDependencyStats;
    uvec4 diffuseCells; // arena offset, capacity/cell, rebuilt cells, ready
    DiffuseProbe diffuseProbes[];
};
#ifdef OVR_DIFFUSE_FIELD_WRITE
// Header counter atomics (profiling and cell candidates). WGSL atomics act on scalar u32 storage, not on vector
// components, and WebGPU forbids a second, aliasing view of a writable buffer; WebGPU builds (OVR_WGSL) neither
// profile the field nor build cell candidates.
#ifdef OVR_WGSL
#define diffuseWorkAdd(c,v) 0u
#define diffuseStatsAdd(c,v) 0u
#define diffuseCellsAdd(c,v) 0u
#else
#define diffuseWorkAdd(c,v) atomicAdd(diffuseWork[c],(v))
#define diffuseStatsAdd(c,v) atomicAdd(diffuseDependencyStats[c],(v))
#define diffuseCellsAdd(c,v) atomicAdd(diffuseCells[c],(v))
#endif
#endif
vec2 diffuseOct(vec3 n) {
    n/=abs(n.x)+abs(n.y)+abs(n.z);
    return n.z>=0?n.xy:(1-abs(n.yx))*mix(vec2(-1),vec2(1),greaterThanEqual(n.xy,vec2(0)));
}
vec3 diffuseDirection(vec2 p) {
    vec3 n=vec3(p,1-abs(p.x)-abs(p.y));
    if(n.z<0)n.xy=(1-abs(n.yx))*mix(vec2(-1),vec2(1),greaterThanEqual(n.xy,vec2(0)));
    return normalize(n);
}
uint diffuseIndex(uvec3 cell) {
    return (cell.z*diffuseCounts.y+cell.y)*diffuseCounts.x+cell.x;
}
vec3 diffuseProbePosition(uint index) {
    uvec3 cell=uvec3(index%diffuseCounts.x,(index/diffuseCounts.x)%diffuseCounts.y,
                    index/(diffuseCounts.x*diffuseCounts.y));
    return diffuseOrigin.xyz+vec3(cell)*diffuseSpacing.xyz;
}
// Mirrored octahedral edge addressing. Clamping would interpolate unrelated
// directions at the negative-Z fold, creating seams in irradiance/visibility.
ivec2 diffuseTexel(ivec2 p,int side) {
    if(p.x<0){p.x=-p.x-1;p.y=side-1-p.y;}
    if(p.x>=side){p.x=2*side-1-p.x;p.y=side-1-p.y;}
    if(p.y<0){p.y=-p.y-1;p.x=side-1-p.x;}
    if(p.y>=side){p.y=2*side-1-p.y;p.x=side-1-p.x;}
    return clamp(p,ivec2(0),ivec2(side-1));
}
// .rgb irradiance/pi; .a the luminance of its sky part (diffuse_irradiance_update.comp).
vec4 diffuseProbeTexels(uint probe,vec3 normal) {
    vec2 coordinate=(diffuseOct(normal)*.5+.5)*8-.5;
    ivec2 p=ivec2(floor(coordinate));vec2 f=fract(coordinate);
    vec4 result=vec4(0);
    for(int y=0;y<2;++y)for(int x=0;x<2;++x) {
        ivec2 q=diffuseTexel(p+ivec2(x,y),8);
        result+=diffuseProbes[probe].irradiance[q.y*8+q.x]*
                (x==0?1-f.x:f.x)*(y==0?1-f.y:f.y);
    }
    return result;
}
vec3 diffuseProbeIrradiance(uint probe,vec3 normal) {
    return diffuseProbeTexels(probe,normal).rgb;
}
vec2 diffuseProbeDistance(uint probe,vec3 direction) {
    vec2 coordinate=(diffuseOct(direction)*.5+.5)*8-.5;
    ivec2 p=ivec2(floor(coordinate));vec2 f=fract(coordinate);
    vec2 result=vec2(0);
    for(int y=0;y<2;++y)for(int x=0;x<2;++x) {
        ivec2 q=diffuseTexel(p+ivec2(x,y),8);
        result+=diffuseProbes[probe].distance[q.y*8+q.x]*
                (x==0?1-f.x:f.x)*(y==0?1-f.y:f.y);
    }
    return result;
}
#if !defined(OVR_DIFFUSE_FIELD_WRITE) && !defined(OVR_DIFFUSE_VISIBILITY_MASK)
#include "diffuse_cell_candidates.glsl"
#include "diffuse_connectivity_map.glsl"
layout(constant_id=53) const uint diffuseConnectivity=0u;
#ifndef OVR_WGSL
// Refine a probe witness against adjacent triangles of a planar mesh. A point
// query on the plane prunes the BVH in two dimensions. Only triangle hits block.
bool diffusePlanarWitnessBlocked(uvec4 key,vec3 world,vec3 origin,vec3 direction,float maximum) {
    if(key.w>=swScene[0] || key.y>=swScene[7])return false;
    uvec4 obj=swObject(key.w);
    if(obj.y!=key.y || obj.z!=key.z || obj.x>=swGeometry[0])return false;
    SoftwareMesh mesh=swMesh(obj.x);
    if(mesh.count<=6u || key.x<mesh.first || key.x-mesh.first>=mesh.count)return false;
    SoftwareNode root=swGeometryNode(mesh.node);
    vec3 span=root.high-root.low;
    int axis=span.x<span.y?0:1;
    if(span.z<span[axis])axis=2;
    float extent=max(span.x,max(span.y,span.z));
    if(root.valid==0u || extent<=0 || span[axis]>extent*.00001)return false;
    mat4 inv=swInverse(key.w);
    if(inv[3][3]==0)return false;
    vec3 local=mat3(inv)*(world-swInstance(key.y).transform[3].xyz);
    vec3 ray=mat3(inv)*direction;
    if(ray[axis]==0)return false;
    // Intersect the thinnest local axis. Project the slab thickness along
    // the ray to cover off-center hits when testing node bounds.
    float t=(.5*(root.high[axis]+root.low[axis])-local[axis])/ray[axis];
    if(!(t>0 && t<maximum))return false;
    vec3 hit=local+t*ray;
    vec3 slack=vec3(extent*.00001)+abs(ray)*(span[axis]/abs(ray[axis]));
    uint node=0u;
    while(node!=0xffffffffu) {
        SoftwareNode box=swGeometryNode(mesh.node+node);
        if(box.valid!=0u && all(greaterThanEqual(hit,box.low-slack)) && all(lessThanEqual(hit,box.high+slack))) {
            if(node<mesh.leaf){node=2u*node+1u;continue;}
            if(swCachedSurface(uvec4(mesh.first+3u*box.index,key.yz,0u),origin,direction,maximum))return true;
        }
        node=swNext(node);
    }
    return false;
}
#endif
bool diffuseProbeBlocked(uint probe,vec3 direction,float distance,uint cell) {
    // 5: filtered probe distances alone (DDGI's Chebyshev test), no connection queries.
    if(diffuseConnectivity==5u)return false;
    vec2 coordinate=(diffuseOct(direction)*.5+.5)*8-.5;
    ivec2 p=ivec2(floor(coordinate));
    vec3 origin=diffuseProbePosition(probe)-swOrigin();
    ivec2 a=diffuseTexel(p,8),b=diffuseTexel(p+ivec2(1,0),8),
          c=diffuseTexel(p+ivec2(0,1),8),d=diffuseTexel(p+ivec2(1),8);
    uvec3 first=diffuseProbes[probe].candidates[a.y*8+a.x].xyz;
    uvec3 second=diffuseProbes[probe].candidates[b.y*8+b.x].xyz;
    uvec3 third=diffuseProbes[probe].candidates[c.y*8+c.x].xyz;
    uvec3 fourth=diffuseProbes[probe].candidates[d.y*8+d.x].xyz;
    // Only exclude floating-point endpoint slack. A probe-spacing exclusion
    // can hide a real divider immediately in front of the receiver.
    // Far from the origin the receiver's reconstructed position carries a few
    // float ulps of error, which a relative slack cannot cover: its own
    // surface then blocks the connection (speckle 100 km out, H39).
    vec3 at=abs(diffuseProbePosition(probe));
    float maximum=max(distance-max(distance*1e-6,max(max(at.x,at.y),at.z)*(1./1048576.)),0);
    if(diffuseConnectivity==3u)
        return diffuseCellBlocked(cell,diffuseProbePosition(probe),direction,maximum);
    if(diffuseConnectivity==2u)
        return raySegmentVisibilityWorld(diffuseProbePosition(probe),direction,maximum)==0;
    if(diffuseConnectivity==1u || diffuseConnectivity==4u) {
        uvec4 keys[4]=uvec4[4](diffuseProbes[probe].candidates[a.y*8+a.x],
                              diffuseProbes[probe].candidates[b.y*8+b.x],
                              diffuseProbes[probe].candidates[c.y*8+c.x],
                              diffuseProbes[probe].candidates[d.y*8+d.x]);
        for(uint i=0u;i<4u;++i) {
            if(keys[i].w==0xffffffffu)continue;
            bool duplicate=false;
            for(uint j=0u;j<i;++j)duplicate=duplicate || keys[j].w==keys[i].w;
            keys[i].z&=~diffuseTriangleOnly;
            if(!duplicate && swCachedObjectWorld(keys[i],diffuseProbePosition(probe),direction,maximum))return true;
        }
        return false;
    }
    // Check the captured triangles first. Subdivided panels can have a blocking
    // neighbor between the four capture directions, even on a solid wall.
    if(swCachedSurface(uvec4(first,0u),origin,direction,maximum))return true;
    // Neighboring capture directions often hit the same primitive. Do not
    // reload its vertices, transform it and intersect it repeatedly.
    if(any(notEqual(second,first)) && swCachedSurface(uvec4(second,0u),origin,direction,maximum))return true;
    if(any(notEqual(third,first)) && any(notEqual(third,second)) &&
       swCachedSurface(uvec4(third,0u),origin,direction,maximum))return true;
    if(any(notEqual(fourth,first)) && any(notEqual(fourth,second)) && any(notEqual(fourth,third)) &&
       swCachedSurface(uvec4(fourth,0u),origin,direction,maximum))return true;
#ifndef OVR_WGSL
    if(diffuseConnectivity==6u) {
        uvec4 keys[4]=uvec4[4](diffuseProbes[probe].candidates[a.y*8+a.x],
                               diffuseProbes[probe].candidates[b.y*8+b.x],
                               diffuseProbes[probe].candidates[c.y*8+c.x],
                               diffuseProbes[probe].candidates[d.y*8+d.x]);
        for(uint i=0u;i<4u;++i) {
            if((keys[i].z&diffuseTriangleOnly)!=0u || keys[i].w==0xffffffffu)continue;
            bool duplicate=false;
            for(uint j=0u;j<i;++j)duplicate=duplicate || keys[i].w==keys[j].w;
            if(!duplicate && diffusePlanarWitnessBlocked(keys[i],diffuseProbePosition(probe),origin,direction,maximum))return true;
        }
    }
#endif
    return false;
}
#endif
#ifdef OVR_DIFFUSE_VISIBILITY_MASK
layout(set=0,binding=23,std430) readonly buffer DiffuseVisibility {uint diffuseVisibilityMasks[];};
// World-space size of the receiver's pixel step, set by the caller (H50).
float diffuseReceiverFootprint=0.0;
#endif
#ifdef OVR_DIFFUSE_REFLECTION
// Probe reflection fallback (DDGI's glossy fallback): set diffuseReflectionDirection before diffuseIrradiance. It
// leaves in diffuseReflection.rgb the probes' cosine-filtered incoming radiance (irradiance/pi) from that direction,
// and in .a the fraction of their rays toward it that escaped to the environment, both under the gather's
// visibility weights. Without a contributing probe it is (0,0,0,1): the environment stays unoccluded.
// diffuseReflectionSky is the luminance of the sky part of .rgb.
vec3 diffuseReflectionDirection=vec3(0,0,1);
vec4 diffuseReflection=vec4(0,0,0,1);
float diffuseReflectionSky=0;
#endif
float diffuseCellWeight(vec3 f,uvec3 corner) {
    vec3 w=mix(1-f,f,vec3(corner));
    return w.x*w.y*w.z;
}
vec3 diffuseIrradiance(vec3 position,vec3 normal,vec3 geometric) {
#ifdef OVR_DIFFUSE_REFLECTION
    diffuseReflection=vec4(0,0,0,1);diffuseReflectionSky=0;
    vec4 reflectionSum=vec4(0);float reflectionWeights=0,reflectionSky=0;
#endif
    if(diffuseSchedule.z==0u)return vec3(0);
    float bias=min(min(diffuseSpacing.x,diffuseSpacing.y),diffuseSpacing.z)*.02;
    vec3 biased=position+geometric*bias;
    vec3 coordinate=(biased-diffuseOrigin.xyz)/diffuseSpacing.xyz;
    if(any(lessThan(coordinate,vec3(0))) ||
       any(greaterThan(coordinate,vec3(diffuseCounts.xyz-1u))))return vec3(0);
    uvec3 cell=min(uvec3(coordinate),diffuseCounts.xyz-2u);
    vec3 f=coordinate-vec3(cell),result=vec3(0);float weights=0;
#ifdef OVR_DIFFUSE_VISIBILITY_MASK
    uvec2 pixel=uvec2(gl_FragCoord.xy);
    uint width=uint(textureSize(surfaceIds,0).x);
    uint mask=diffuseVisibilityMasks[pixel.y*width+pixel.x];
    // H50: with bit 16 on the leaders' words, the mask pass skipped this
    // follower. Reuse the connections of a neighbouring 2x2 leader (one, two
    // or four sit next to it) that shares this cell and instance, for corners
    // both test, when the pixel footprint is small (the mask pass's follower
    // rule); unmatched followers rely on the moments. Trying every adjacent
    // leader instead of only the block's own one keeps object edges exact
    // (near_clipping 0.044 -> see guide H50).
    if(any(notEqual(pixel&1u,uvec2(0u)))) {
        uvec2 extent=uvec2(textureSize(surfaceIds,0));
        uvec2 base=pixel&~uvec2(1u);
        uint word=diffuseVisibilityMasks[base.y*width+base.x];
        if((word&(1u<<16u))!=0u) {
            mask=0u;
            uvec3 cells=diffuseCounts.xyz-1u;
            uint tag=(cell.z*cells.y+cell.y)*cells.x+cell.x+1u;
            uint instance=surfaceInstanceIndex(texelFetch(surfaceIds,ivec2(pixel),0).xy);
            bool small=diffuseReceiverFootprint<min(min(diffuseSpacing.x,diffuseSpacing.y),diffuseSpacing.z)*.0625;
            uvec2 step=pixel&1u;
            for(uint k=0u;k<4u && small;++k) {
                uvec2 offset=uvec2(k&1u,k>>1u)*2u*step;
                if((k&1u)!=0u && step.x==0u || (k&2u)!=0u && step.y==0u)continue;
                uvec2 leader=base+offset;
                if(any(greaterThanEqual(leader,extent)))continue;
                uint candidate=diffuseVisibilityMasks[leader.y*width+leader.x];
                if((candidate>>17u)==tag &&
                   surfaceInstanceIndex(texelFetch(surfaceIds,ivec2(leader),0).xy)==instance) {
                    mask=candidate&(candidate>>8u)&255u;break;
                }
            }
        }
    }
#endif
#if !defined(OVR_DIFFUSE_FIELD_WRITE) && !defined(OVR_DIFFUSE_VISIBILITY_MASK)
    uint fingerprint=diffuseConnectivity==3u?diffuseMapFingerprint():0u;
#endif
    // Keep the full cell stencil for camera receivers. Four tetrahedron corners
    // can leave a tilted surface with only back-facing or occluded probes even
    // when another corner has a clear connection. Both visibility preparation
    // and shading must use these same trilinear weights.
    for(uint i=0u;i<8u;++i) {
        uvec3 corner=uvec3(i&1u,(i>>1u)&1u,(i>>2u)&1u);
        uint probe=diffuseIndex(cell+corner);
        if(diffuseProbes[probe].state.x==0u)continue;
        // Bias selects an interpolation footprint, never a visibility target:
        // it may cross nearby geometry. Connect to the actual surface point.
        vec3 delta=position-diffuseProbePosition(probe);
        float distance=length(delta);
        vec3 direction=distance>1e-10?delta/distance:normal;
        float normalWeight=max(0,dot(geometric,-direction));
        float weight=diffuseCellWeight(f,corner)*normalWeight;
        if(weight==0)continue;
#ifndef OVR_DIFFUSE_FIELD_WRITE
#ifdef OVR_DIFFUSE_VISIBILITY_MASK
        if((mask&(1u<<i))!=0u)continue;
#else
        // Inline gathers (no mask pass) classify by the probe's connectivity
        // map first; a stale or absent map leaves every connection traced.
        uint mapped=diffuseConnectivity==3u?diffuseMapClassify(probe,fingerprint,geometric,direction,distance,bias,0.45):2u;
        if(mapped==1u)continue;
        if(mapped!=0u && diffuseProbeBlocked(probe,direction,distance,diffuseCellIndex(cell)))continue;
#endif
#endif
        vec2 moments=diffuseProbeDistance(probe,direction);
        float variance=max(moments.y-moments.x*moments.x,0);
        float behind=max(distance-moments.x-bias,0);
        float visibility=behind==0?1:variance/max(variance+behind*behind,1e-20);
        visibility*=visibility*visibility;
        // A probe behind the receiver's actual surface cannot illuminate its
        // front side. Use geometry here: normal maps must not admit a probe
        // through a wall or move the visibility query into its back side.
        float unoccludedWeight=weight;
        weight*=visibility;
        result+=diffuseProbeIrradiance(probe,normal)*weight;
#ifdef OVR_DIFFUSE_REFLECTION
        if(weight>0) {
            // The probe's distance moments toward the reflection, read as a mixture of rays that hit at one distance
            // h and rays that escaped (distance w, the ray limit): mean m = p w + (1 - p) h and second moment
            // s = p w^2 + (1 - p) h^2 give h = (m w - s) / (w - m) and the escaped fraction p = (m - h) / (w - h).
            // A far wall alone (all rays hit at 50 m of a 170 m limit) is closed, not 30% open.
            vec2 moments=diffuseProbeDistance(probe,diffuseReflectionDirection);
            float w=diffuseSpacing.w,m=min(moments.x,w);
            float h=clamp((m*w-moments.y)/max(w-m,w*1e-6),0,m);
            float open=m>=w*.999?1.:clamp((m-h)/max(w-h,w*1e-6),0,1);
            vec4 view=diffuseProbeTexels(probe,diffuseReflectionDirection);
            reflectionSum+=vec4(view.rgb,open)*weight;reflectionSky+=view.a*weight;
            reflectionWeights+=weight;
        }
#endif
#if !defined(OVR_DIFFUSE_FIELD_WRITE) && !defined(OVR_DIFFUSE_VISIBILITY_MASK)
        // The approximation attenuates energy rather than renormalizing a
        // cage of weakly visible probes into bright illumination through walls.
        weights+=(diffuseConnectivity==4u || diffuseConnectivity==6u)?unoccludedWeight:weight;
#else
        weights+=weight;
#endif
    }
    // Weights are relative interpolation support, not visibility confidence.
    // Wide, shallow cells produce very small valid normal-facing weights;
    // clamping their sum to a fixed threshold darkens a uniform sky in bands.
    // Blocked support still contributes no radiance, and the approximate path
    // retains its unoccluded denominator so weak visibility cannot gain energy.
#ifdef OVR_DIFFUSE_REFLECTION
    if(reflectionWeights>1e-20) {
        diffuseReflection=max(reflectionSum/reflectionWeights,vec4(0));
        diffuseReflectionSky=max(reflectionSky/reflectionWeights,0);
    }
#endif
    return max(result/max(weights,1e-20),vec3(0));
}
#endif
