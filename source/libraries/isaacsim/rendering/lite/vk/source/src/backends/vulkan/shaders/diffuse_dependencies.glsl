// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "software_bounds.glsl"
// Compute-only dependency arena. Each probe retains all four captures that
// contributed to its current irradiance, including primary misses. A miss
// can become a hit, and a removed caster can expose a secondary light path.
layout(set=0,binding=22,std430) buffer DiffuseDependencies { uvec4 diffuseDependencies[]; };
// The count of changed objects this update (phase 3 appends their records). WGSL atomics act on scalar u32
// storage, and WebGPU forbids a second, aliasing view of a writable buffer, so WebGPU builds (OVR_WGSL) keep the
// count in its own buffer instead of record 1's w.
#ifdef OVR_WGSL
layout(set=0,binding=41,std430) buffer DiffuseChangeCounter { uint diffuseChangeCounter; };
#define diffuseChangeCount() diffuseChangeCounter
#define diffuseChangeClaim() atomicAdd(diffuseChangeCounter,1u)
#define diffuseChangeReset() diffuseChangeCounter=0u
#else
#define diffuseChangeCount() diffuseDependencies[1].w
#define diffuseChangeClaim() atomicAdd(diffuseDependencies[1].w,1u)
#define diffuseChangeReset() diffuseDependencies[1].w=0u
#endif
// Bitwise comparison preserves integer texture IDs and arbitrary float bits.
layout(set=3,binding=4,std430) readonly buffer DiffuseCurrentRecords { uvec4 diffuseCurrentRecords[]; };
// The dependency snapshot remains a logical interleaved record, while the
// input table stores every matrix before the material tails. Preserve raw bits
// and field numbering so matrix/coverage edits invalidate the correct object.
uvec4 diffuseCurrentRecord(uint instance,uint field) {
    uint word=field<4u?instance*4u+field:
        OVR_INSTANCE_MATERIAL_BASE(diffuseCurrentRecords,instance)+field-4u;
    return diffuseCurrentRecords[word];
}
uint diffuseRequest(uint probe) { return diffuseDependencies[1].x+probe; }
uint diffuseQueue(uint group) { return diffuseDependencies[1].y+group; }
uint diffuseConnection(uint probe,uint capture,uint lane) {
    return diffuseDependencies[1].z+(probe*256u+capture*64u+lane)*4u;
}
vec3 diffuseRay(uint ray,uint iteration,uint probe);
// The tree prefix retains initialization and global-reset flags. Cached
// intersections and radiance use FP32 records independent of the camera origin.
bool diffuseResetRays() {return (diffuseDependencies[diffuseDependencies[4].w].w&2u)!=0u;}
// Lighting-only edit: retained hits stay, their radiance does not.
bool diffuseRelight() {return (diffuseDependencies[diffuseDependencies[4].w].w&4u)!=0u;}
// Light change serials follow the change tree (DiffuseIrradianceField
// lightChangeBytes): x = this update's serial, y = light capacity, then one
// serial per light, the update in which that light last changed.
uint diffuseLightChangeBase() {
    uint objects=max(diffuseDependencies[0].x,1u);
    uint leaves=objects<=1u?1u:(1u<<uint(findMSB(objects-1u)+1));
    return diffuseDependencies[4].w+leaves*4u-1u;
}
uint diffuseUpdateSerial() {return diffuseDependencies[diffuseLightChangeBase()].x&0x7fffu;}
// A visibility computed at update `stamp` (15 bits) still holds for light `id`
// if the light has not changed since. The host forces every light to change
// at least every 16384 updates, which keeps the wrapped comparison sound.
bool diffuseLightCurrent(uint id,uint stamp) {
    uint base=diffuseLightChangeBase();
    if(id>=diffuseDependencies[base].y)return false;
    uint changed=diffuseDependencies[base+1u+id/4u][id%4u]&0x7fffu;
    return ((stamp-changed)&0x7fffu)<0x4000u;
}
uint diffuseScratch() { return diffuseDependencies[0].w+diffuseDependencies[0].x*5u; }
uint diffuseScratchRay(uint group,uint ray) {
    return diffuseScratch()+1u+(ray*update.budget+group)*4u;
}
uint diffuseRayQueue() {return diffuseScratch()+1u+update.axis*update.axis*update.axis*256u;}
uint diffuseRayJobWord(uint kind,uint index) {
    return diffuseRayQueue()+3u+kind*update.axis*update.axis*update.axis*16u+index/4u;
}
#ifndef OVR_WGSL // Queued rays serve the staged update, which WebGPU builds do not run.
void diffuseEnqueueRay(uint kind,uint job) {
    uint index=atomicAdd(diffuseDependencies[diffuseRayQueue()][kind],1u);
    diffuseDependencies[diffuseRayJobWord(kind,index)][index%4u]=job;
}
#endif
SoftwareNode diffuseObjectBounds(SoftwareNode mesh,mat4 transform) {
    SoftwareNode result=SoftwareNode(vec3(3.402823466e38),mesh.valid,vec3(-3.402823466e38),0u);
    if(mesh.valid==0u)return result;
    bool affine=transform[0].w==0 && transform[1].w==0 && transform[2].w==0 && transform[3].w==1;
    for(uint c=0u;c<4u;++c)
        if(any(isnan(transform[c])) || any(isinf(transform[c])))affine=false;
    if(!affine) {
        if(!swProjectiveBounds(mesh.low,mesh.high,transform,vec3(0),result.low,result.high))
            return SoftwareNode(vec3(-3.402823466e38),1u,vec3(3.402823466e38),0u);
    } else for(uint corner=0u;corner<8u;++corner) {
        vec3 position=mix(mesh.low,mesh.high,bvec3((corner&1u)!=0u,(corner&2u)!=0u,(corner&4u)!=0u));
        vec3 world=(transform*vec4(position,1)).xyz;
        result.low=min(result.low,world);result.high=max(result.high,world);
    }
    // Cover source-origin bias and floating-point endpoint uncertainty.
    vec3 margin=vec3(min(min(diffuseSpacing.x,diffuseSpacing.y),diffuseSpacing.z)*.0002)+
                max(abs(result.low),abs(result.high))*4e-6+vec3(1e-6);
    result.low-=margin;result.high+=margin;
    return result;
}
SoftwareNode diffuseChangeNode(uint node) {
    uint p=diffuseDependencies[4].w+1u+node*2u;
    uvec4 a=diffuseDependencies[p],b=diffuseDependencies[p+1u];
    return SoftwareNode(uintBitsToFloat(a.xyz),a.w,uintBitsToFloat(b.xyz),b.w);
}
void diffuseStoreChangeNode(uint node,SoftwareNode box) {
    uint p=diffuseDependencies[4].w+1u+node*2u;
    diffuseDependencies[p]=uvec4(floatBitsToUint(box.low),box.valid);
    diffuseDependencies[p+1u]=uvec4(floatBitsToUint(box.high),box.index);
}
void diffuseBuildChangeLeaf(uint leaf) {
    if(leaf>swScene[1] || diffuseChangeCount()==0u || (update.changed&1u)!=0u)return;
    // An invisible current leaf still has an object ID. Old geometry must
    // remain a dependency when opacity is removed or an object moves away.
    uint object=swSceneNode(swScene[1]+leaf).index;
    SoftwareNode box=SoftwareNode(vec3(3.402823466e38),0u,vec3(-3.402823466e38),0u);
    if(object<swScene[0]) {
        uint marker=diffuseDependencies[diffuseDependencies[0].z+object*15u+14u].w;
        if(marker!=0u) {
            uint p=diffuseDependencies[0].w+(marker-1u)*5u;
            for(uint side=0u;side<2u;++side) {
                uvec4 a=diffuseDependencies[p+side*2u],b=diffuseDependencies[p+side*2u+1u];
                if(a.w!=0u) {
                    box.low=min(box.low,uintBitsToFloat(a.xyz));
                    box.high=max(box.high,uintBitsToFloat(b.xyz));box.valid=1u;
                }
            }
            if(box.valid!=0u)box.valid|=diffuseDependencies[p+4u].y<<1u;
            box.index=marker-1u;
        }
    }
    diffuseStoreChangeNode(swScene[1]+leaf,box);
}
void diffuseBuildChangeParent(uint level,uint lane) {
    if(diffuseChangeCount()==0u || (update.changed&1u)!=0u)return;
    uint count=(swScene[1]+1u)>>(level+1u);
    if(lane>=count)return;
    uint node=count-1u+lane;
    SoftwareNode a=diffuseChangeNode(node*2u+1u),b=diffuseChangeNode(node*2u+2u);
    SoftwareNode box=a.valid==0u?b:b.valid==0u?a:
        SoftwareNode(min(a.low,b.low),a.valid|b.valid,max(a.high,b.high),0u);
    diffuseStoreChangeNode(node,box);
}
// The tree's top levels (64 parents or fewer, from `level` up to the root)
// in one workgroup: each level reads its children from shared memory instead
// of waiting for a dispatch per level.
shared SoftwareNode diffuseChangeTail[64];
void diffuseBuildChangeTail(uint level,uint lane) {
    // Without changes every lane still runs the level loop: WGSL requires its barriers in workgroup-uniform
    // control flow, and the change count is buffer data.
    bool build=diffuseChangeCount()!=0u && (update.changed&1u)==0u;
    for(uint count=(swScene[1]+1u)>>(level+1u),first=1u;count>0u;count/=2u,first=0u) {
        SoftwareNode box;
        if(build && lane<count) {
            uint node=count-1u+lane;
            SoftwareNode a=first!=0u?diffuseChangeNode(node*2u+1u):diffuseChangeTail[lane*2u];
            SoftwareNode b=first!=0u?diffuseChangeNode(node*2u+2u):diffuseChangeTail[lane*2u+1u];
            box=a.valid==0u?b:b.valid==0u?a:
                SoftwareNode(min(a.low,b.low),a.valid|b.valid,max(a.high,b.high),0u);
            diffuseStoreChangeNode(node,box);
        }
        barrier();
        if(build && lane<count)diffuseChangeTail[lane]=box;
        barrier();
    }
}
bool diffuseChangeSegment(vec3 origin,vec3 direction,float maximum,bool geometryOnly) {
    uint node=0u;
    while(node!=0xffffffffu) {
        SoftwareNode box=diffuseChangeNode(node);
        if((geometryOnly && (box.valid&6u)==0u) || !swBox(box,origin,direction,maximum)) {
            node=swNext(node);continue;
        }
        if(node<swScene[1]){node=node*2u+1u;continue;}
        // Test the two endpoints separately: a teleport must not invalidate
        // every ray between the caster's old and new positions.
        uint p=diffuseDependencies[0].w+box.index*5u;
        for(uint side=0u;side<2u;++side) {
            uvec4 a=diffuseDependencies[p+side*2u],b=diffuseDependencies[p+side*2u+1u];
            if(swBox(SoftwareNode(uintBitsToFloat(a.xyz),a.w,uintBitsToFloat(b.xyz),0u),
                     origin,direction,maximum))return true;
        }
        node=swNext(node);
    }
    return false;
}
// Both answers of diffuseChangeSegment in one walk: returns whether a
// geometric change crosses the segment; `changed` also counts other changes.
bool diffuseChangeSegmentBoth(vec3 origin,vec3 direction,float maximum,out bool changed) {
    changed=false;
    uint node=0u;
    while(node!=0xffffffffu) {
        SoftwareNode box=diffuseChangeNode(node);
        if(!swBox(box,origin,direction,maximum)){node=swNext(node);continue;}
        if(node<swScene[1]){node=node*2u+1u;continue;}
        bool geometric=(box.valid&6u)!=0u;
        if(!changed || geometric) {
            uint p=diffuseDependencies[0].w+box.index*5u;
            for(uint side=0u;side<2u;++side) {
                uvec4 a=diffuseDependencies[p+side*2u],b=diffuseDependencies[p+side*2u+1u];
                if(swBox(SoftwareNode(uintBitsToFloat(a.xyz),a.w,uintBitsToFloat(b.xyz),0u),
                         origin,direction,maximum)) {
                    changed=true;
                    if(geometric)return true;
                    break;
                }
            }
        }
        node=swNext(node);
    }
    return false;
}
bool diffusePathAffected(uint probe,uint capture,uint lane,SoftwareNode bounds,out bool primary) {
    uint p=diffuseConnection(probe,capture,lane);
    vec3 direction=diffuseRay(lane,capture,probe);
    float maximum=uintBitsToFloat(diffuseDependencies[p+1u].z);
    uint instance=diffuseDependencies[p].y;
    vec3 origin=diffuseProbePosition(probe);
    bool changed=false;
    primary=swBox(bounds,origin,direction,maximum) && diffuseChangeSegmentBoth(origin,direction,maximum,changed);
    if(changed)return true;
    if(instance==0xffffffffu || (diffuseChangeNode(0u).valid&6u)==0u)return false;
    vec3 hit=origin+direction*maximum;
#ifdef OVR_DIFFUSE_TRANSPORT
    if(diffuseTransportAffected(probe,capture,lane,hit,bounds))return true;
#endif
    if(lighting.renderControl.w<.5)return false;
    // Lighting edits invalidate globally. During geometry-only updates these
    // are exactly the same sources used by the retained captures. Testing
    // potential connections conservatively also covers previously occluded
    // connections; storing only successful visibility would miss unblocking.
    uint flags=diffuseDependencies[p+2u].w;
    bool recorded=(flags&16u)==0u;
    for(uint slot=0u;slot<(recorded?4u:clusters.counts.x);++slot) {
        uint packed=slot<2u?diffuseDependencies[p+1u].w:diffuseDependencies[p+3u].w;
        uint i=recorded?(packed>>((slot&1u)*16u))&65535u:slot;
        if(i==65535u && recorded)continue;
        LightRecord light=lights[i];
        if(light.axisU.w==0)continue;
        vec3 delta=light.positionRange.xyz-hit;
        float maximum=light.intensityType.w>.5?length(delta):diffuseSpacing.w;
        vec3 direction=light.intensityType.w>.5?delta/max(maximum,1e-20):-light.directionOuter.xyz;
        if(swBox(bounds,hit,direction,maximum) && diffuseChangeSegment(hit,direction,maximum,true))return true;
    }
    if(lighting.shadowParams.z>.5 && any(greaterThan(lighting.keyRadiance.rgb,vec3(0)))) {
        vec3 direction=lighting.keyDirection.xyz;
        // The source evaluator falls back to the sampled surface normal.
        // Without retaining that normal, conservatively refresh this probe.
        if(dot(direction,direction)<=1e-20)return true;
        if(dot(direction,direction)>1e-20 && swBox(bounds,hit,normalize(direction),diffuseSpacing.w) &&
           diffuseChangeSegment(hit,normalize(direction),diffuseSpacing.w,true))return true;
    }
    vec3 sky=uintBitsToFloat(diffuseDependencies[p+2u].xyz);
    if(dot(sky,sky)>0)sky=normalize(sky); // Length carries the cached visibility.
    return dot(sky,sky)>0 && swBox(bounds,hit,sky,diffuseSpacing.w) &&
           diffuseChangeSegment(hit,sky,diffuseSpacing.w,true);
}
void diffuseCompareObject(uint object) {
    if(object>=swScene[0] || object>=diffuseDependencies[0].x)return;
    uint old=diffuseDependencies[0].z+object*15u;
    diffuseDependencies[old+14u].w=0u;
    if((update.changed&2u)==0u && diffuseDependencies[2].y!=0u && diffuseSchedule.z!=0u)return;
    uvec4 item=swObject(object);
    // Retry complete placement if the initial geometry had no finite bounds.
    bool changed=diffuseDependencies[2].y==0u || diffuseSchedule.z==0u;
    uint kind=changed?3u:0u; // transform/coverage; RGB edits affect radiance only
    for(uint i=0u;i<13u;++i) {
        bvec4 difference=notEqual(diffuseDependencies[old+i],diffuseCurrentRecord(item.y,i));
        changed=changed || any(difference);
        if(i<4u && any(difference))kind|=1u;
        if((i==4u && difference.w) || (i==9u && (difference.y || difference.z)) ||
           (i==10u && (difference.z || difference.w)))kind|=2u;
    }
    if(!changed)return;
    SoftwareNode mesh=swGeometryNode(swMesh(item.x).node);
    SoftwareNode current=diffuseObjectBounds(mesh,swInstanceTransform(item.y));
    uint change=diffuseChangeClaim();
    uint outIndex=diffuseDependencies[0].w+change*5u;
    diffuseDependencies[outIndex]=diffuseDependencies[old+13u];
    diffuseDependencies[outIndex+1u]=diffuseDependencies[old+14u];
    diffuseDependencies[outIndex+2u]=uvec4(floatBitsToUint(current.low),current.valid);
    diffuseDependencies[outIndex+3u]=uvec4(floatBitsToUint(current.high),current.valid);
    diffuseDependencies[outIndex+4u]=uvec4(item.y,kind,0,0);
    for(uint i=0u;i<13u;++i)diffuseDependencies[old+i]=diffuseCurrentRecord(item.y,i);
    diffuseDependencies[old+13u]=diffuseDependencies[outIndex+2u];
    diffuseDependencies[old+14u]=diffuseDependencies[outIndex+3u];
    diffuseDependencies[old+14u].w=change+1u;
    if(diffuseProfile)diffuseStatsAdd(0u,1u);
}
layout(constant_id=55) const bool diffuseCooperativeDependencies=true;
shared uint diffuseAffected[64];
void diffuseClassifyProbe(uint index) {
    uint lane=gl_LocalInvocationID.x;
    uint probe=diffuseCooperativeDependencies?gl_WorkGroupID.x:index;
    uint total=diffuseCounts.x*diffuseCounts.y*diffuseCounts.z;
    // A workgroup past the grid still reaches the cooperative barrier: WGSL requires it in workgroup-uniform
    // control flow, and the grid extent is buffer data.
    bool inGrid=probe<total;
    bool affected=inGrid && ((update.changed&1u)!=0u || diffuseResetRays());
    uint captures=inGrid?min(diffuseProbes[probe].state.z,4u):0u;
    // No retained contribution needs checking; its initial request remains.
    uvec4 low=diffuseDependencies[3],high=diffuseDependencies[4];
    SoftwareNode box=SoftwareNode(uintBitsToFloat(low.xyz),low.w,uintBitsToFloat(high.xyz),0u);
    // Check every retained ray slot, including older slots not currently in
    // the probe average. They may be reused when its next capture is scheduled.
    for(uint capture=0u;capture<4u && inGrid;++capture) {
        for(uint ray=diffuseCooperativeDependencies?lane:0u;ray<64u;ray+=diffuseCooperativeDependencies?64u:1u) {
            uint p=diffuseConnection(probe,capture,ray);
            uint flags=diffuseDependencies[p+2u].w;
            if((flags&8u)==0u)continue;
            if(diffuseResetRays()) {
                diffuseDependencies[p+2u].w=flags&~3u;
                continue;
            }
            if(diffuseRelight()) {
                flags&=~2u;
                diffuseDependencies[p+2u].w=flags;
            }
            if(box.valid==0u)continue;
            // Nothing left to clear: an earlier change already invalidated
            // this ray (and bumped the probe's generation if it contributed;
            // a fresh capture leaves every retained ray valid), so its result
            // cannot change the flags or the restart. Moving geometry leaves
            // most pending probes' rays here.
            if((flags&(1u|2u|64u|128u|256u))==0u)continue;
            bool primary=false;
            bool changed=diffusePathAffected(probe,capture,ray,box,primary);
            if(primary)flags&=~1u;
            if(changed)flags&=~(2u|64u|128u|256u); // Radiance; retained sky, transport and light visibility.
            diffuseDependencies[p+2u].w=flags;
            if(capture<captures)affected=affected || changed;
        }
    }
    if(diffuseCooperativeDependencies) {
        diffuseAffected[lane]=uint(affected);
        barrier();
        if(lane!=0u)return;
        for(uint ray=0u;ray<64u;++ray)affected=affected || diffuseAffected[ray]!=0u;
    }
    if(affected) {
        uint request=diffuseRequest(probe);
        diffuseDependencies[request].x=4u;
        ++diffuseDependencies[request].y;
        if(diffuseProfile)diffuseStatsAdd(1u,1u);
    }
}
// Use complete world-space geometry, not the camera-relative, opacity-filtered
// traversal root. The initial dependency reduction already visits every object.
void diffusePlaceGrid(vec3 low,vec3 high,uint valid) {
    if(diffuseSchedule.z!=0u || swScene[0]==0u)return;
    // Camera focus (DiffuseIrradianceField::focus): a kitchen inside a site
    // kilometres across needs its probes in the kitchen, not across the site.
    if(update.focusLow.w>0 && valid!=0u) {
        vec3 l=max(low,update.focusLow.xyz),h=min(high,update.focusHigh.xyz);
        // focusHigh.w 3: a placement grown around moving geometry
        // (DiffuseIrradianceField::focus): fit the box itself.
        if(update.focusHigh.w>2.5){l=update.focusLow.xyz;h=update.focusHigh.xyz;}
        if(all(lessThanEqual(l,h))){low=l;high=h;}
    }
    vec3 extent=high-low;
    float longest=max(max(extent.x,extent.y),extent.z);
    if(valid==0u || !(longest>0) || any(isnan(extent)) || any(isinf(extent))) {
        diffuseDispatch=uvec4(0,1,1,0);return;
    }
    float spacing=longest/float(update.axis-1u);
    // Fit each axis to the actual volume. Expanding short axes to
    // three longest-axis intervals can put every probe layer outside
    // a shallow room, leaving its receivers without connected light.
    // A small relative span keeps planar bounds well-conditioned.
    vec3 size=max(extent,vec3(longest*1e-4));
    diffuseCounts=uvec4(clamp(uvec3(ceil(size/spacing))+1u,uvec3(4),uvec3(update.axis)),update.axis);
    // Pad each axis by half a probe interval. A grid that ends exactly on the
    // bounds puts its outer probe layers on the outermost surfaces (an
    // object's top face, a lone object's every face), where they see no sky,
    // so those surfaces received no dome light at all. Half an interval keeps
    // the same probe counts, and a shallow room keeps its interior layers.
    size+=size/vec3(diffuseCounts.xyz-1u);
    diffuseOrigin=vec4(low-(size-extent)*.5,0);
    diffuseSpacing=vec4(size/vec3(diffuseCounts.xyz-1u),length(size)*2);
    diffuseSchedule=uvec4(0,diffuseCounts.x*diffuseCounts.y*diffuseCounts.z,1,1);
    // A previous attempt may have had no finite placement. Start captures and
    // cell support when a valid grid appears, even without a lighting edit.
    diffuseDependencies[diffuseDependencies[4].w].w|=2u;
    diffuseCells.w=0u;
}
shared vec3 diffuseChangedLow[64],diffuseChangedHigh[64];
shared uint diffuseChangedValid[64];
void diffuseUnionChanges(uint lane) {
    vec3 low=vec3(3.402823466e38),high=-low;uint valid=0u;
    for(uint c=lane;c<diffuseChangeCount();c+=64u) {
        uint change=diffuseDependencies[0].w+c*5u;
        for(uint side=0u;side<2u;++side) {
            uvec4 a=diffuseDependencies[change+side*2u],b=diffuseDependencies[change+side*2u+1u];
            if(a.w==0u)continue;
            low=min(low,uintBitsToFloat(a.xyz));high=max(high,uintBitsToFloat(b.xyz));valid=1u;
        }
    }
    diffuseChangedLow[lane]=low;diffuseChangedHigh[lane]=high;diffuseChangedValid[lane]=valid;
    barrier();
    for(uint size=32u;size>0u;size/=2u) {
        if(lane<size) {
            diffuseChangedLow[lane]=min(diffuseChangedLow[lane],diffuseChangedLow[lane+size]);
            diffuseChangedHigh[lane]=max(diffuseChangedHigh[lane],diffuseChangedHigh[lane+size]);
            diffuseChangedValid[lane]|=diffuseChangedValid[lane+size];
        }
        barrier();
    }
    if(lane==0u) {
        diffuseDependencies[3]=uvec4(floatBitsToUint(diffuseChangedLow[0]),diffuseChangedValid[0]);
        diffuseDependencies[4]=uvec4(floatBitsToUint(diffuseChangedHigh[0]),diffuseDependencies[4].w);
        diffusePlaceGrid(diffuseChangedLow[0],diffuseChangedHigh[0],diffuseChangedValid[0]);
    }
}
// The round-robin queue of probes with pending work, from the cursor on.
// Each lane scans one contiguous chunk of the rotated order (counts, then a
// prefix over lanes, then its selections), so the queue, cursor and backlog
// equal a serial scan's while 64 lanes overlap the request loads.
shared uint diffuseCompactCount[64],diffuseCompactWork[64];
shared uint diffuseCompactCursor;
void diffuseCompact(uint lane) {
    uint total=diffuseCounts.x*diffuseCounts.y*diffuseCounts.z;
    uint start=diffuseSchedule.x,budget=update.budget;
    uint chunk=(total+63u)/64u;
    uint first=min(lane*chunk,total),last=min(first+chunk,total);
    uint count=0u,work=0u;
    for(uint i=first;i<last;++i) {
        uint w=diffuseDependencies[diffuseRequest((start+i)%total)].x;
        work+=w;count+=uint(w>0u);
    }
    diffuseCompactCount[lane]=count;diffuseCompactWork[lane]=work;
    if(lane==0u)diffuseCompactCursor=start;
    barrier();
    uint before=0u,selected=0u,remaining=0u;
    for(uint l=0u;l<64u;++l) {
        uint c=diffuseCompactCount[l];
        if(l<lane)before+=c;
        selected+=c;remaining+=diffuseCompactWork[l];
    }
    selected=min(selected,budget);
    if(before<selected && count>0u) {
        uint index=before;
        for(uint i=first;i<last && index<selected;++i) {
            uint probe=(start+i)%total;
            if(diffuseDependencies[diffuseRequest(probe)].x==0u)continue;
            diffuseDependencies[diffuseQueue(index)].x=probe;
            if(++index==selected)diffuseCompactCursor=(probe+1u)%total;
        }
    }
    barrier();
    if(lane!=0u)return;
    diffuseDependencies[2]=uvec4(diffuseChangeCount(),1u,selected,diffuseCompactCursor);
    diffuseSchedule.y=remaining;
    diffuseDispatch=uvec4(selected,1,1,0);
    if(diffuseStagedUpdates)
        diffuseDependencies[diffuseScratch()]=uvec4((selected+31u)/32u,64,1,0);
}
