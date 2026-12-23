// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_CELL_CANDIDATES_GLSL
#define OVR_DIFFUSE_CELL_CANDIDATES_GLSL
// Each convex probe cell covers all eight receiver-to-corner connections.
// Bounds stay in world space; object IDs stay independent of per-slot TLAS
// leaf ordering. Two vectors retain one conservative bounds/object record.
uint diffuseCellIndex(uvec3 cell) {
    uvec3 counts=diffuseCounts.xyz-1u;
    return (cell.z*counts.y+cell.y)*counts.x+cell.x;
}
SoftwareNode diffuseCellBounds(uint index) {
    uvec3 counts=diffuseCounts.xyz-1u;
    uvec3 cell=uvec3(index%counts.x,(index/counts.x)%counts.y,index/(counts.x*counts.y));
    vec3 low=diffuseOrigin.xyz+vec3(cell)*diffuseSpacing.xyz;
    vec3 high=diffuseOrigin.xyz+vec3(cell+1u)*diffuseSpacing.xyz;
    // Cell selection uses a normal offset of 2% of the minimum spacing.
    // Include the actual surface endpoint as well as the interpolation point,
    // so candidate queries and dirty dependencies cover the entire segment.
    vec3 margin=max(abs(low),abs(high))*4e-6+vec3(1e-6)+
                vec3(min(min(diffuseSpacing.x,diffuseSpacing.y),diffuseSpacing.z)*.0202);
    return SoftwareNode(low-margin,1u,high+margin,0u);
}
bool diffuseBoxesOverlap(SoftwareNode a,SoftwareNode b) {
    return a.valid!=0u && b.valid!=0u &&
        all(lessThanEqual(a.low,b.high)) && all(lessThanEqual(b.low,a.high));
}
uint diffuseCellRecord(uint index) {
    return diffuseCells.x+1u+index*(1u+(diffuseCells.y*2u-1u)*2u);
}
// H34: connectivity guards against walls between a probe and its receiver.
// An object smaller than this fraction of the grid's nominal (largest)
// probe spacing on every axis, a grass blade or a pebble, cannot separate
// them; its small-scale occlusion is the distance moments' job. Blocking a
// whole connection on it darkened lod_dolly's grass field. 0 disables.
layout(constant_id=67) const float diffuseSmallObjects=.25;
float diffuseSmallObjectExtent() {
    return diffuseSmallObjects*max(max(diffuseSpacing.x,diffuseSpacing.y),diffuseSpacing.z);
}
#ifdef OVR_DIFFUSE_FIELD_WRITE
shared uint diffuseCellCount;
shared uint diffuseCellAffected;
shared SoftwareNode diffuseCellInput[128];
shared SoftwareNode diffuseCellTree[255];
shared uvec2 diffuseCellKeys[128];
// The cell builders keep lane-dependent early returns and shared-memory loop bounds around their barriers,
// which WGSL cannot express without workgroupUniformLoad. WebGPU builds have no cell candidates
// (diffuseCellsEnabled false).
#ifndef OVR_WGSL
uint diffuseCellExpand(uint x) {
    x=(x|(x<<16u))&0x030000ffu;x=(x|(x<<8u))&0x0300f00fu;
    x=(x|(x<<4u))&0x030c30c3u;return (x|(x<<2u))&0x09249249u;
}
void diffuseBuildCellHierarchy() {
    if(!diffuseCellsEnabled || !diffuseCellHierarchy || diffuseSchedule.z==0u)return;
    uint index=gl_WorkGroupID.x,lane=gl_LocalInvocationID.x;
    uvec3 counts=diffuseCounts.xyz-1u;
    if(index>=counts.x*counts.y*counts.z)return;
    uint p=diffuseCellRecord(index),capacity=diffuseCells.y;
    uvec4 header=diffuseDependencies[p];
    if(header.y!=2u)return;
    if(header.x>capacity) {
        if(lane==0u)diffuseDependencies[p].y=1u;
        return;
    }
    SoftwareNode cell=diffuseCellBounds(index);
    for(uint i=lane;i<capacity;i+=64u) {
        SoftwareNode box=SoftwareNode(vec3(3.402823466e38),0u,vec3(-3.402823466e38),0xffffffffu);
        if(i<header.x) {
            uvec4 a=diffuseDependencies[p+1u+i*2u],b=diffuseDependencies[p+2u+i*2u];
            box=SoftwareNode(uintBitsToFloat(a.xyz),a.w,uintBitsToFloat(b.xyz),b.w);
        }
        diffuseCellInput[i]=box;
        vec3 relative=clamp((.5*box.low+.5*box.high-cell.low)/max(cell.high-cell.low,vec3(1e-20)),0,1);
        uint key=0xffffffffu;
        if(box.valid!=0u && !any(isnan(relative)) && !any(isinf(relative))) {
            uvec3 q=uvec3(relative*1023);
            key=diffuseCellExpand(q.x)|(diffuseCellExpand(q.y)<<1u)|(diffuseCellExpand(q.z)<<2u);
        }
        diffuseCellKeys[i]=uvec2(key,i);
    }
    barrier();
    for(uint k=2u;k<=capacity;k*=2u)for(uint j=k/2u;j>0u;j/=2u) {
        for(uint i=lane;i<capacity;i+=64u) {
            uint other=i^j;if(other<=i)continue;
            uvec2 a=diffuseCellKeys[i],b=diffuseCellKeys[other];
            bool greater=a.x>b.x || (a.x==b.x && a.y>b.y);
            bool less=a.x<b.x || (a.x==b.x && a.y<b.y);
            if(((i&k)==0u && greater) || ((i&k)!=0u && less)) {
                diffuseCellKeys[i]=b;diffuseCellKeys[other]=a;
            }
        }
        barrier();
    }
    for(uint i=lane;i<capacity;i+=64u)
        diffuseCellTree[capacity-1u+i]=diffuseCellInput[diffuseCellKeys[i].y];
    barrier();
    for(uint parents=capacity/2u;parents>0u;parents/=2u) {
        for(uint i=lane;i<parents;i+=64u) {
            uint node=parents-1u+i;
            SoftwareNode a=diffuseCellTree[node*2u+1u],b=diffuseCellTree[node*2u+2u];
            diffuseCellTree[node]=a.valid==0u?b:b.valid==0u?a:
                SoftwareNode(min(a.low,b.low),1u,max(a.high,b.high),0u);
        }
        barrier();
    }
    for(uint i=lane;i<capacity*2u-1u;i+=64u) {
        SoftwareNode box=diffuseCellTree[i];
        diffuseDependencies[p+1u+i*2u]=uvec4(floatBitsToUint(box.low),box.valid);
        diffuseDependencies[p+2u+i*2u]=uvec4(floatBitsToUint(box.high),box.index);
    }
    memoryBarrierBuffer();barrier();
    if(lane==0u)diffuseDependencies[p].y=1u;
}
// Overlap of scene node index with the cell (with the leaves' world origin
// and float margin); a leaf that overlaps joins the cell's candidates.
bool diffuseCellConsider(SoftwareNode cell,uint outIndex,uint index,bool leaf) {
    SoftwareNode box=swSceneNode(index);
    if(box.valid==0u)return false;
    box.low+=swOrigin();box.high+=swOrigin();
    vec3 margin=max(abs(box.low),abs(box.high))*4e-6+vec3(1e-6);
    box.low-=margin;box.high+=margin;
    if(!diffuseBoxesOverlap(cell,box))return false;
    if(leaf) {
        // Every connection test skips objects below the small-object extent
        // (diffuseCellBlocked, the whole-scene fallback and the maps), so
        // listing them only overflowed dense cells into whole-scene rays
        // (Moore Lane: 37% of queued connections).
        if(diffuseSmallObjects>0 && all(lessThan(box.high-box.low,vec3(diffuseSmallObjectExtent()))))return true;
        uint entry=atomicAdd(diffuseCellCount,1u);
        if(entry<diffuseCells.y) {
            uint p=outIndex+1u+entry*2u;
            diffuseDependencies[p]=uvec4(floatBitsToUint(box.low),box.valid);
            diffuseDependencies[p+1u]=uvec4(floatBitsToUint(box.high),box.index);
        }
    }
    return true;
}
void diffuseBuildCell() {
    if(!diffuseCellsEnabled || diffuseSchedule.z==0u)return;
    uint index=gl_WorkGroupID.x,lane=gl_LocalInvocationID.x;
    uvec3 counts=diffuseCounts.xyz-1u;
    if(index>=counts.x*counts.y*counts.z)return;
    SoftwareNode cell=diffuseCellBounds(index);
    uint outIndex=diffuseCellRecord(index);
    // Radiance still checks complete paths. Receiver connectivity only
    // depends on geometry/coverage within this convex probe cell. Classify
    // each cell once, before scheduling per-pixel visibility evaluations.
    // A light edit (changed bit 2) leaves the geometry, and the cells, as they were.
    bool rebuild=(update.changed&5u)==1u;
    if(lane==0u)diffuseCellAffected=uint(diffuseCells.w==0u || rebuild);
    barrier();
    if(diffuseCells.w!=0u && !rebuild) {
        uvec4 a=diffuseDependencies[3],b=diffuseDependencies[4];
        SoftwareNode dirty=SoftwareNode(uintBitsToFloat(a.xyz),a.w,uintBitsToFloat(b.xyz),0u);
        // The union is a cheap rejection only: separated casters must not
        // invalidate the unchanged cells between their individual bounds.
        if(diffuseBoxesOverlap(cell,dirty)) {
            for(uint change=lane;change<diffuseChangeCount();change+=64u) {
                uint p=diffuseDependencies[0].w+change*5u;
                if((diffuseDependencies[p+4u].y&3u)==0u)continue;
                for(uint side=0u;side<2u;++side) {
                    uvec4 low=diffuseDependencies[p+side*2u],high=diffuseDependencies[p+side*2u+1u];
                    SoftwareNode bounds=SoftwareNode(uintBitsToFloat(low.xyz),low.w,uintBitsToFloat(high.xyz),0u);
                    if(diffuseBoxesOverlap(cell,bounds))atomicOr(diffuseCellAffected,1u);
                }
            }
        }
    }
    barrier();
    if(diffuseCellAffected==0u) {
        if(lane==0u)diffuseDependencies[outIndex].z=0u;
        return;
    }
    // Rebuilt support: the connectivity maps of its corner probes describe
    // the old geometry (diffuse_connectivity_map.glsl retraces them).
    if(lane<8u) {
        uvec3 at=uvec3(index%counts.x,(index/counts.x)%counts.y,index/(counts.x*counts.y));
        diffuseProbes[diffuseIndex(at+uvec3(lane&1u,(lane>>1u)&1u,lane>>2u))].connectivityState.x=0u;
    }
    if(lane==0u)diffuseCellCount=0u;
    barrier();
    // P4: each lane walks one depth-6 subtree of the scene heap and descends
    // only into nodes overlapping the cell. Scanning every leaf from every
    // cell cost ~180 ms per grid placement on dsx-interior. A parent's margin
    // (scaled by its larger magnitude) covers its children's, so the leaf set
    // is the scan's.
    uint internal=swScene[1];
    if(internal<127u) {
        for(uint leaf=lane;leaf<=internal;leaf+=64u)
            diffuseCellConsider(cell,outIndex,internal+leaf,true);
    } else {
        uint root=63u+lane,node=root;
        while(true) {
            if(diffuseCellConsider(cell,outIndex,node,node>=internal) && node<internal) {
                node=2u*node+1u;continue;
            }
            while(node!=root && (node&1u)==0u)node=(node-1u)/2u;
            if(node==root)break;
            ++node;
        }
    }
    barrier();
    if(lane==0u) {
        diffuseDependencies[outIndex]=uvec4(diffuseCellCount,diffuseCellHierarchy?2u:1u,1u,0u);
        diffuseCellsAdd(2u,1u);
    }
}
#endif
#else
layout(set=0,binding=22,std430)
#ifndef OVR_DIFFUSE_CELL_PROFILE
readonly
#endif
buffer DiffuseCellArena {uvec4 diffuseCellWords[];};
layout(constant_id=59) const bool diffuseCellProfile=false;
layout(constant_id=60) const bool diffuseCellHierarchy=false;
void diffuseCellEvent(uint counter) {
#ifdef OVR_DIFFUSE_CELL_PROFILE
    if(diffuseCellProfile)atomicAdd(diffuseCellWords[diffuseCells.x][counter],1u);
#endif
}
// Split candidate traversal (OVR_GI_RAY_SPLIT, visibility drains): part
// giCandidatePart of giCandidateParts tests the subtree at depth
// log2(parts) it is numbered for (flat lists: every parts-th candidate);
// only part 0 takes whole-scene fallbacks. Parts OR their results.
uint giCandidatePart=0u,giCandidateParts=1u;
bool giInSubtree(uint node,uint root) {
    if(node==0xffffffffu)return false;
    uint p=node+1u,r=root+1u;
    int lp=findMSB(p),lr=findMSB(r);
    return lp>=lr && (p>>uint(lp-lr))==r;
}
bool diffuseCellFallback(vec3 origin,vec3 direction,float maximum) {
    if(giCandidatePart!=0u)return false;
    diffuseCellEvent(1u);
    swSkipSmallerThan=diffuseSmallObjectExtent();
    bool blocked=raySegmentVisibilityWorld(origin,direction,maximum)==0;
    swSkipSmallerThan=0.0;
    return blocked;
}
bool diffuseCellBlocked(uint cell,vec3 origin,vec3 direction,float maximum) {
    diffuseCellEvent(0u);
    uint p=diffuseCellRecord(cell);
    if(diffuseCells.w==0u || diffuseCellWords[p].y!=1u ||
       diffuseCellWords[p].x>diffuseCells.y)
        return diffuseCellFallback(origin,direction,maximum);
    SoftwareNode bounds=diffuseCellBounds(cell);
    vec3 end=origin+direction*maximum;
    if(any(lessThan(origin,bounds.low)) || any(greaterThan(origin,bounds.high)) ||
       any(lessThan(end,bounds.low)) || any(greaterThan(end,bounds.high)))
        return diffuseCellFallback(origin,direction,maximum);
    uint count=diffuseCellWords[p].x;
    // Leaves fill the tree from the left: a cell's candidates sit in the
    // leftmost subtree of ceil(log2(count)) levels. Split that subtree, not
    // the whole tree, or small lists leave every part but the first empty.
    uint root=0u;
    if(giCandidateParts>1u && diffuseCellHierarchy) {
        uint levels=uint(findMSB(diffuseCells.y));
        uint used=count<=1u?0u:uint(findMSB(count-1u))+1u;
        uint depth=min(uint(findMSB(giCandidateParts)),used);
        if(giCandidatePart>=(1u<<depth))return false;
        root=((1u<<(levels-used+depth))+giCandidatePart)-1u;
    }
    uint i=diffuseCellHierarchy?root:giCandidatePart;
    while(diffuseCellHierarchy?giInSubtree(i,root):i<count) {
        uvec4 a=diffuseCellWords[p+1u+i*2u],b=diffuseCellWords[p+2u+i*2u];
        SoftwareNode box=SoftwareNode(uintBitsToFloat(a.xyz),a.w,uintBitsToFloat(b.xyz),b.w);
        if(!swBox(box,origin,direction,maximum)) {
            i=diffuseCellHierarchy?swNext(i):i+giCandidateParts;continue;
        }
        if(diffuseCellHierarchy && i<diffuseCells.y-1u){i=i*2u+1u;continue;}
        if(diffuseSmallObjects>0 && all(lessThan(box.high-box.low,vec3(diffuseSmallObjectExtent())))) {
            i=diffuseCellHierarchy?swNext(i):i+giCandidateParts;continue;
        }
        // Projective/singular input follows the complete-scene reference's
        // world-space fallback, including its coverage semantics.
        if(box.index>=swScene[0] || swInverse(box.index)[3][3]==0)
            return diffuseCellFallback(origin,direction,maximum);
        uvec4 object=swObject(box.index);
        diffuseCellEvent(2u);
        if(swCachedObjectWorld(uvec4(swMesh(object.x).first,object.y,object.z,box.index),
                               origin,direction,maximum)) {
            diffuseCellEvent(3u);
            return true;
        }
        i=diffuseCellHierarchy?swNext(i):i+giCandidateParts;
    }
    return false;
}
#endif
#endif
