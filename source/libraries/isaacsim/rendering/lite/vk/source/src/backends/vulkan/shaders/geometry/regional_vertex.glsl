// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_REGIONAL_VERTEX_GLSL
#define OVR_REGIONAL_VERTEX_GLSL
#include "../../../../../include/ovr/detail/regional_raster_layout.h"
// Shared scene geometry lives in set 4. Sets 0/1 remain available for
// lighting and materials, and bindings 4/5 remain reserved for motion.
#include "../surface_instance.glsl"
struct RegionalCluster { vec4 sphere; uvec4 geometry; uvec4 ancestry; };
struct RegionalPosition { vec3 position; uint source; };
layout(set=4,binding=6,std430) readonly buffer RegionalClusters { RegionalCluster regionalClusters[]; };
layout(set=4,binding=7,std430) readonly buffer RegionalReferences { uint regionalReferences[]; };
layout(set=4,binding=8,std430) readonly buffer RegionalPositions { RegionalPosition regionalPositions[]; };
#if defined(OVR_REGIONAL_RECONSTRUCT) || defined(OVR_REGIONAL_IMMUTABLE)
layout(set=4,binding=9,std430) readonly buffer RegionalTriangles { uint regionalTriangles[]; };
#elif !defined(OVR_REGIONAL_IMMUTABLE)
// The same requests consumed by RegionalWork; counts.x is the source instance.
struct RegionalRequest { uvec4 roots,counts; };
layout(set=4,binding=10,std430) readonly buffer RegionalRequests { RegionalRequest regionalRequests[]; };
layout(set=4,binding=11,std430) readonly buffer RegionalSelected { uvec2 regionalSelected[]; };
#endif
#ifndef OVR_REGIONAL_SOURCE_EXTERNAL
layout(set=4,binding=1,std430) readonly buffer RegionalSource { float regionalSource[]; };
layout(set=4,binding=3,std430) readonly buffer RegionalInstances { uvec4 regionalInstances[]; };
SurfaceInstance regionalInstance(uint index) { return OVR_INSTANCE_LOAD(regionalInstances,index); }
#endif
struct RegionalAddress { uint source,derived,instance,cluster; };
// Publication relocates cluster/reference/derived addresses once. Visibility
// reconstruction therefore needs no transient per-frame request/work lookup.
RegionalAddress regionalClusterAddress(uint cluster,uint local,uint instance) {
    uint ref=regionalReferences[regionalClusters[cluster].geometry.x+local];
    uint derived=0xffffffffu;
    if((ref&0x80000000u)!=0u) {
        derived=ref&0x7fffffffu;
        ref=regionalPositions[derived].source;
    }
    return RegionalAddress(ref,derived,instance,cluster);
}
#ifdef OVR_REGIONAL_RECONSTRUCT
RegionalAddress regionalTriangleAddress(uint identity,uint corner,uint instance) {
    uint cluster=(identity&0x7fffffffu)>>7u;
    uint at=(identity&127u)*3u+corner;
    uint word=regionalTriangles[regionalClusters[cluster].geometry.z+at/4u];
    return regionalClusterAddress(cluster,(word>>((at%4u)*8u))&255u,instance);
}
#elif !defined(OVR_REGIONAL_IMMUTABLE)
RegionalAddress regionalAddress(uint encoded,uint workCapacity) {
    uvec2 selected=regionalSelected[workCapacity+(encoded>>7u)];
    return regionalClusterAddress(selected.y,encoded&127u,regionalRequests[selected.x].counts.x);
}
#else
RegionalAddress regionalAddress(uint encoded,uint instance) {
    return regionalClusterAddress(encoded>>7u,encoded&127u,instance);
}
RegionalAddress regionalProvokingAddress(uint encoded,uint instance) {
    uint cluster=encoded>>OVR_REGIONAL_PROVOKING_SHIFT;
    uint local=encoded&127u;
    if((encoded&OVR_REGIONAL_PROVOKING_VERTEX_BIT)==0u) {
        uint at=local*3u;
        uint word=regionalTriangles[regionalClusters[cluster].geometry.z+at/4u];
        local=(word>>((at%4u)*8u))&255u;
    }
    return regionalClusterAddress(cluster,local,instance);
}
RegionalAddress regionalRasterAddress(uint encoded,uint instance,uint control) {
    return (control&OVR_RASTER_REGIONAL_PROVOKING_BIT)!=0u
        ? regionalProvokingAddress(encoded,instance) : regionalAddress(encoded,instance);
}
#endif
vec3 regionalRead3(uint offset) {
    return vec3(regionalSource[offset],regionalSource[offset+1u],regionalSource[offset+2u]);
}
vec3 regionalPosition(RegionalAddress address,bool split) {
    return address.derived!=0xffffffffu ? regionalPositions[address.derived].position :
        regionalRead3(address.source*(split?3u:11u));
}
vec3 regionalNormal(RegionalAddress address,uint vertexCount,bool split) {
    return regionalRead3(split?vertexCount*3u+address.source*3u:address.source*11u+6u);
}
vec3 regionalColor(RegionalAddress address,uint vertexCount,bool split) {
    return regionalRead3(split?vertexCount*6u+address.source*5u:address.source*11u+3u);
}
vec2 regionalUv(RegionalAddress address,uint vertexCount,bool split) {
    uint offset=split?vertexCount*6u+address.source*5u+3u:address.source*11u+9u;
    return vec2(regionalSource[offset],regionalSource[offset+1u]);
}
#endif
