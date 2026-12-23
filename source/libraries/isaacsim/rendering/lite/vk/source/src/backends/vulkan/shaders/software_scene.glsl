// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_SOFTWARE_SCENE_GLSL
#define OVR_SOFTWARE_SCENE_GLSL
#ifndef OVR_SOFTWARE_SET
#define OVR_SOFTWARE_SET 3
#endif
// Uint arenas retain record IDs as integers, including on devices flushing
// float denormals. Headers and mesh descriptors are immutable CPU metadata;
// bounds, inverses and spatial keys are exclusively GPU generated.
#ifdef OVR_SOFTWARE_BUILD
layout(set=OVR_SOFTWARE_SET,binding=0,std430) buffer SoftwareGeometry { uint swGeometry[]; };
layout(set=OVR_SOFTWARE_SET,binding=1,std430) buffer SoftwareScene { uint swScene[]; };
#else
layout(set=OVR_SOFTWARE_SET,binding=0,std430) readonly buffer SoftwareGeometry { uint swGeometry[]; };
layout(set=OVR_SOFTWARE_SET,binding=1,std430) readonly buffer SoftwareScene { uint swScene[]; };
#endif
layout(set=OVR_SOFTWARE_SET,binding=2,std430) readonly buffer SoftwareVertices { float swVertices[]; };
layout(set=OVR_SOFTWARE_SET,binding=3,std430) readonly buffer SoftwareIndices { uint swIndices[]; };
#include "surface_instance.glsl"
#define SoftwareInputInstance SurfaceInstance
layout(set=OVR_SOFTWARE_SET,binding=4,std430) readonly buffer SoftwareInputs { uvec4 swInputs[]; };
SoftwareInputInstance swInstance(uint index) { return OVR_INSTANCE_LOAD(swInputs,index); }
mat4 swInstanceTransform(uint index) { return OVR_INSTANCE_TRANSFORM(swInputs,index); }
struct SoftwareNode { vec3 low; uint valid; vec3 high; uint index; };
struct SoftwareMesh { uint first,count,node,leaf,task,leaves; };
SoftwareMesh swMesh(uint id) {
    uint p=swGeometry[3]+id*8u;
    return SoftwareMesh(swGeometry[p],swGeometry[p+1u],swGeometry[p+2u],
                        swGeometry[p+3u],swGeometry[p+4u],swGeometry[p+5u]);
}
SoftwareNode swGeometryNode(uint index) {
    uint p=swGeometry[4]+index*8u;
    return SoftwareNode(uintBitsToFloat(uvec3(swGeometry[p],swGeometry[p+1u],swGeometry[p+2u])),swGeometry[p+3u],
                        uintBitsToFloat(uvec3(swGeometry[p+4u],swGeometry[p+5u],swGeometry[p+6u])),swGeometry[p+7u]);
}
SoftwareNode swSceneNode(uint index) {
    uint p=swScene[2]+index*8u;
    return SoftwareNode(uintBitsToFloat(uvec3(swScene[p],swScene[p+1u],swScene[p+2u])),swScene[p+3u],
                        uintBitsToFloat(uvec3(swScene[p+4u],swScene[p+5u],swScene[p+6u])),swScene[p+7u]);
}
uvec4 swObject(uint id) {
    // z: cull, clockwise, common material, potentially blended material.
    uint p=swScene[4]+id*4u;
    return uvec4(swScene[p],swScene[p+1u],swScene[p+2u],swScene[p+3u]);
}
mat4 swInverse(uint id) {
    uint p=swScene[3]+id*16u;mat4 result;
    for(uint c=0u;c<4u;++c)result[c]=uintBitsToFloat(uvec4(swScene[p+c*4u],swScene[p+c*4u+1u],swScene[p+c*4u+2u],swScene[p+c*4u+3u]));
    return result;
}
vec3 swOrigin() {return uintBitsToFloat(uvec3(swScene[8],swScene[9],swScene[10]));}
vec3 swPosition(uint id) {
    uint p=id*swGeometry[7];return vec3(swVertices[p],swVertices[p+1u],swVertices[p+2u]);
}
uvec3 swTriangle(SoftwareMesh mesh,uint triangle) {
    uint p=mesh.first+triangle*3u;return uvec3(swIndices[p],swIndices[p+1u],swIndices[p+2u]);
}
// A balanced heap's stable depth-first successor needs no per-query stack.
uint swNext(uint node) {
    // In one-based heap numbering, trailing one bits are right-child edges.
    // Remove them together to find the next sibling, or zero at the root.
    // The all-ones path has no sibling and must not shift by findLSB(0)=-1.
    uint path=node+1u;
    int ascend=findLSB(~path);
    uint sibling=ascend<0?0u:path>>uint(ascend);
    return sibling==0u?0xffffffffu:sibling;
}
#ifdef OVR_SOFTWARE_BUILD
void swStoreNode(bool geometry,uint index,SoftwareNode node) {
    uvec3 lo=floatBitsToUint(node.low),hi=floatBitsToUint(node.high);
    if(geometry) {
        uint p=swGeometry[4]+index*8u;
        swGeometry[p]=lo.x;swGeometry[p+1u]=lo.y;swGeometry[p+2u]=lo.z;swGeometry[p+3u]=node.valid;
        swGeometry[p+4u]=hi.x;swGeometry[p+5u]=hi.y;swGeometry[p+6u]=hi.z;swGeometry[p+7u]=node.index;
    } else {
        uint p=swScene[2]+index*8u;
        swScene[p]=lo.x;swScene[p+1u]=lo.y;swScene[p+2u]=lo.z;swScene[p+3u]=node.valid;
        swScene[p+4u]=hi.x;swScene[p+5u]=hi.y;swScene[p+6u]=hi.z;swScene[p+7u]=node.index;
    }
}
void swStoreInverse(uint id,mat4 matrix) {
    uint p=swScene[3]+id*16u;
    for(uint c=0u;c<4u;++c) {
        uvec4 v=floatBitsToUint(matrix[c]);
        swScene[p+c*4u]=v.x;swScene[p+c*4u+1u]=v.y;swScene[p+c*4u+2u]=v.z;swScene[p+c*4u+3u]=v.w;
    }
}
#endif
#endif
