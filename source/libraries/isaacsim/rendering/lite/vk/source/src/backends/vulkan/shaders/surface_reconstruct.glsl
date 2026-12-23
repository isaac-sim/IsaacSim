// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Reconstruct the winning triangle, including helper positions from that same
// triangle. Ordinary IDs address the current source-index buffer; regional IDs
// address immutable published clusters. Both require geometry-generation and
// instance-lifetime validation before use as temporal correspondence keys.
// Neighboring pixels in the ID image may belong to unrelated meshes.
#include "surface_identity.glsl"
layout(set=4,binding=0) uniform usampler2D surfaceIds;
#ifdef OVR_SURFACE_MSAA
// The canonical single-sample identity remains available to compute consumers.
// Final color shades each distinct multisample identity once, broadcasting its
// result only to the samples whose coverage the identity pass established.
layout(set=4,binding=13) uniform usampler2DMS surfaceMultisampleIds;
#endif
layout(set=4,binding=1,std430) readonly buffer SurfaceVertices { float vertexWords[]; };
layout(set=4,binding=2,std430) readonly buffer SurfaceIndices { uint indexWords[]; };
#include "surface_instance.glsl"
layout(set=4,binding=3,std430) readonly buffer SurfaceInstances { uvec4 instanceRecords[]; };
SurfaceInstance surfaceInstance(uint index) { return OVR_INSTANCE_LOAD(instanceRecords,index); }
#ifdef OVR_REGIONAL_GEOMETRY
#define OVR_REGIONAL_RECONSTRUCT 1
#define OVR_REGIONAL_SOURCE_EXTERNAL 1
#define regionalSource vertexWords
#define regionalInstances instanceRecords
#include "geometry/regional_vertex.glsl"
#endif
#ifdef OVR_SURFACE_COMPUTE
struct SurfaceCamera {
#else
layout(push_constant) uniform SurfaceCamera {
#endif
    mat4 viewProjection;
    uint firstIndex,vertexCount,splitVertices,lightingStride;
} surfaceCamera;
vec3 vertexColor,worldPosition,worldNormal,derivativePosition;
vec4 surface,emission,textureParams,pbr;
vec2 texcoord;
ivec4 textureIndices;
float materialOcclusion,normalMipVariance;
int occlusionTexture,emissiveTexture;
vec3 opacityParams;
ivec2 opacityMap;
#ifdef OVR_SURFACE_CURRENT_ATTRIBUTES
// Minimal shading needs one surface sample and its UV/position derivatives,
// not normal-map evaluation at every helper lane.
vec3 surfaceCurrentDx,surfaceCurrentDy;
#else
vec3 surfacePositionQ[4],surfaceNormalQ[4];
vec3 surfaceDx[2],surfaceDy[2];
vec2 surfaceUvDx[2],surfaceUvDy[2];
vec2 surfaceUvQ[4];
#endif
vec2 materialUvDx,materialUvDy;
uint surfaceLane;
uvec2 surfaceIdentity;
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
uint materialInstance;
#endif

#ifdef OVR_AREA_SHADOW_CACHE
uvec2 surfaceAreaIdentity;
vec3 surfaceAreaTriangle[3],surfaceAreaBary;
#endif
#ifdef OVR_SURFACE_MOTION
vec3 surfaceLocalPosition;
#endif
vec3 surfaceRead3(uint offset) {
    return vec3(vertexWords[offset],vertexWords[offset+1],vertexWords[offset+2]);
}
void reconstructSurfaceAt(vec2 pixelPosition) {
#ifdef OVR_SURFACE_MSAA
    // firstIndex is unused by fullscreen reconstruction and carries the source
    // sample ordinal here. Do not read SampleId/SamplePosition: those built-ins
    // enable sample shading and would repeat expensive interior lighting.
    ivec2 pixel=ivec2(pixelPosition);
    uint ordinal=surfaceCamera.firstIndex;
    if(ordinal>=4u) discard;
    uvec2 id=texelFetch(surfaceMultisampleIds,pixel,int(ordinal)).xy;
    if(id.x==0xffffffffu) discard;
    for(uint earlier=0u;earlier<ordinal;++earlier)
        if(all(equal(texelFetch(surfaceMultisampleIds,pixel,int(earlier)).xy,id)))
            discard;
    uint coverage=0u;
    for(uint sampleIndex=0u;sampleIndex<4u;++sampleIndex)
        if(all(equal(texelFetch(surfaceMultisampleIds,pixel,int(sampleIndex)).xy,id)))
            coverage|=1u<<sampleIndex;
    gl_SampleMask[0]=int(coverage);
    // Evaluate attributes at the pixel center, independently of which sample
    // first revealed this identity, using the 1x triangle-local analytic quad.
    // Undecorated forward MSAA inputs have an implementation-defined location;
    // this choice does not promise exact cross-path interpolation parity.
    pixelPosition=floor(pixelPosition)+.5;
#else
    uvec2 id=texelFetch(surfaceIds,ivec2(pixelPosition),0).xy;
#endif
#ifndef OVR_SURFACE_COMPUTE
    if(id.x==0xffffffffu) discard;
#endif
    surfaceIdentity=id;
    uint instanceIndex=surfaceInstanceIndex(id);
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
    materialInstance=instanceIndex;
#endif

    SurfaceInstance instance=surfaceInstance(instanceIndex);
    mat3 model=mat3(instance.transform);
    mat3 normalTransform=abs(determinant(model))>1e-12?transpose(inverse(model)):mat3(0);
    vec3 positions[3],normals[3],colors[3],linearPositions[3];
#ifdef OVR_SURFACE_MOTION
    vec3 localPositions[3];
#endif
    vec2 uvs[3]; vec3 clip[3];
    for(uint i=0;i<3;++i) {
        vec3 position,normal,color;
#ifdef OVR_REGIONAL_GEOMETRY
        if((id.x&0x80000000u)!=0u) {
            RegionalAddress address=regionalTriangleAddress(id.x,i,instanceIndex);
            position=regionalPosition(address,surfaceCamera.splitVertices!=0u);
            normal=regionalNormal(address,surfaceCamera.vertexCount,surfaceCamera.splitVertices!=0u);
            color=regionalColor(address,surfaceCamera.vertexCount,surfaceCamera.splitVertices!=0u);
            uvs[i]=regionalUv(address,surfaceCamera.vertexCount,surfaceCamera.splitVertices!=0u);
        } else
#endif
        {
            uint v=indexWords[id.x+i];
            uint po=surfaceCamera.splitVertices!=0u?v*3u:v*11u;
            uint co=surfaceCamera.splitVertices!=0u?surfaceCamera.vertexCount*6u+v*5u:po+3u;
            uint no=surfaceCamera.splitVertices!=0u?surfaceCamera.vertexCount*3u+v*3u:po+6u;
            uint uo=surfaceCamera.splitVertices!=0u?co+3u:po+9u;
            position=surfaceRead3(po);normal=surfaceRead3(no);color=surfaceRead3(co);
            uvs[i]=vec2(vertexWords[uo],vertexWords[uo+1u]);
        }
#ifdef OVR_SURFACE_MOTION
        localPositions[i]=position;
#endif
        vec4 world=instance.transform*vec4(position,1);
        positions[i]=world.xyz;
        linearPositions[i]=model*position;
        normals[i]=normalTransform*normal;
        colors[i]=color*instance.tint.rgb;
        clip[i]=(surfaceCamera.viewProjection*world).xyw;
    }
    // Homogeneous edge equations avoid dividing by an individual clip.w;
    // vertices on/behind the eye and near-plane clipping remain representable.
    vec2 extent=vec2(textureSize(surfaceIds,0));
    vec2 origin=floor(pixelPosition*.5)*2+.5;
    uvec2 parity=uvec2(pixelPosition)&1u;
    surfaceLane=parity.x+2u*parity.y;
    vec2 step=vec2(2,-2)/extent;
    vec2 originNdc=origin*step+vec2(-1,1);
    // Translate homogeneous edge equations to this quad before taking cross
    // products. Otherwise small triangles far from the screen origin lose
    // their area to cancellation of large clip-coordinate products.
    for(uint i=0;i<3;++i) clip[i].xy-=originNdc*clip[i].z;
    mat3 edges=transpose(mat3(cross(clip[1],clip[2]),cross(clip[2],clip[0]),cross(clip[0],clip[1])));
#ifdef OVR_SURFACE_CURRENT_ATTRIBUTES
    vec3 w0=edges*vec3(0,0,1),w1=edges*vec3(step.x,0,1);
    vec3 w2=edges*vec3(0,step.y,1),w3=edges*vec3(step,1);
    vec3 b0=w0/(w0.x+w0.y+w0.z),b1=w1/(w1.x+w1.y+w1.z);
    vec3 b2=w2/(w2.x+w2.y+w2.z),b3=w3/(w3.x+w3.y+w3.z);
    vec3 currentBary=parity.y==0u ? (parity.x==0u?b0:b1) : (parity.x==0u?b2:b3);
    vec2 bx=(parity.y==0u?b1-b0:b3-b2).yz;
    vec2 by=(parity.x==0u?b2-b0:b3-b1).yz;
    surfaceCurrentDx=(linearPositions[1]-linearPositions[0])*bx.x+(linearPositions[2]-linearPositions[0])*bx.y;
    surfaceCurrentDy=(linearPositions[1]-linearPositions[0])*by.x+(linearPositions[2]-linearPositions[0])*by.y;
    materialUvDx=(uvs[1]-uvs[0])*bx.x+(uvs[2]-uvs[0])*bx.y;
    materialUvDy=(uvs[1]-uvs[0])*by.x+(uvs[2]-uvs[0])*by.y;
    worldPosition=positions[0]+(positions[1]-positions[0])*currentBary.y+(positions[2]-positions[0])*currentBary.z;
    worldNormal=normals[0]+(normals[1]-normals[0])*currentBary.y+(normals[2]-normals[0])*currentBary.z;
    texcoord=uvs[0]+(uvs[1]-uvs[0])*currentBary.y+(uvs[2]-uvs[0])*currentBary.z;
#else
    vec3 baryQ[4];
    for(uint lane=0;lane<4;++lane) {
        vec3 weights=edges*vec3(vec2(lane&1u,lane>>1u)*step,1);
        vec3 bary=weights/(weights.x+weights.y+weights.z);
        baryQ[lane]=bary;
        surfacePositionQ[lane]=positions[0]+(positions[1]-positions[0])*bary.y+(positions[2]-positions[0])*bary.z;
        surfaceNormalQ[lane]=normals[0]+(normals[1]-normals[0])*bary.y+(normals[2]-normals[0])*bary.z;
        surfaceUvQ[lane]=uvs[0]+(uvs[1]-uvs[0])*bary.y+(uvs[2]-uvs[0])*bary.z;
    }
    // Differentiate barycentrics, not reconstructed absolute positions/UVs.
    // This removes the constant attribute offset before subtraction.
    for(uint i=0;i<2;++i) {
        vec2 bx=(baryQ[2*i+1]-baryQ[2*i]).yz;
        vec2 by=(baryQ[i+2]-baryQ[i]).yz;
        surfaceDx[i]=(linearPositions[1]-linearPositions[0])*bx.x+(linearPositions[2]-linearPositions[0])*bx.y;
        surfaceDy[i]=(linearPositions[1]-linearPositions[0])*by.x+(linearPositions[2]-linearPositions[0])*by.y;
        surfaceUvDx[i]=(uvs[1]-uvs[0])*bx.x+(uvs[2]-uvs[0])*bx.y;
        surfaceUvDy[i]=(uvs[1]-uvs[0])*by.x+(uvs[2]-uvs[0])*by.y;
    }
    vec3 currentBary=baryQ[surfaceLane];
#endif
#ifdef OVR_AREA_SHADOW_CACHE
    surfaceAreaIdentity=id;
    for(uint i=0u;i<3u;++i)surfaceAreaTriangle[i]=positions[i];
    surfaceAreaBary=currentBary;
#endif
#ifdef OVR_SURFACE_MOTION
    surfaceLocalPosition=localPositions[0]+(localPositions[1]-localPositions[0])*currentBary.y+(localPositions[2]-localPositions[0])*currentBary.z;
#endif
    vertexColor=colors[0]+(colors[1]-colors[0])*currentBary.y+(colors[2]-colors[0])*currentBary.z;
#ifndef OVR_SURFACE_CURRENT_ATTRIBUTES
    worldPosition=surfacePositionQ[surfaceLane]; worldNormal=surfaceNormalQ[surfaceLane];
    texcoord=surfaceUvQ[surfaceLane];
    materialUvDx=surfaceUvDx[surfaceLane>>1u];
    materialUvDy=surfaceUvDy[surfaceLane&1u];
#endif
    surface=instance.surface; emission=instance.emission; textureParams=instance.textureParams;
    textureIndices=instance.textures; pbr=instance.pbr; normalMipVariance=instance.factors.w;
    materialOcclusion=instance.factors.x; occlusionTexture=instance.extraTextures.x;
    emissiveTexture=instance.extraTextures.y;
    opacityParams=vec3(instance.factors.yz,instance.tint.a); opacityMap=instance.extraTextures.zw;
}
#ifndef OVR_SURFACE_COMPUTE
void reconstructSurface() {
#ifdef OVR_SURFACE_VISIBILITY_CAPTURE
    reconstructSurfaceAt(floor(gl_FragCoord.xy)*float(surfaceCamera.lightingStride)+.5);
#else
    reconstructSurfaceAt(gl_FragCoord.xy);
#endif
}
#endif
#define OVR_MATERIAL_SAMPLE(index,uv) ovrSampleGrad(index,uv,materialUvDx,materialUvDy,vec4(0))
