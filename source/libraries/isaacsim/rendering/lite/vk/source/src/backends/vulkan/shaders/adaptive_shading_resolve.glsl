// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

layout(set=5,binding=0,rgba8) uniform writeonly image2D shadedColor;
#ifdef OVR_HDR_SCENE_COLOR
layout(set=5,binding=4,rgba16f) uniform writeonly image2D shadedLinearColor;
#endif
layout(set=5,binding=1,std430) buffer QueueCounters { uint queueCounters[]; };
layout(set=5,binding=2,std430) readonly buffer ShadingWork { uint shadingWork[]; };
layout(constant_id=16) const bool collectShadingStats=false;
layout(push_constant) uniform ShadingCamera {
    mat4 viewProjection;
    uint firstIndex,vertexCount,splitVertices,lightingStride;
} camera;
layout(local_size_x=64) in;
void main() {
    uint index=(gl_WorkGroupID.y*gl_NumWorkGroups.x+gl_WorkGroupID.x)*64u+gl_LocalInvocationIndex;
    if(index>=queueCounters[coarseShading?0u:1u])return;
    surfaceCamera.viewProjection=camera.viewProjection;
    surfaceCamera.firstIndex=camera.firstIndex;
    surfaceCamera.vertexCount=camera.vertexCount;
    surfaceCamera.splitVertices=camera.splitVertices;
    surfaceCamera.lightingStride=camera.lightingStride;
    ivec2 extent=textureSize(surfaceIds,0),halfExtent=(extent+1)/2;
    uint word=shadingWork[(coarseShading?0u:uint(halfExtent.x*halfExtent.y))+index];
    ivec2 pixel=coarseShading?ivec2(word%uint(halfExtent.x),word/uint(halfExtent.x))*2
                             :ivec2(word%uint(extent.x),word/uint(extent.x));
    color=lighting.background;
#ifdef OVR_HDR_SCENE_COLOR
    linearSceneColor=vec4(0);
#endif
    shadeSurface(pixel);
    imageStore(shadedColor,pixel,color);
#ifdef OVR_HDR_SCENE_COLOR
    imageStore(shadedLinearColor,pixel,linearSceneColor);
#endif
    if(coarseShading) {
        imageStore(shadedColor,pixel+ivec2(1,0),color);
        imageStore(shadedColor,pixel+ivec2(0,1),color);
        imageStore(shadedColor,pixel+ivec2(1,1),color);
#ifdef OVR_HDR_SCENE_COLOR
        imageStore(shadedLinearColor,pixel+ivec2(1,0),linearSceneColor);
        imageStore(shadedLinearColor,pixel+ivec2(0,1),linearSceneColor);
        imageStore(shadedLinearColor,pixel+ivec2(1,1),linearSceneColor);
#endif
    }
    if(collectShadingStats)atomicAdd(queueCounters[coarseShading?7u:8u],1u);
}
