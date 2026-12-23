// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "capture_input.glsl"
#ifndef OVR_SHADOW_CAPTURE
invariant gl_Position;
#endif
layout(location=0) in vec3 position;
layout(location=10) in vec2 uv;
layout(location=1) out vec2 texcoord;
layout(location=2) flat out vec3 opacityParams;
layout(location=3) flat out ivec2 opacityMap;
layout(location=4) flat out uvec2 face;
layout(push_constant) uniform CaptureView { mat4 viewProjection; vec4 depth; } camera;
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
layout(location=12,component=2) flat out int materialInstance;
#endif
// Compact per-view record lists written by capture culling.
layout(set=0,binding=4,std430) readonly buffer CaptureLists { uint captureLists[]; };

void main() {
    // Each instanced command covers one view's segment of records sharing an
    // index range; gl_InstanceIndex includes that segment's firstInstance.
    uvec4 draw=capture.records[captureLists[uint(gl_InstanceIndex)]*3u+2u];
    CaptureInstance instance=captureInstance(draw.z);
#if defined(OVR_MATERIAL_INSTANCE_BINDINGS) || defined(OVR_COMMON_MATERIAL_RECORDS)
    // gl_InstanceIndex addresses compact work, not the original scene instance.
    materialInstance=int(draw.z);
#endif

#ifdef OVR_SHADOW_CAPTURE
    gl_Position=camera.viewProjection*instance.transform*vec4(position,1);
    if(camera.depth.y>0)gl_Position.z=camera.depth.x*gl_Position.w+camera.depth.y;
#else
    vec4 world=relativeTransform(draw.z)*vec4(position,1);
    gl_Position=camera.viewProjection*world;
#endif
    texcoord=uv;
    opacityParams=vec3(instance.factors.yz,instance.tint.a);
    opacityMap=instance.extraTextures.zw;
    face=uvec2(draw.w&1u,((draw.w>>1u)^(instanceFlags(draw.z)&1u)^capture.info.w)&1u);
}
