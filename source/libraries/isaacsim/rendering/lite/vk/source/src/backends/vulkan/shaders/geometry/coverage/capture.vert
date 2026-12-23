// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#version 460
#extension GL_GOOGLE_include_directive : require
#include "../../surface_instance.glsl"
struct View {mat4 matrix;uvec4 info,clear,draw,tail;};
layout(set=0,binding=0,std430) readonly buffer Views {View views[];};
layout(set=0,binding=1,std430) readonly buffer Instances {uvec4 instances[];};
invariant gl_Position;
layout(location=0) in vec3 position;
layout(location=10) in vec2 uv;
layout(location=1) out vec2 texcoord;
layout(location=2) flat out vec3 opacityParams;
layout(location=3) flat out ivec2 opacityMap;
layout(location=4) flat out uvec2 face;
#ifdef OVR_COVERAGE_SURFACE
layout(location=1) in vec3 color;
layout(location=0) out vec3 vertexColor;
layout(location=5) out vec3 localPosition;
layout(location=6) flat out int baseTexture;
layout(location=7) flat out vec3 captureDirection;
#endif
#ifdef OVR_COMMON_MATERIAL_RECORDS
layout(location=12,component=2) flat out int materialInstance;
#endif
void main() {
    View view=views[gl_InstanceIndex];
    SurfaceInstance instance=OVR_INSTANCE_LOAD(instances,view.info.x);
    gl_Position=view.matrix*vec4(position,1);
    texcoord=uv;
    opacityParams=vec3(instance.factors.yz,instance.tint.a);
    opacityMap=instance.extraTextures.zw;
    face=uvec2(view.info.y&1u,(view.info.y>>1u)&1u);
#ifdef OVR_COVERAGE_SURFACE
    vertexColor=color*instance.tint.rgb;
    localPosition=position;
    baseTexture=instance.textures.x;
    captureDirection=normalize(-vec3(view.matrix[0].z,view.matrix[1].z,view.matrix[2].z));
#endif
#ifdef OVR_COMMON_MATERIAL_RECORDS
    materialInstance=int(view.info.x);
#endif
}
