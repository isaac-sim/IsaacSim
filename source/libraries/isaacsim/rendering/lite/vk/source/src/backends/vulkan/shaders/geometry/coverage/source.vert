// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#version 460
#extension GL_GOOGLE_include_directive:require
#include "../../surface_instance.glsl"
struct Prototype {vec4 lower,upper;uvec4 revision,draw;};
struct Draw {uint indexCount,instanceCount,firstIndex;int vertexOffset;uint firstInstance,node;};
layout(set=2,binding=0,std430)readonly buffer Instances {uvec4 instances[];};
layout(set=2,binding=1,std430)readonly buffer Prototypes {Prototype prototypes[];};
layout(set=2,binding=2,std430)readonly buffer Commands {Draw commands[];};
layout(set=2,binding=3,std430)readonly buffer Control {uvec4 control;};
layout(push_constant)uniform Camera {mat4 matrix;uint firstDraw;}camera;
layout(location=0)in vec3 position;
layout(location=1)in vec3 color;
layout(location=10)in vec2 uv;
layout(location=0)out vec3 vertexColor;
layout(location=1)out vec3 worldPosition;
layout(location=2)out vec3 derivativePosition;
layout(location=3)out vec2 texcoord;
layout(location=4)flat out vec3 opacityParams;
layout(location=5)flat out ivec2 opacityMap;
layout(location=6)flat out int baseTexture;
layout(location=7)flat out uvec2 face;
#ifdef OVR_COMMON_MATERIAL_RECORDS
layout(location=12,component=2)flat out int materialInstance;
#endif
invariant gl_Position;
void main() {
    // Malformed immutable identities require the enclosing original draw path.
    // Recovery can discover this after count generation; suppress every new draw.
    if((control.z&8u)!=0u){gl_Position=vec4(2,2,2,1);return;}
    uint id=uint(gl_InstanceIndex);
    SurfaceInstance instance=OVR_INSTANCE_LOAD(instances,id);
    uint node=commands[camera.firstDraw+gl_DrawID].node;
    uint flags=prototypes[node].draw.w;
    vec4 world=instance.transform*vec4(position,1);
    gl_Position=camera.matrix*world;
    vertexColor=color*instance.tint.rgb;worldPosition=world.xyz;
    derivativePosition=mat3(instance.transform)*position;texcoord=uv;
    opacityParams=vec3(instance.factors.yz,instance.tint.a);
    opacityMap=instance.extraTextures.zw;baseTexture=instance.textures.x;
    face=uvec2(flags&1u,((flags>>1u)&1u)^uint(determinant(mat3(instance.transform))<0));
#ifdef OVR_COMMON_MATERIAL_RECORDS
    materialInstance=int(id);
#endif
}
