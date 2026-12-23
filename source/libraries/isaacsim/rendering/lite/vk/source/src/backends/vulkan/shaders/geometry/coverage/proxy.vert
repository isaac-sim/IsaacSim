// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#version 460
#extension GL_GOOGLE_include_directive : require
#include "source.glsl"
struct Metadata {uvec4 key,meta;vec4 means;uvec4 populations;};
struct Request {uvec4 key,meta;};
layout(set=1,binding=0,std430) readonly buffer Work {uvec4 records[];};
layout(set=1,binding=1,std430) readonly buffer Prototypes {Prototype prototypes[];};
layout(set=1,binding=2,std430) readonly buffer Instances {float instances[];};
layout(set=1,binding=3,std430) readonly buffer Directions {vec4 directions[];};
layout(set=1,binding=4,std430) readonly buffer Requests {Request requests[];};
layout(set=1,binding=5,std430) readonly buffer Payload {Metadata metadata[];};
layout(push_constant) uniform Camera {mat4 matrix;} pc;
layout(location=0) out vec2 uv;
layout(location=1) out vec3 worldPosition;
layout(location=2) flat out mat3 normalMatrix;
layout(location=5) flat out uvec2 slotLayer;
layout(location=6) flat out vec3 fallbackNormal;
void main() {
    uvec4 record=records[gl_InstanceIndex];uvec4 key=requests[record.y/4u].key;
    Prototype p=prototypes[key.x];uint layer=record.y%4u;
    mat4 model;uint first=record.w*16u;
    for(uint c=0u;c<4u;++c)for(uint r=0u;r<4u;++r)model[c][r]=instances[first+c*4u+r];
    const vec2 coordinates[6]=vec2[6](vec2(0,0),vec2(1,0),vec2(0,1),vec2(0,1),vec2(1,0),vec2(1,1));
    uv=coordinates[gl_VertexIndex];mat3 basis=coverageBasis(directions[key.w].xyz);
    vec3 position=coveragePlanePosition(p,basis,metadata[record.z].means[layer],uv);
    vec4 world=model*vec4(position,1);worldPosition=world.xyz;gl_Position=pc.matrix*world;
    normalMatrix=transpose(inverse(mat3(model)));fallbackNormal=normalMatrix*basis[2];slotLayer=uvec2(record.z,layer);
}
