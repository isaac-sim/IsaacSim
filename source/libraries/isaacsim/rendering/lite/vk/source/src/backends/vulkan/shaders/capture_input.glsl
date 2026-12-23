// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

layout(set=0,binding=0,std430) readonly buffer CaptureInput {
    vec4 origin;
    uvec4 info;
    mat4 matrices[256];
    uvec4 regions[256];
    uvec4 records[];
} capture;
// Records sharing one index range form a group and are stored contiguously.
// Group g's (first record, record count, first index, index count) follows
// the records; each record's flag word carries its group above bit 1.
uvec4 captureGroup(uint group) { return capture.records[capture.info.x*3u+group]; }
#include "surface_instance.glsl"
#define CaptureInstance SurfaceInstance
layout(set=0,binding=1,std430) readonly buffer CaptureInstances { uvec4 captureInstances[]; };
CaptureInstance captureInstance(uint index) { return OVR_INSTANCE_LOAD(captureInstances,index); }
uint instanceFlags(uint instance) {
    return capture.records[capture.info.y+instance/4u][instance%4u];
}
mat4 relativeTransform(uint instance) {
    mat4 transform=OVR_INSTANCE_TRANSFORM(captureInstances,instance);
    // prepare() admits affine transforms only. An FMA subtraction has the
    // same single rounding as the previous double-subtract/float-store path;
    // subtracting the origin after vertex transformation would lose detail.
    transform[3].xyz=fma(-capture.origin.xyz,vec3(1),transform[3].xyz);
    return transform;
}
