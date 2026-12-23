// SPDX-License-Identifier: Apache-2.0
#version 450
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

#extension GL_GOOGLE_include_directive : require
#include "regional_tiny_common.glsl"
invariant gl_Position;
void main() {
    uint packed=uint(gl_VertexIndex);vec3 position;
    bool okay=positionAt(packed>>7u,packed&127u,position);
    if(!okay) {gl_Position=vec4(0,0,2,1);return;}
    vec4 world=instanceMatrix(uint(gl_InstanceIndex))*vec4(position,1.);
    gl_Position=p.viewProjection*world;
}
