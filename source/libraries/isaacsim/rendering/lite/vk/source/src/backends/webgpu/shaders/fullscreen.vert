#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// One triangle covering the viewport, for blits and depth tile writes.
layout(location=0) out vec2 texcoord;
void main() {
    vec2 corner=vec2((gl_VertexIndex<<1)&2,gl_VertexIndex&2);
    texcoord=corner;
    gl_Position=vec4(corner*vec2(2,-2)+vec2(-1,1),0,1);
}
