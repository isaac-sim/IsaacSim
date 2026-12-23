// SPDX-License-Identifier: Apache-2.0
#version 450
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

void main() {
    vec2 xy=vec2((gl_VertexIndex<<1)&2,gl_VertexIndex&2);
    gl_Position=vec4(xy*2.-1.,0,1);
}
