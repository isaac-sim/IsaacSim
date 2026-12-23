#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

layout(set=1,binding=0) uniform sampler2D staticDepth;
void main() { gl_FragDepth=texelFetch(staticDepth,ivec2(gl_FragCoord.xy),0).r; }
