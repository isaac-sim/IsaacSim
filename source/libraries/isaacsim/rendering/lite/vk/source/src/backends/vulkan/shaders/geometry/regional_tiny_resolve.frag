// SPDX-License-Identifier: Apache-2.0
#version 450
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

#extension GL_GOOGLE_include_directive : require
#define OVR_TINY_READONLY_OUTPUT 1
#include "regional_tiny_common.glsl"
void main() {
    uvec2 pixel=uvec2(gl_FragCoord.xy);
    uint bits=outputWords[p.storage.y+pixel.y*p.viewport.x+pixel.x];
    if(bits==0u)discard;
    gl_FragDepth=uintBitsToFloat(bits);
}
