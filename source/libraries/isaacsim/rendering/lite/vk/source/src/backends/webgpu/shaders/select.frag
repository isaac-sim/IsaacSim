#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Selection queries: shadow.frag's cutout rule, then the covering instance, draw ordinal and depth bits (WebGPU
// copies a depth texture only whole, so the query reads depth from this target).
#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#include "opacity.glsl"
layout(location=1) in vec2 texcoord;
layout(location=2) flat in vec3 opacityParams;
layout(location=3) flat in ivec2 opacityMap;
layout(location=4) flat in uvec2 identity;
layout(location=0) out uvec4 selected;
void main() {
    materialAlpha(texcoord,opacityParams,opacityMap);
    selected = uvec4(identity, floatBitsToUint(gl_FragCoord.z), 0u);
}
