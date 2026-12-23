#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#include "opacity.glsl"
layout(location=0) in vec3 worldNormal;
layout(location=1) in vec2 texcoord;
layout(location=2) flat in vec3 opacityParams;
layout(location=3) flat in ivec2 opacityMap;
layout(location=0) out vec4 normal;
void main() {
    materialAlpha(texcoord,opacityParams,opacityMap);
    normal=vec4(dot(worldNormal,worldNormal)>1e-20 ? normalize(worldNormal) : vec3(0),1);
}
