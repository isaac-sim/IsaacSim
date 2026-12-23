#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Selection outline mask: select.vert's draw record carries the instance's selection group, which covered pixels
// keep. Cutouts follow shadow.frag's rule.
#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#include "opacity.glsl"
layout(location=1) in vec2 texcoord;
layout(location=2) flat in vec3 opacityParams;
layout(location=3) flat in ivec2 opacityMap;
layout(location=4) flat in uvec2 identity;
layout(location=0) out uint group;
void main() {
    materialAlpha(texcoord,opacityParams,opacityMap);
    group = identity.y;
}
