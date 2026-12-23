#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Selection outlines over the shaded frame. A pixel outside every selected surface takes the outline color of the
// highest group within the outline width; one inside takes its group's fill, per the fill mode
// (ovr::SelectionOutlines: 0 none, 1 group zero's fill for all, 2 the outline color, 3 the group's fill).
layout(location=0) in vec2 texcoord;
layout(location=0) out vec4 color;
layout(set=0,binding=0) uniform utexture2D mask;
layout(set=0,binding=1,std140) uniform Outline {
    uvec4 settings; // width, fill mode
    vec4 outline[256];
    vec4 fill[256];
} style;
layout(set=0,binding=2) uniform sampler nearest;
void main() {
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    ivec2 extent = textureSize(usampler2D(mask, nearest), 0);
    uint inside = texelFetch(usampler2D(mask, nearest), pixel, 0).r;
    if (inside != 0u) {
        uint mode = style.settings.y;
        vec4 interior = mode == 1u ? style.fill[0] : mode == 2u ? style.outline[inside] :
                        mode == 3u ? style.fill[inside] : vec4(0);
        if (interior.a <= 0.0)
            discard;
        color = interior;
        return;
    }
    int width = int(style.settings.x);
    uint nearestGroup = 0u;
    for (int y = -width; y <= width; ++y)
        for (int x = -width; x <= width; ++x) {
            ivec2 at = pixel + ivec2(x, y);
            if (x * x + y * y > width * width || any(lessThan(at, ivec2(0))) || any(greaterThanEqual(at, extent)))
                continue;
            nearestGroup = max(nearestGroup, texelFetch(usampler2D(mask, nearest), at, 0).r);
        }
    if (nearestGroup == 0u)
        discard;
    color = style.outline[nearestGroup];
}
