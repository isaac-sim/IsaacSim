#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// WebGPU has no vkCmdBlitImage or generateMipmaps. A linear-filtered draw at
// destination texel centers is the same 2x2 box reduction for each mip level,
// and resamples textures into a shared bucket extent when buckets overflow.
layout(location=0) in vec2 texcoord;
layout(location=0) out vec4 color;
layout(set=0,binding=0) uniform texture2DArray source;
layout(set=0,binding=1) uniform sampler linearClamp;
layout(set=2,binding=0,std140) uniform Blit {vec4 source;} blit; // layer, level
void main() {
    color=textureLod(sampler2DArray(source,linearClamp),vec3(texcoord,blit.source.x),blit.source.y);
}
