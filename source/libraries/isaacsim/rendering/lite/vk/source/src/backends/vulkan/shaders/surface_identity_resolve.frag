#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Match reverse-Z MAX depth. Ties select the first covered sample; background
// never supplies an identity. IDs are categorical and cannot be averaged.
layout(set=0,binding=0) uniform usampler2DMS identities;
layout(set=0,binding=1) uniform sampler2DMS depths;
layout(location=0) out uvec2 identity;
void main() {
    ivec2 pixel=ivec2(gl_FragCoord.xy);
    identity=uvec2(0xffffffffu);
    float closest=-1;
    for(int sampleIndex=0;sampleIndex<4;++sampleIndex) {
        uvec2 id=texelFetch(identities,pixel,sampleIndex).xy;
        float depth=texelFetch(depths,pixel,sampleIndex).r;
        if(id.x!=0xffffffffu && depth>closest) {
            closest=depth;
            identity=id;
        }
    }
}
