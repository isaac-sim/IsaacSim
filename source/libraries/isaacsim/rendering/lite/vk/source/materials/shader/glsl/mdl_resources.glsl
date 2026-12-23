// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Backend-independent access to prepareDiffuseBatch resource records.
// The backend supplies the packed resource words and raw image texel fetch.
uint ovrMdlResourceWord(uint index);
vec4 ovrMdlImageTexel(uint image,ivec2 position);
uint ovrMdlResourceBase=0;
void ovrMdlSetResourceBase(uint base) { ovrMdlResourceBase=base; }
uvec2 ovrMdlTextureSize(int tex) {
    if(tex==0)return uvec2(0); // Invalid texture metadata is never an image extent.
    uint base=(ovrMdlResourceBase+uint(tex))*4u;
    return uvec2(ovrMdlResourceWord(base+1u),ovrMdlResourceWord(base+2u));
}
float ovrMdlTextureGamma(int tex) {
    return uintBitsToFloat(ovrMdlResourceWord((ovrMdlResourceBase+uint(tex))*4u+3u));
}
vec4 ovrMdlTexel(int tex,ivec2 position) {
    uint image=ovrMdlResourceWord((ovrMdlResourceBase+uint(tex))*4u);
    return image==0xffffffffu ? vec4(0) : ovrMdlImageTexel(image,position);
}
