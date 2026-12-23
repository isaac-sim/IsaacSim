// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Image identities stay stable; the last 16 descriptors supply address policies.
#ifndef OVR_MATERIAL_IMAGE_SAMPLE
#define OVR_MATERIAL_IMAGE_SAMPLE
layout(set=1,binding=3) uniform texture2D materialImages[];
layout(set=1,binding=3) uniform sampler materialSamplers[];
vec4 ovrMaterialImageSample(uint image,uint samplerBase,ivec2 wrap,
                             vec2 uv,vec2 dx,vec2 dy) {
    uint policy=samplerBase+uint(wrap.x+4*wrap.y);
    return textureGrad(sampler2D(materialImages[nonuniformEXT(image)],
                                 materialSamplers[nonuniformEXT(policy)]),uv,dx,dy);
}
#endif
