#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// WebGPU copies depth textures only as whole subresources. Vulkan copies one
// static shadow tile into the frame atlas; this writes the same texels with a
// viewport-limited draw.
layout(set=0,binding=0) uniform texture2D source;
layout(set=0,binding=1) uniform sampler unusedSampler;
void main() {
    gl_FragDepth=texelFetch(sampler2D(source,unusedSampler),ivec2(gl_FragCoord.xy),0).r;
}
