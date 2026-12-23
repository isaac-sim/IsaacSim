// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "reflection_buffer.glsl"
layout(set=0,binding=1,std430) buffer Work { uint work[]; };
layout(set=0,binding=2,std430) buffer Dispatch {
    uvec4 dispatch;
    uint queued,traced,hits,queries,outside,rejected;
} counters;
layout(set=0,binding=3) uniform sampler2D radianceSource;
layout(set=0,binding=4) uniform sampler2D depthSource;
layout(set=0,binding=5) uniform usampler2D identities;
layout(set=0,binding=6,std140) uniform Parameters {
    mat4 camera,inverseCamera;
    vec4 eye;
    uvec4 extent; // width, height, max steps, max dispatch X
    vec4 control; // eye-distance multiplier, relative thickness/bias, roughness limit
    vec4 sampling; // fresh samples per lobe (0 = mirror), source scale, sequence
} parameters;
