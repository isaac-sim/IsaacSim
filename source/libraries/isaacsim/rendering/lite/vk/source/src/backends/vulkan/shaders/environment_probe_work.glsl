// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Queue-ordered visibility state, independent of the camera and frame slots.
layout(set=2,binding=9,std430) buffer ProbeState {
    uvec4 probeCounters;
    uvec4 probeMasks[];
};
layout(constant_id=50) const bool profileProbes=false;
layout(push_constant) uniform ProbeParameters {
    layout(offset=80) uint full;
} probeParameters;
float probeMaskVisibility(uvec4 mask,uint sampleIndex) {
    return float((mask[sampleIndex/32u]>>(sampleIndex%32u))&1u);
}
