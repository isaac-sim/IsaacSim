// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Shared std430 metadata. The first three words form a fit dispatch command.
struct CoverageLightState {
    uvec4 dispatch,minimum,maximum,status;
    vec4 originScale,extent;
    uint exact[256];
    uint rectangles[256];
};
const uvec3 coverageFieldSize=uvec3(32,16,16);
