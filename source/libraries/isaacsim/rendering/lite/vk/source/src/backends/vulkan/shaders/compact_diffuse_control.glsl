// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Shared by the compact diffuse passes (CompactDiffuse::Control).
layout(push_constant) uniform Control {
    // Previous frame's camera-relative view projection (history reprojection).
    mat4 previousViewProjection;
    // xyz: current eye minus previous eye; w: reuse distance in pixel footprints.
    vec4 eyeDelta;
    // 1: force fine evaluation, 2: debug mask, 4: history valid.
    uint options;
} control;
