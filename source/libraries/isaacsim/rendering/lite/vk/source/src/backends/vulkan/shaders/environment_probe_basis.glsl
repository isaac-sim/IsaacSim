// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../../../../include/ovr/detail/environment_probe_layout.h"
void environmentProbeBasis(vec3 n,out float b[OVR_ENVIRONMENT_PROBE_COEFFICIENTS]) {
    b[0]=.282094792;
    b[1]=.488602512*n.y;b[2]=.488602512*n.z;b[3]=.488602512*n.x;
    b[4]=1.092548431*n.x*n.y;b[5]=1.092548431*n.y*n.z;
    b[6]=.315391565*(3*n.z*n.z-1);
    b[7]=1.092548431*n.x*n.z;b[8]=.546274215*(n.x*n.x-n.y*n.y);
}
