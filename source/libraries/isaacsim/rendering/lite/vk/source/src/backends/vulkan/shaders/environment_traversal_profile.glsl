// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Included only in the dedicated diagnostic shader modules. Normal SPIR-V
// contains no counters, atomics or additional descriptor reads.
#include "../../../shaders/environment_traversal_layout.h"
layout(set=5,binding=4,std430) buffer EnvironmentTraversalProfile { uint environmentTraversalWords[]; };
uint environmentTraversal[OVR_ENVIRONMENT_TRAVERSAL_COUNTERS]=uint[OVR_ENVIRONMENT_TRAVERSAL_COUNTERS](
    0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u,0u);
void environmentTraversalWalk(uint steps,bool hit) {
    ++environmentTraversal[hit?16u:17u];
    ++environmentTraversal[steps<8u?20u:steps<32u?21u:steps<128u?22u:23u];
    environmentTraversal[24]=max(environmentTraversal[24],steps);
}
void environmentTraversalReport() {
    uint base=preparedExtentGeometry.x*preparedExtentGeometry.y+
        OVR_ENVIRONMENT_TRAVERSAL_STAGE*2u*OVR_ENVIRONMENT_TRAVERSAL_COUNTERS;
    for(uint i=0u;i<OVR_ENVIRONMENT_TRAVERSAL_COUNTERS;++i) {
        uint value=environmentTraversal[i];
        if(value==0u)continue;
        uint at=base+2u*i;
        if(i==24u) atomicMax(environmentTraversalWords[at],value);
        else {
            uint old=atomicAdd(environmentTraversalWords[at],value);
            if(old>0xffffffffu-value)atomicAdd(environmentTraversalWords[at+1u],1u);
        }
    }
}
