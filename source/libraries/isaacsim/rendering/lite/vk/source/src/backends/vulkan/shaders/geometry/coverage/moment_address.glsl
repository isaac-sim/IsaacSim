// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_COVERAGE_MOMENT_ADDRESS
#define OVR_COVERAGE_MOMENT_ADDRESS
// Revision-independent placement: a material/geometry edit can reuse its old
// node/view slot without leaving a second version consuming another slot.
uint coverageMomentBucket(uint node,uint view,uint records,uint ways) {
    uint h=node*0x9e3779b9u^view*0x85ebca6bu;
    h^=h>>16u;h*=0x7feb352du;h^=h>>15u;h*=0x846ca68bu;h^=h>>16u;
    return (h&(records/ways-1u))*ways;
}
#endif
