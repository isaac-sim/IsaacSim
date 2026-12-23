// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

void main() {
    if(panelHeader.y==0u || densePlan.z!=0u)return;
    uvec2 p=gl_GlobalInvocationID.xy,mask=panelMask(p);
    if((panelCoverage[mask.x]&mask.y)==0u)return;
    uint id=panelPixel(p);
    PanelReceiver r=receivers[id];
    if(any(greaterThan(abs(r.position.xyz),vec3(1e6))))return;
    ivec3 cell=brickCell(r.position.xyz);
    uint index=brickIndex(cell);
    if(bricks[index].cell.w!=0 && matchesBrick(index,cell,r))return;
    // One candidate per occupied hash bin. Resolve collisions in screen
    // order. Neither partial entries nor a hash alone authorize reuse.
    atomicMax(requests[index],id+1u);
}
