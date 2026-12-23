// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// A run shares its panel basis and photometric frame. The end is exclusive.
struct PanelRun {
    vec4 u,v,polar,x,y;
    uvec4 profileEnd;
};
struct PanelReceiver {
    vec4 position,normal,tangent,diffuse,specular,matrix,coat;
};
// One plan per view. The dispatch index is also the receiver format.
// Compact prefix IDs cover gaps in the implicit suffix without changing
// the clustered list (other passes use its indices as sampling ranks).
const uint densePanels=1u,densePunctual=2u,denseMixed=3u;
const uint denseIndexLimit=4096u;
const uint residualLimit=8u;
layout(set=6,binding=0,std430) buffer PanelMetadata {
    // First implicit light, total evaluated, panel runs, audit mode.
    uvec4 panelHeader;
    uvec4 densePlan; // kernel, implicit length, indexed length, residual base
    uvec4 denseCommands[5]; // capture, panels, punctual, mixed, residual lists
    uint denseIndices[denseIndexLimit];
    uint denseIncluded[denseIndexLimit/32u];
    PanelRun panelRuns[1024];
    uint panelCoverage[]; // tile masks followed by residual IDs per cell
};
layout(set=6,binding=1,std430) buffer PanelReceivers {PanelReceiver receivers[];};

uint denseIndex(uint rank) {
    return rank<densePlan.y?panelHeader.x+rank:denseIndices[rank-densePlan.y];
}
bool denseExplicit(uint index) {
    return (denseIncluded[index>>5u]&(1u<<(index&31u)))!=0u;
}
uvec2 panelMask(uvec2 pixel) {
    uint tile=(pixel.y/8u)*((clusters.counts.z+7u)/8u)+pixel.x/8u;
    uint lane=(pixel.y%8u)*8u+pixel.x%8u;
    return uvec2(2u*tile+lane/32u,1u<<(lane%32u));
}
uint panelPixel(uvec2 pixel) {return pixel.y*clusters.counts.z+pixel.x;}
