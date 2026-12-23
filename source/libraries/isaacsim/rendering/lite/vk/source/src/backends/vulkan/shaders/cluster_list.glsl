// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_CLUSTER_LIST_GLSL
#define OVR_CLUSTER_LIST_GLSL

// Logical order is the shared run of full-grid lights, then the explicit
// cell list. The shared run ends at the end of the light buffer. Overflow
// uses that same representation with every local light in the run.
struct ClusterList {
    uint count,offset,commonCount;
};
ClusterList clusterList(uint cell) {
    uint n=clusters.grid.x*clusters.grid.y*clusters.grid.z;
    uint offset=counts[n+cell]+counts[2u*n+cell/256u];
    uint stored=counts[cell],capacity=n*clusters.grid.w;
    if(stored>0u && (offset>=capacity || stored>capacity-offset)) {
        uint allLocal=clusters.counts.x-clusters.counts.y;
        return ClusterList(allLocal,0u,allLocal);
    }
    uint globals=8u*n+(n+255u)/256u+1u;
    // Standalone coverage clients can supply just the explicit counts,
    // offsets and group offsets without the Vulkan renderer's metadata.
#ifdef OVR_COVERAGE_CLUSTER_LIST
    // The fixture allocator rounds small descriptors up to 256 bytes.
    // Zero padding cannot imply an all-common list. A nonempty suffix
    // always contributes at least one light to the global count.
    if(uint(counts.length())<=globals+1u || counts[globals]==0u)
        return ClusterList(stored,offset,0u);
#endif
    uint commonCount=clusters.counts.x-max(clusters.counts.y,counts[globals+1u]);
    return ClusterList(stored+commonCount,offset,commonCount);
}
uint clusterLightIndex(ClusterList list,uint i) {
    if(i<list.commonCount)return clusters.counts.x-list.commonCount+i;
    return indices[list.offset+(i-list.commonCount)];
}
// Direct sampling is sensitive to candidate rank. Its sorted explicit
// entries precede the consecutive suffix, including on overflow.
uint sortedClusterLightIndex(ClusterList list,uint i) {
    if(i<list.count-list.commonCount)return indices[list.offset+i];
    return clusters.counts.x-list.count+i;
}
#endif
