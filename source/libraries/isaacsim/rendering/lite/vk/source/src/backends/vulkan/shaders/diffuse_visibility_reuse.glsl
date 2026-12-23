// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Material-independent connectivity history. Reuse retains the
// original fresh world-space anchor, so repeated reprojections cannot drift.
layout(set=5,binding=0,std430) readonly buffer PreviousConnectivity {
    uvec4 oldConnectivityStats,oldConnectivityCounts;
    vec4 oldConnectivityOrigin,oldConnectivitySpacing;
    uvec4 oldConnectivity[];
};
layout(set=5,binding=1,std430) buffer CurrentConnectivity {
    uvec4 connectivityStats,connectivityCounts;
    vec4 connectivityOrigin,connectivitySpacing;
    uvec4 connectivity[];
};
layout(set=5,binding=2,std140) uniform ConnectivityHistory {
    mat4 connectivityCamera;
    uvec4 connectivityFlags; // width, height, history valid, dependency update
    vec4 connectivityControls; // relative anchor tolerance
};
layout(constant_id=61) const bool profileConnectivityReuse=false;
void connectivityEvent(uint index) {
    if(profileConnectivityReuse)atomicAdd(connectivityStats[index],1u);
}
bool connectivityFieldMatches() {
    return connectivityFlags.z!=0u && all(equal(oldConnectivityCounts.xyz,diffuseCounts.xyz)) &&
        all(equal(floatBitsToUint(oldConnectivityOrigin),floatBitsToUint(diffuseOrigin))) &&
        all(equal(floatBitsToUint(oldConnectivitySpacing),floatBitsToUint(diffuseSpacing)));
}
bool connectivityCellDirty(uint cell) {
    if(connectivityFlags.w==0u)return false;
    // Written once per dependency update by diffuseBuildCell, including
    // clearing unchanged cells. Hierarchy preparation preserves this flag.
    return diffuseCellWords[diffuseCellRecord(cell)].z!=0u;
}
vec3 connectivityCoordinate(uvec4 record) {
    return vec3(record.x&65535u,record.x>>16u,record.y&65535u)/65535.0*vec3(diffuseCounts.xyz-1u);
}
uvec4 connectivityRecord(vec3 coordinate,uint mask,uint eligible,uvec2 identity) {
    uvec3 packed=uvec3(round(clamp(coordinate/vec3(diffuseCounts.xyz-1u),0,1)*65535.0));
    return uvec4(packed.x|(packed.y<<16u),packed.z|(mask<<16u)|(eligible<<24u),identity);
}
bool reprojectConnectivity(vec3 surface,vec3 biased,uvec3 cell,uint eligible,
                          uvec2 identity,out uvec4 record) {
    if(!connectivityFieldMatches())return false;
    // Interpolation may select a cell that does not contain the actual surface.
    // Fresh evaluation falls back to the full scene for that segment; the cell's
    // dirty flag cannot certify its out-of-cell portion for temporal reuse.
    SoftwareNode bounds=diffuseCellBounds(diffuseCellIndex(cell));
    if(any(lessThan(surface,bounds.low)) || any(greaterThan(surface,bounds.high)))return false;
    if(connectivityCellDirty(diffuseCellIndex(cell))) {
        connectivityEvent(2u);return false;
    }
    vec4 clip=connectivityCamera*vec4(surface,1);
    if(any(isnan(clip)) || any(isinf(clip)) || clip.w<=0)return false;
    vec3 ndc=clip.xyz/clip.w;
    if(any(greaterThan(abs(ndc.xy),vec2(1))) || ndc.z<0 || ndc.z>1)return false;
    vec2 pixel=(ndc.xy*vec2(.5,-.5)+.5)*vec2(connectivityFlags.xy);
    ivec2 nearest=ivec2(floor(pixel)),base=ivec2(floor(pixel-.5));
    ivec2 extent=ivec2(connectivityFlags.xy);
    if(any(lessThan(base,ivec2(0))) || any(greaterThanEqual(base+1,extent)))return false;
    record=oldConnectivity[uint(nearest.y)*connectivityFlags.x+uint(nearest.x)];
    if(any(notEqual(record.zw,identity)) || record.y>>24u!=eligible)return false;
    vec3 oldCoordinate=connectivityCoordinate(record);
    if(any(notEqual(min(uvec3(oldCoordinate),diffuseCounts.xyz-2u),cell)))return false;
    vec3 anchor=diffuseOrigin.xyz+oldCoordinate*diffuseSpacing.xyz;
    float tolerance=min(min(diffuseSpacing.x,diffuseSpacing.y),diffuseSpacing.z)*connectivityControls.x;
    if(tolerance<=0)return false; // Explicit fresh-only evaluation policy.
    if(distance(anchor,biased)>tolerance)return false;
    // An identical projection may reuse the same surface pixel. Changed
    // projections additionally reject sampled visibility boundaries below.
    if(connectivityControls.y==0)return true;
    // Reject sampled visibility edges and disocclusions rather than blending
    // across them. Primitive and instance identity must match all four guides.
    for(int y=0;y<2;++y)for(int x=0;x<2;++x) {
        ivec2 p=base+ivec2(x,y);
        uvec4 other=oldConnectivity[uint(p.y)*connectivityFlags.x+uint(p.x)];
        if(any(notEqual(other.zw,identity)) || other.y>>16u!=record.y>>16u)return false;
    }
    return true;
}
