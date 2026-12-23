// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_COVERAGE_MOMENT_TABLE
#define OVR_COVERAGE_MOMENT_TABLE
#include "moment_record.glsl"
#include "moment_address.glsl"
// Caller supplies immutable node ranges and the matching published table.
uvec4 coverageMomentRange(uint node);
CoverageMomentRecord coverageMomentRead(uint row);
struct CoverageMomentBlend {vec4 values[7];};
uint coverageMomentFind(uint node,uvec4 range,uint recordCount,uint ways,uint view) {
    if(view>=range.w)return 0xffffffffu;
    uint first=range.z+view,count=1u;
    if(ways!=0u){first=coverageMomentBucket(node,view,recordCount,ways);count=ways;}
    else if(range.z>recordCount || range.w>recordCount-range.z)return 0xffffffffu;
    for(uint at=first;at<first+count;++at) {
        CoverageMomentRecord record=coverageMomentRead(at);
        if(record.meta.y==1u && all(equal(record.key,uvec4(node,range.xy,view))))return at;
    }
    return 0xffffffffu;
}
// rows were resolved against the same immutable publication by the caller.
// Sharing them avoids a second sparse lookup when selection also requests misses.
bool coverageMomentBlendRows(uint recordCount,uvec4 rows,vec4 weights,out CoverageMomentBlend result) {
    for(uint k=0u;k<7u;++k)result.values[k]=vec4(0);
    if(any(isnan(weights)) || any(isinf(weights)) || any(lessThan(weights,vec4(0))))return false;
    float total=0,mass=0;
    for(uint i=0u;i<4u;++i) {
        if(weights[i]==0)continue;
        uint row=rows[i];if(row>=recordCount)return false;
        CoverageMomentRecord record=coverageMomentRead(row);
        float weight=weights[i]*record.values[0].w;
        total+=weights[i];mass+=weight;
        for(uint k=0u;k<7u;++k)result.values[k].xyz+=weight*record.values[k].xyz;
        // Mixture covariance includes displacement between directional means.
        vec3 p=record.values[0].xyz;
        result.values[1].xyz+=weight*p.x*p.xyz;
        result.values[2].xyz+=weight*vec3(p.y*p.y,p.y*p.z,p.z*p.z);
    }
    if(!(total>0) || isnan(mass) || isinf(mass) || isinf(total))return false;
    if(mass>0) {
        for(uint k=0u;k<7u;++k)result.values[k].xyz/=mass;
        vec3 mean=result.values[0].xyz;
        result.values[0].w=mass/total;
        result.values[1].xyz-=mean.x*mean.xyz;
        result.values[2].xyz-=vec3(mean.y*mean.y,mean.y*mean.z,mean.z*mean.z);
        result.values[1].x=max(result.values[1].x,0);
        result.values[2].xz=max(result.values[2].xz,vec2(0));
    }
    for(uint k=0u;k<7u;++k)
        if(any(isnan(result.values[k])) || any(isinf(result.values[k])))return false;
    return true;
}
bool coverageMomentBlend(uint node,uint nodeCount,uint recordCount,uint ways,uvec4 views,vec4 weights,
                         out CoverageMomentBlend result) {
    for(uint k=0u;k<7u;++k)result.values[k]=vec4(0);
    if(node>=nodeCount || any(isnan(weights)) || any(isinf(weights)) || any(lessThan(weights,vec4(0))))return false;
    uvec4 range=coverageMomentRange(node),rows=uvec4(0xffffffffu);
    if(ways==0u && (range.z>recordCount || range.w>recordCount-range.z))return false;
    for(uint k=0u;k<4u;++k)if(weights[k]>0)rows[k]=coverageMomentFind(node,range,recordCount,ways,views[k]);
    return coverageMomentBlendRows(recordCount,rows,weights,result);
}
bool coverageMomentBlend(uint node,uint nodeCount,uint recordCount,uvec4 views,vec4 weights,
                         out CoverageMomentBlend result) {
    return coverageMomentBlend(node,nodeCount,recordCount,0u,views,weights,result);
}
#endif
