// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../../../shaders/environment_depth_visibility.h"
float probeVisibility(sampler2DArray depth,int view,mat4 matrix,vec3 point) {
    vec3 q=(matrix*vec4(point,1)).xyz;
    if(environmentCaptureOutside(q))return 1;
    ivec2 extent=textureSize(depth,0).xy;
    ivec2 pixel=clamp(ivec2((q.xy*vec2(.5,-.5)+.5)*vec2(extent)),ivec2(0),extent-1);
    return environmentCaptureVisible(q.z,texelFetch(depth,ivec3(pixel,view),0).r);
}
layout(constant_id=51) const bool selectiveCaptures=false;
layout(constant_id=52) const bool prepareDiffuse=true;
uvec4 probeCurrentMask(vec3 point,uvec4 previous,bool full,out uint queries,out uint sourceChecks) {
    // Only directional bits can be retained using CPU-known affine capture
    // regions. HDR importance projections are generated on the GPU and keep
    // their existing full checks until their dependencies are represented.
    uvec4 mask=selectiveCaptures && !full?uvec4(previous.xyz,0u):uvec4(0);
    queries=0u;
    sourceChecks=0u;
    for(uint i=0u;i<uint(field.clips.y);++i) {
        vec3 q=(field.matrices[i]*vec4(point,1)).xyz;
        bool outside=environmentCaptureOutside(q);
        uint bit=1u<<(i%32u);
        if(outside) {
            mask[i/32u]|=bit;
            continue;
        }
        if(selectiveCaptures && !full) {
            ivec2 extent=textureSize(fieldDepth,0).xy;
            uvec2 pixel=uvec2(clamp(ivec2((q.xy*vec2(.5,-.5)+.5)*vec2(extent)),ivec2(0),extent-1));
            uvec4 region=field.captureRegions[i];
            if(any(lessThan(pixel,region.xy)) || any(greaterThanEqual(pixel,region.zw)))continue;
        }
        ivec2 extent=textureSize(fieldDepth,0).xy;
        ivec2 pixel=clamp(ivec2((q.xy*vec2(.5,-.5)+.5)*vec2(extent)),ivec2(0),extent-1);
        float value=environmentCaptureVisible(q.z,texelFetch(fieldDepth,ivec3(pixel,int(i)),0).r);
        ++queries;
        mask[i/32u]=(mask[i/32u]&~bit)|(value>0?bit:0u);
    }
    for(uint lobe=prepareDiffuse?0u:1u;lobe<2u;++lobe) {
        int source=environmentSource(lobe);
        if(all(equal(textureSize(textures[nonuniformEXT(source)],0),ivec2(1))))continue;
        uint sourceLobe=environmentSource(0u)==environmentSource(1u)?0u:lobe;
        for(uint i=0u;i<OVR_ENVIRONMENT_IMPORTANCE_SAMPLES;++i) {
            if(environmentDirectionSample(lobe,i).w<=0)continue;
            uint layer=sourceLobe*OVR_ENVIRONMENT_IMPORTANCE_SAMPLES+i;
            uint bit=96u+layer;
            if(probeVisibility(fieldSourceDepth,int(layer),environmentSourceMatrix(layer),point)>0)
                mask[bit/32u]|=1u<<(bit%32u);
            ++sourceChecks;
        }
    }
    return mask;
}
