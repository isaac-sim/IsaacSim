// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../../../shaders/environment_sampling_layout.h"
#ifdef OVR_ENVIRONMENT_SAMPLING_WRITE
layout(set=2,binding=6,std430) buffer EnvironmentSampling { vec4 environmentSamples[]; };
#else
layout(set=2,binding=6,std430) readonly buffer EnvironmentSampling { vec4 environmentSamples[]; };
#endif
mat4 environmentSourceMatrix(uint layer) {
    uint base=(layer/OVR_ENVIRONMENT_IMPORTANCE_SAMPLES)*OVR_ENVIRONMENT_SOURCE_STRIDE
        +OVR_ENVIRONMENT_MATRIX_OFFSET+4u*(layer%OVR_ENVIRONMENT_IMPORTANCE_SAMPLES);
    return mat4(environmentSamples[base],environmentSamples[base+1u],
        environmentSamples[base+2u],environmentSamples[base+3u]);
}
#ifndef OVR_ENVIRONMENT_MATRIX_ONLY
const float samplingPi=3.141592653589793;
int environmentSource(uint lobe) {
    return int(lobe==0u && lighting.environmentDiffuseRadiance.x>=0
        ?lighting.environmentDiffuseRadiance.x:lighting.environmentControl.x);
}
vec2 environmentSourceUv(vec3 direction) {
    vec3 e=vec3(dot(lighting.environmentRotation[0].xyz,direction),
        dot(lighting.environmentRotation[1].xyz,direction),
        dot(lighting.environmentRotation[2].xyz,direction));
    return vec2(atan(e.z,e.x)/(2*samplingPi)+.5,acos(clamp(e.y,-1,1))/samplingPi);
}
vec3 environmentSourceIncoming(int source,vec2 uv) {
    ivec2 extent=textureSize(textures[nonuniformEXT(source)],0);
    uv.y=clamp(uv.y,.5/extent.y,1-.5/extent.y);
    return max(textureLod(textures[nonuniformEXT(source)],uv,0).rgb,vec3(0));
}
vec3 environmentSourceTotal(uint lobe) {
    return environmentSamples[lobe*OVR_ENVIRONMENT_SOURCE_STRIDE+OVR_ENVIRONMENT_TOTAL_OFFSET].rgb;
}
float environmentSourcePdf(uint lobe,int source,vec2 uv) {
    ivec2 extent=textureSize(textures[nonuniformEXT(source)],0);
    ivec2 texel=clamp(ivec2(vec2(fract(uv.x),clamp(uv.y,0,1))*vec2(extent)),ivec2(0),extent-1);
    vec3 radiance=max(texelFetch(textures[nonuniformEXT(source)],texel,0).rgb,vec3(0));
    vec3 total=environmentSourceTotal(lobe);
    float sum=0,count=0;
    for(int c=0;c<3;++c) if(total[c]>0) {sum+=radiance[c]/total[c];count+=1;}
    return count>0?sum/count:0;
}
vec4 environmentDirectionSample(uint lobe,uint i) {
    return environmentSamples[lobe*OVR_ENVIRONMENT_SOURCE_STRIDE+OVR_ENVIRONMENT_SAMPLE_OFFSET+2u*i];
}
vec3 environmentRadianceSample(uint lobe,uint i) {
    return environmentSamples[lobe*OVR_ENVIRONMENT_SOURCE_STRIDE+OVR_ENVIRONMENT_SAMPLE_OFFSET+2u*i+1u].rgb;
}
#endif
