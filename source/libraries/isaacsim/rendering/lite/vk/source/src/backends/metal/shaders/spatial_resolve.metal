// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <metal_stdlib>
using namespace metal;
struct SpatialParameters {uint width,height,outputWidth,outputHeight,flags;};
kernel void spatial_resolve(texture2d<float,access::read> color [[texture(0)]],
                            depth2d<float> depth [[texture(1)]],
                            device uchar4 *hostColor [[buffer(0)]],
                            device uchar4 *deviceColor [[buffer(1)]],
                            device float *hostDepth [[buffer(2)]],
                            constant SpatialParameters &p [[buffer(3)]],
                            uint2 pixel [[thread_position_in_grid]]) {
    if(pixel.x>=p.outputWidth || pixel.y>=p.outputHeight) return;
    uint at=pixel.y*p.outputWidth+pixel.x;
    float2 position=(float2(pixel)+.5f)*float2(p.width,p.height)/float2(p.outputWidth,p.outputHeight);
    if((p.flags&3u)!=0u) {
        float2 sample=position-.5f,weight=fract(sample);
        int2 low=int2(floor(sample)),limit=int2(p.width,p.height)-1;
        float4 a=color.read(uint2(clamp(low,int2(0),limit)));
        float4 b=color.read(uint2(clamp(low+int2(1,0),int2(0),limit)));
        float4 c=color.read(uint2(clamp(low+int2(0,1),int2(0),limit)));
        float4 d=color.read(uint2(clamp(low+int2(1,1),int2(0),limit)));
        uchar4 value=uchar4(round(clamp(mix(mix(a,b,weight.x),mix(c,d,weight.x),weight.y),0.f,1.f)*255.f));
        if((p.flags&1u)!=0u)hostColor[at]=value;
        if((p.flags&2u)!=0u)deviceColor[at]=value;
    }
    if((p.flags&4u)!=0u) {
        constexpr sampler nearest(coord::normalized,address::clamp_to_edge,filter::nearest);
        uint2 source=min(uint2(position),uint2(p.width,p.height)-1);
        hostDepth[at]=depth.sample(nearest,(float2(source)+.5f)/float2(p.width,p.height));
    }
}
