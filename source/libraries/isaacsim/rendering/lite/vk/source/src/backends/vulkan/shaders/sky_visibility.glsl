// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

layout(set=5,binding=0) uniform sampler2D skyVisibility;

float skyDiffuseVisibility(vec3 receiver) {
    ivec2 center=ivec2(gl_FragCoord.xy)/2;
    ivec2 extent=textureSize(skyVisibility,0);
    float total=0,weight=0;
    vec3 dx=dFdx(receiver),dy=dFdy(receiver);
    float radius2=max(.01,4.0*(dot(dx,dx)+dot(dy,dy)));
    for(int y=-1;y<=1;++y)for(int x=-1;x<=1;++x) {
        ivec2 pixel=clamp(center+ivec2(x,y),ivec2(0),extent-1);
        vec4 estimate=texelFetch(skyVisibility,pixel,0);
        if(estimate.x<0) continue;
        vec3 delta=estimate.yzw-receiver;
        float geometry=exp(-dot(delta,delta)/radius2);
        float spatial=1.0/(1.0+float(x*x+y*y));
        float w=geometry*spatial;
        total+=estimate.x*w;weight+=w;
    }
    return weight>1e-5?clamp(total/weight,0,1):1;
}
