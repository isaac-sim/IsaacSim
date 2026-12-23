// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
float coverageCdf(float x) {
    float a=abs(x),t=1/(1+.2316419*a);
    float q=exp(-.5*a*a)*.3989422804014327*t*(.319381530+t*(-.356563782+t*(1.781477937+t*(-1.821255978+t*1.330274429))));
    return x<0?q:1-q;
}
float coverageFootprintOpacity(CoverageFootprint f,vec2 pixel,float sceneDepth,bool reversed) {
    vec2 d=pixel-f.shape.xy;
    vec2 inverseD=vec2(f.more.x*d.x-f.shape.w*d.y,f.shape.z*d.y-f.shape.w*d.x)/f.more.z;
    float opacity=clamp(f.more.y*(2.0/3.0)*max(0,1-dot(d,inverseD)/6),0,1);
    if(opacity==0)return 0;
    // The captured interval is ascending NDC for either depth convention.
    // Convert only the scalar conditional mean and interval to increasing depth.
    float mean=f.more.w+dot(f.depth.xy,inverseD);
    float nearDepth=reversed?1-f.bounds.y:f.bounds.x;
    float farDepth=reversed?1-f.bounds.x:f.bounds.y;
    if(reversed){sceneDepth=1-sceneDepth;mean=1-mean;}
    if(sceneDepth<=nearDepth)return 0;
    if(sceneDepth<farDepth) {
        vec2 inverseZ=vec2(f.more.x*f.depth.x-f.shape.w*f.depth.y,f.shape.z*f.depth.y-f.shape.w*f.depth.x)/f.more.z;
        float variance=max(0,f.depth.z-dot(f.depth.xy,inverseZ));
        if(variance<1e-20)opacity*=float(sceneDepth>=mean);
        else {
            float sigma=sqrt(variance),lo=coverageCdf((nearDepth-mean)/sigma),hi=coverageCdf((farDepth-mean)/sigma);
            opacity*=clamp((coverageCdf((sceneDepth-mean)/sigma)-lo)/max(hi-lo,1e-6),0,1);
        }
    }
    return opacity;
}
