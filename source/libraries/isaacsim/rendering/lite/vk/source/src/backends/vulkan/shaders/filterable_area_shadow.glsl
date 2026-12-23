// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// EVSM visibility modulates the ordinary analytical area-light response. This
// deliberately shares visibility across material lobes (the approved HDRP
// compromise). It is not source-domain, BRDF-weighted emitter integration.
layout(set=0,binding=38) uniform sampler2DArray areaMomentMaps;
layout(set=0,binding=39,std140) uniform MomentEvaluation { vec4 momentEvaluation; };
#define areaMomentExponent momentEvaluation.x
#define areaMomentBleedReduction momentEvaluation.y
#define areaMomentSoftness momentEvaluation.z
#define areaMomentTaps uint(momentEvaluation.w)
float areaMomentBound(vec2 moments,float receiver) {
    if(receiver<=moments.x)return 1.0;
    // Relative variance floor accommodates fp16 moment cancellation. Bleed
    // reduction is exposed independently of geometric/raster depth bias.
    float variance=max(moments.y-moments.x*moments.x, .0005*moments.x*moments.x);
    float distance=receiver-moments.x;
    float visibility=variance/(variance+distance*distance);
    return clamp((visibility-areaMomentBleedReduction)/(1.0-areaMomentBleedReduction),0.0,1.0);
}
float areaMomentEvaluate(vec4 moments,float depth) {
    float positive=exp(areaMomentExponent*(depth-1.0));
    float negative=-exp(-areaMomentExponent*depth);
    return min(areaMomentBound(moments.xy,positive),areaMomentBound(moments.zw,negative));
}
float areaMomentOrigin(LightRecord light,vec3 position,float resolution) {
    vec3 R=position-light.positionRange.xyz;
    vec3 a=abs(R);
    uint axis=a.x>=a.y && a.x>=a.z?0u:a.y>=a.z?1u:2u;
    uint face=axis*2u+(R[axis]<0.0?1u:0u);
    uint view=uint(light.axisU.w)-1u+face;
    vec3 local=areaCubeVector(R,face);
    if(local.z<=1e-8)return 1.0;
    float inverseFar=(light.params.x-1.0)/(-light.params.y);
    float receiver=clamp(local.z*inverseFar,0.0,1.0);
    float scale=1.0-4.0/resolution;
    vec2 ndc=local.xy/local.z;
    vec2 uv=ndc*(scale*.5)+.5;
    vec3 u=areaCubeVector(light.axisU.xyz,face);
    vec3 v=areaCubeVector(light.axisV.xyz,face);
    vec2 projected=(abs(u.xy-ndc*u.z)+abs(v.xy-ndc*v.z))*(scale*.5/local.z);
    float maxLod=float(textureQueryLevels(areaMomentMaps)-1);
    float searchLod=clamp(log2(max(max(projected.x,projected.y)*resolution,1.0)),0.0,maxLod);
    vec4 search=textureLod(areaMomentMaps,vec3(uv,view),searchLod);
    // Remove the known empty-map mass before estimating blocker depth. For a
    // two-point distribution (caster warp b, far/background warp f),
    // b=(E[t^2]-f^2)/(E[t]-f)-f. Unlike taking log(E[t]), this does not push a
    // small blocker toward far depth when most of the search is empty. Multiple
    // caster depths still make this a bounded approximation.
    float farWarp=exp(-areaMomentExponent),mean=-search.z;
    float foreground=mean-farWarp;
    float blockerWarp=foreground>1e-6?(search.w-farWarp*farWarp)/foreground-farWarp:farWarp;
    float blocker=clamp(-log(clamp(blockerWarp,farWarp,1.0))/areaMomentExponent,0.0,receiver);
    float ratio=max(receiver/max(blocker,1e-5)-1.0,0.0);
    ratio=min(ratio,8.0)*areaMomentSoftness;
    vec2 footprint=projected*ratio;
    float lod=clamp(log2(max(max(footprint.x,footprint.y)*resolution,1.0))-1.0,0.0,maxLod);
    float margin=.5*exp2(lod)/resolution;
    vec2 center=clamp(uv,vec2(margin),vec2(1.0-margin));
    vec4 moments=textureLod(areaMomentMaps,vec3(center,view),lod);
    if(areaMomentTaps==5u) {
        vec2 offset=footprint*.5;
        moments*=.5;
        moments+=.125*(textureLod(areaMomentMaps,vec3(clamp(uv+offset,vec2(margin),vec2(1.0-margin)),view),lod)+
                       textureLod(areaMomentMaps,vec3(clamp(uv-offset,vec2(margin),vec2(1.0-margin)),view),lod)+
                       textureLod(areaMomentMaps,vec3(clamp(uv+vec2(offset.x,-offset.y),vec2(margin),vec2(1.0-margin)),view),lod)+
                       textureLod(areaMomentMaps,vec3(clamp(uv+vec2(-offset.x,offset.y),vec2(margin),vec2(1.0-margin)),view),lod));
    }
    // Bound raster quantization bias by the current base-map texel footprint.
    return areaMomentEvaluate(moments,max(receiver-2e-5,0.0));
}
float filterableAreaVisibility(LightRecord light,vec3 position,vec3 N,float resolution) {
    vec3 R=position-light.positionRange.xyz;
    if(dot(R,light.directionOuter.xyz)<=1e-6)return 1.0;
    if(dot(N,R)>=abs(dot(N,light.axisU.xyz))+abs(dot(N,light.axisV.xyz)))return 1.0;
    uint count=uint(light.axisV.w)&OVR_SHADOW_VIEW_MASK;
    if(count!=24u)return areaMomentOrigin(light,position,resolution);
    vec2 total=vec2(0);
    for(uint origin=0u;origin<4u;++origin) {
        LightRecord part=light;
        part.positionRange.xyz+=light.axisU.xyz*((origin&1u)!=0u?.5:-.5)+
                               light.axisV.xyz*((origin&2u)!=0u?.5:-.5);
        part.axisU.w+=float(origin*6u);
        vec3 d=position-part.positionRange.xyz;
        float cosine=areaShadowQuarterCosine(-dot(d,N),
            .5*vec2(abs(dot(N,light.axisU.xyz)),abs(dot(N,light.axisV.xyz))));
        float distance2=dot(d,d);
        float weight=max(dot(d,light.directionOuter.xyz),0.0)*cosine/max(distance2*distance2,1e-20);
        part.axisU.xyz*=.5;part.axisV.xyz*=.5;
        if(weight>0.0)total+=vec2(areaMomentOrigin(part,position,resolution),1)*weight;
    }
    return total.y>0.0?total.x/total.y:1.0;
}
