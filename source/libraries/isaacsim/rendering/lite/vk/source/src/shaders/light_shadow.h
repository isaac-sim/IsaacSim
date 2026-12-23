// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../../include/ovr/detail/shadow_metadata.h"
// Relative float rounding allowed on orthographic (sun) receiver depth, in
// units of the depth row's magnitude at the receiver (lightShadowDepthBias).
#ifndef OVR_ORTHO_SHADOW_ROUNDING
#define OVR_ORTHO_SHADOW_ROUNDING 4.7683716e-7
#endif
// Shared view selection and receiver bias. Backend wrappers provide depth PCF.
#ifdef __METAL_VERSION__
constant bool evaluateLightShadows [[function_constant(2)]];
#define LS_VEC2 float2
#define LS_VEC3 float3
#define LS_VEC4 float4
#define LS_MAT4 float4x4
#else
layout(constant_id=2) const bool evaluateLightShadows=false;
#define LS_VEC2 vec2
#define LS_VEC3 vec3
#define LS_VEC4 vec4
#define LS_MAT4 mat4
#endif
uint lightShadowFace(LightRecord light,LS_VEC3 position) {
    LS_VEC3 d=position-light.positionRange.xyz,a=abs(d);
    uint axis=a.x>=a.y && a.x>=a.z?0u:a.y>=a.z?1u:2u;
    return axis*2u+(d[axis]<0?1u:0u);
}
uint lightShadowCascade(LightRecord light,float depth) {
    return uint(depth>light.axisU.x)+uint(depth>light.axisU.y)+uint(depth>light.axisU.z);
}
float lightShadowBlend(LightRecord light,float depth,uint cascade) {
    if(cascade>=3u)return 0;
    float start=light.axisV[cascade],end=light.axisU[cascade];
    // A sub-ULP interval may collapse after conversion to the GPU record.
    if(end<=start)return depth>=end?1:0;
    return smoothstep(start,end,depth);
}
LS_VEC3 lightShadowCoord(LS_MAT4 m,LS_VEC3 p,LS_VEC3 N,float resolution,LS_VEC3 depth,bool perspective) {
    LS_VEC4 clip=m*LS_VEC4(p,1);
    if(!perspective) {
        LS_VEC3 row=LS_VEC3(m[0][0],m[1][0],m[2][0]);
        float texel=2*abs(clip.w)/(resolution*max(length(row),1e-12));
        clip=m*LS_VEC4(p+N*texel*.2,1);
    }
    if(perspective) clip.z=depth.x*clip.w+depth.y;
    return clip.w>1e-8?clip.xyz/clip.w:LS_VEC3(2);
}
// Axis variances of a camera pixel projected into shadow texels. Bilinear PCF
// uses a phase-averaged tent variance of 1/6 texel^2; offsets supply the rest.
// Ignore cross-covariance and cap the standard deviation at three texels: a
// bounded four-tap approximation, not exact anisotropic footprint integration.
LS_VEC2 lightShadowVariance(LS_MAT4 m,LS_VEC3 p,LS_VEC3 ndc,
                         LS_VEC3 receiverDx,LS_VEC3 receiverDy,float resolution) {
    LS_VEC3 w=LS_VEC3(m[0][3],m[1][3],m[2][3]);
    LS_VEC3 x=LS_VEC3(m[0][0],m[1][0],m[2][0])-ndc.x*w;
    LS_VEC3 y=LS_VEC3(m[0][1],m[1][1],m[2][1])-ndc.y*w;
    float scale=.5*resolution/(dot(w,p)+m[3][3]);
    LS_VEC2 sx=LS_VEC2(dot(x,receiverDx),dot(y,receiverDx))*scale;
    LS_VEC2 sy=LS_VEC2(dot(x,receiverDy),dot(y,receiverDy))*scale;
    return (sx*sx+sy*sy)/12-LS_VEC2(1.0/6);
}
// Relative projection error includes cancellation in the world-to-light W row.
// Add a small slope-dependent raster guard; this is an empirical allowance for
// subpixel vertex snapping, not a guarantee for arbitrary triangles/coordinates.
float lightShadowDepthBias(LS_MAT4 m,LS_VEC3 p,LS_VEC3 ndc,LS_VEC3 depth,
                          LS_VEC2 gradient,float resolution,bool perspective) {
    // Orthographic depth carries the rounding of both the receiver position
    // and the depth row's dot product with it, which grows with distance from
    // the world origin (a scene 100 km out has ~8 mm position ulps). Scale
    // the bias with that magnitude; near the origin it stays ~1e-7.
    if(!perspective) {
        LS_VEC3 zrow=LS_VEC3(m[0][2],m[1][2],m[2][2]);
        return 1e-7+OVR_ORTHO_SHADOW_ROUNDING*(dot(abs(zrow),abs(p))+abs(m[3][2]));
    }
    LS_VEC3 w=LS_VEC3(m[0][3],m[1][3],m[2][3]);
    float distance=abs(dot(w,p)+m[3][3]);
    float condition=(dot(abs(w),abs(p))+abs(m[3][3]))/max(distance,1e-12);
    return 4.7683716e-7*(abs(depth.x)+abs(ndc.z-depth.x)*max(1.0,condition))
           +dot(abs(gradient),LS_VEC2(2*depth.z/resolution));
}
// Exact projective depth slope on the geometric receiver plane. Computing it
// algebraically avoids derivatives inside a divergent per-cluster light loop.
LS_VEC2 lightShadowGradient(LS_MAT4 m,LS_VEC3 ndc,LS_VEC3 N,LS_VEC3 depth,bool perspective) {
    LS_VEC3 w=LS_VEC3(m[0][3],m[1][3],m[2][3]);
    LS_VEC3 x=LS_VEC3(m[0][0],m[1][0],m[2][0])-ndc.x*w;
    LS_VEC3 y=LS_VEC3(m[0][1],m[1][1],m[2][1])-ndc.y*w;
    LS_VEC3 z=LS_VEC3(m[0][2],m[1][2],m[2][2])-ndc.z*w;
    if(perspective) z=(depth.x-ndc.z)*w;
    float denominator=dot(x,cross(y,N));
    if(abs(denominator)<1e-6*length(x)*length(y))return LS_VEC2(0);
    return LS_VEC2(dot(z,cross(y,N)),dot(z,cross(N,x)))/denominator;
}
#undef LS_VEC2
#undef LS_VEC3
#undef LS_VEC4
#undef LS_MAT4
