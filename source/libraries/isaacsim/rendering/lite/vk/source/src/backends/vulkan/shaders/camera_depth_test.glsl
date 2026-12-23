// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_CAMERA_DEPTH_TEST_GLSL
#define OVR_CAMERA_DEPTH_TEST_GLSL
bool cameraDepthFinite4(vec4 v) { return !any(isnan(v)) && !any(isinf(v)); }

// Current-frame reverse-Z coverage proof shared by ordinary instance bounds
// and selected regional bounds. The hierarchy starts at 8x8 viewport cells;
// padded texture dimensions do not describe the viewport's aspect or size.
// Only reason6 proves occlusion. Invalid bounds and near-plane crossings fail
// open, and every cell of the conservative projected rectangle is tested.
// WGSL cannot pass a texture and sampler pair: under OVR_WGSL the hierarchy is the
// including shader's cameraHierarchy, and the function takes no hierarchy argument.
#ifdef OVR_WGSL
#define OVR_CAMERA_HIERARCHY_PARAMETER
#define depthHierarchy cameraHierarchy
#else
#define OVR_CAMERA_HIERARCHY_PARAMETER sampler2D depthHierarchy,
#endif
uint cameraDepthOcclusionReason(vec4 lower,vec4 upper,mat4 model,
    mat4 viewProjection,uvec2 viewport,OVR_CAMERA_HIERARCHY_PARAMETER
    int cellBudget,out bool inFront) {
    inFront=false;
    if(!cameraDepthFinite4(lower)||!cameraDepthFinite4(upper)||any(greaterThan(lower.xyz,upper.xyz)))return 3u;
    vec3 margin=2e-5*max(vec3(1),max(abs(lower.xyz),abs(upper.xyz)));
    vec2 lo=vec2(1e30),hi=vec2(-1e30);float nearest=0,farthest=1;
    for(uint i=0u;i<8u;++i) {
        vec3 p=mix(lower.xyz-margin,upper.xyz+margin,bvec3((i&1u)!=0u,(i&2u)!=0u,(i&4u)!=0u));
        vec4 clip=viewProjection*(model*vec4(p,1));
        // Near-plane crossings, projective/invalid bounds fail open.
        if(!cameraDepthFinite4(clip))return 3u;
        if(clip.w<=1e-5)return 4u;
        if(clip.z<=0)return 8u;
        if(clip.z>=clip.w)return 9u;
        vec3 ndc=clip.xyz/clip.w;
        vec2 pixel=(ndc.xy*vec2(.5,-.5)+.5)*vec2(viewport);
        lo=min(lo,pixel);hi=max(hi,pixel);nearest=max(nearest,ndc.z);farthest=min(farthest,ndc.z);
    }
    lo=clamp(lo-2,vec2(0),vec2(viewport)-1);
    hi=clamp(hi+2,vec2(0),vec2(viewport)-1);
    float size=max(hi.x-lo.x,hi.y-lo.y)/8;
    int level=clamp(int(ceil(log2(max(1,size)))),0,textureQueryLevels(depthHierarchy)-1);
    ivec2 a=ivec2(floor(lo/(8*exp2(float(level))))),b=ivec2(floor(hi/(8*exp2(float(level)))));
    // A square two-by-two footprint can contain mostly unrelated background
    // for long thin projected bounds. Spend up to cellBudget conservative cells
    // on the finest complete rectangle instead. This still proves coverage of
    // every pixel in the bound; no corners-only or center-sample heuristic.
    while(level>0) {
        float cell=8*exp2(float(level-1));
        ivec2 finerA=ivec2(floor(lo/cell)),finerB=ivec2(floor(hi/cell));
        ivec2 count=finerB-finerA+1;
        if(count.x*count.y>cellBudget)break;
        --level;a=finerA;b=finerB;
    }
    float depth=1,closest=0;
    for(int y=a.y;y<=b.y;++y)for(int x=a.x;x<=b.x;++x) {
        vec2 range=texelFetch(depthHierarchy,ivec2(x,y),level).rg;
        depth=min(depth,range.x);closest=max(closest,range.y);
    }
    inFront=farthest>closest+1e-5;
    return nearest+1e-5<depth?6u:depth<=0?10u:5u;
}
#ifdef OVR_WGSL
#undef depthHierarchy
#endif
#endif
