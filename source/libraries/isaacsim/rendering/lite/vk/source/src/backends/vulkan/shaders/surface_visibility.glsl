// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

layout(set=5,binding=0) uniform sampler2D surfaceDiffuseVisibility;
layout(set=5,binding=1) uniform sampler2D surfaceSpecularVisibility;
layout(set=5,binding=2) uniform sampler2D surfaceCoatVisibility;
layout(set=5,binding=3) uniform sampler2D surfaceVisibilityGuide;
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
#define surfaceVisibilityFlags environmentTraversalWords
#else
layout(set=5,binding=4,std430) buffer SurfaceVisibilityProfile { uint surfaceVisibilityFlags[]; };
#endif
layout(constant_id=9) const bool profileSurfaceVisibility=false;
layout(constant_id=10) const uint visibilityStride=1u;
float visibilityMetadata(float value) { return value>=0?value:-1-value; }
bvec3 reconstructEnvironmentVisibility(vec3 N,float roughness,float metallic,vec3 material,
                                       out EnvironmentVisibilitySignals result) {
    result=EnvironmentVisibilitySignals(vec3(0),vec3(0),vec3(0));
    ivec2 pixel=ivec2(gl_FragCoord.xy);
    if(visibilityStride==1u) {
        result.diffuse=texelFetch(surfaceDiffuseVisibility,pixel,0).rgb;
        result.specular=texelFetch(surfaceSpecularVisibility,pixel,0).rgb;
        result.coat=texelFetch(surfaceCoatVisibility,pixel,0).rgb;
        return bvec3(true);
    }
    uvec2 identity=texelFetch(surfaceIds,pixel,0).xy;
    vec2 position=vec2(pixel)/float(visibilityStride);
    ivec2 lower=ivec2(floor(position)),extent=textureSize(surfaceDiffuseVisibility,0);
    vec2 f=fract(position);
    bvec3 valid=bvec3(true);
    vec3 loD=vec3(1),hiD=vec3(0),loS=vec3(1),hiS=vec3(0),loC=vec3(1),hiC=vec3(0);
    bool exact=all(equal(f,vec2(0)));
    for(int y=0;y<2;++y) for(int x=0;x<2;++x) {
        float weight=(x==0?1-f.x:f.x)*(y==0?1-f.y:f.y);
        if(weight<=0) continue;
        ivec2 q=clamp(lower+ivec2(x,y),ivec2(0),extent-1);
        // Strict same-primitive reuse avoids crossing depth, instance or
        // material boundaries; thin surfaces use direct evaluation instead.
        if(any(notEqual(texelFetch(surfaceIds,q*int(visibilityStride),0).xy,identity))) { valid=bvec3(false); continue; }
        vec4 guide=texelFetch(surfaceVisibilityGuide,q,0);
        if(guide.w<0 || dot(guide.xyz,N)<.99) { valid=bvec3(false); continue; }
        vec4 d=texelFetch(surfaceDiffuseVisibility,q,0);
        vec4 s=texelFetch(surfaceSpecularVisibility,q,0);
        vec4 c=texelFetch(surfaceCoatVisibility,q,0);
        bool coatMatches=abs(visibilityMetadata(d.w)-material.y)<.02;
        valid.x=valid.x && d.w>=0 && coatMatches;
        valid.y=valid.y && s.w>=0 && coatMatches && abs(guide.w-roughness)<.02 && abs(visibilityMetadata(s.w)-material.x)<.02;
        valid.z=valid.z && c.w>=0 && abs(visibilityMetadata(c.w)-material.z)<.02;
        result.diffuse+=weight*d.rgb; result.specular+=weight*s.rgb; result.coat+=weight*c.rgb;
        loD=min(loD,d.rgb); hiD=max(hiD,d.rgb); loS=min(loS,s.rgb); hiS=max(hiS,s.rgb); loC=min(loC,c.rgb); hiC=max(hiC,c.rgb);
    }
    if(!exact) {
        valid.x=valid.x && all(lessThanEqual(hiD-loD,vec3(.25)));
        // Preserve sharp reflections, and avoid reweighting colored-metal
        // visibility using a neighboring base-color texture value.
        valid.y=valid.y && roughness>=.2 && !(metallic>0 && textureIndices.x>=0) && all(lessThanEqual(hiS-loS,vec3(.25)));
        valid.z=valid.z && material.z>=.2 && all(lessThanEqual(hiC-loC,vec3(.25)));
    }
    return valid;
}
void reportEnvironmentReuse(bvec3 needed,bvec3 reused) {
    if(!profileSurfaceVisibility) return;
    uint flags=1u;
    for(uint i=0u;i<3u;++i) {
        if(needed[i]) flags|=16u<<i;
        if(needed[i] && reused[i]) flags|=2u<<i;
    }
    ivec2 extent=textureSize(surfaceIds,0);
    surfaceVisibilityFlags[uint(gl_FragCoord.y)*uint(extent.x)+uint(gl_FragCoord.x)]=flags;
}
