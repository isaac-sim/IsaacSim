#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Forward material shading for WebGPU. This is the Vulkan mesh.frag forward
// path without its Vulkan-only features (environment visibility/fields,
// receiver caches, retained area visibility, surface reuse and MDL
// programs). Bindings keep their Vulkan numbers; the build
// splits combined samplers and maps the bindless texture table to buckets.
// Shared lighting, shadow and environment code comes from src/shaders.
#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#include "../../../../include/ovr/detail/surface_identity_layout.h"
#include "lighting.glsl"
layout(location=0) in vec3 vertexColor;
layout(location=1) in vec3 worldPosition;
layout(location=2) in vec3 worldNormal;
layout(location=3) flat in vec4 surface;
layout(location=4) flat in vec4 emission;
layout(location=5) in vec2 texcoord;
layout(location=6) flat in ivec4 textureIndices;
layout(location=7) flat in vec4 textureParams;
layout(location=8) flat in vec2 occlusionFactors;
layout(location=9) flat in ivec2 extraTextures;
layout(location=11) flat in vec3 opacityParams;
layout(location=12) flat in ivec3 opacityMap;
layout(location=13) flat in vec4 pbr;
layout(location=15) in vec3 derivativePosition;
layout(location=0) out vec4 color;
// The material's texture wrap modes, above the UV reflection bits of emission.w (GpuMaterialParams::uv_wrap): per
// axis 0 repeat (the material sampler's), 1 clamp, 2 mirror, 3 black outside [0,1]. Lookups keep the derivatives of
// the unwrapped coordinates, so mip selection does not jump at a mirrored or repeated seam.
float ovrWrapCoordinate(float c,uint mode,float size) {
    if(mode==1u) return clamp(c,.5/size,1.0-.5/size);
    if(mode==2u) { float t=c-2.0*floor(c*.5); return t>1.0 ? 2.0-t : t; }
    return c;
}
vec4 ovrWrappedSampleGrad(int index,vec2 uv,vec2 dx,vec2 dy) {
    if(index>=OVR_UDIM_TAG)return ovrSampleGrad(index,uv,dx,dy,vec4(0));
    uint wrap=uint(int(emission.w))>>2u;
    if(wrap!=0u) {
        uvec2 mode=uvec2(wrap&3u,(wrap>>2u)&3u);
        if((mode.x==3u && (uv.x<0.0 || uv.x>1.0)) || (mode.y==3u && (uv.y<0.0 || uv.y>1.0))) return vec4(0);
        vec2 size=vec2(ovr_textureSize(index,0));
        uv=vec2(ovrWrapCoordinate(uv.x,mode.x,size.x),ovrWrapCoordinate(uv.y,mode.y,size.y));
    }
    return ovr_textureGrad(index,uv,dx,dy);
}
vec4 ovrWrappedSample(int index,vec2 uv) { return ovrWrappedSampleGrad(index,uv,dFdxFine(uv),dFdyFine(uv)); }
#undef OVR_MATERIAL_SAMPLE
#define OVR_MATERIAL_SAMPLE(index,uv) ovrWrappedSample(index,uv)
#include "opacity.glsl"
#include "mip_extent.glsl"
#define OVR_PIXEL_COORD gl_FragCoord
#ifdef OVR_DIFFUSE_IRRADIANCE
// Scene-probe GI (diffuse_gi.cpp): the probe field at binding 21 and the software scene at group 3, which the
// filtered-witness connectivity (constant 53) queries for the probe connections it cannot rule out by distance.
#define OVR_DIFFUSE_REFLECTION 1
// Area-shadow segments (areaSoftwareRayVisibility) pass partially covering blended surfaces at their transmittance;
// the probe connections test visibility==0, which only opaque surfaces give.
#define OVR_SOFTWARE_TRANSMITTANCE
#include "diffuse_irradiance.glsl"
#endif

layout(set=0,binding=2) uniform sampler2D cameraDepth;
layout(set=0,binding=6) uniform sampler2D screenOcclusion;
layout(set=0,binding=1) uniform sampler2DShadow shadowMap;
float keyVisibility(vec3 N,vec3 L) {
    if(lighting.shadowParams.z<.5) return 1;
    vec4 lp=lighting.shadowMatrix*vec4(worldPosition,1);
    lp+=lighting.shadowMatrix*vec4(N*lighting.shadowParams.y*abs(lp.w),0);
    if(abs(lp.w)<1e-6) return 1;
    vec3 ndc=lp.xyz/lp.w;
    if(any(lessThan(ndc,vec3(-1,-1,0))) || any(greaterThan(ndc,vec3(1)))) return 1;
    // Shadow passes flip clip Y, reproducing Vulkan's positive-height
    // viewport, so +Y maps to +V exactly as in the Vulkan shader.
    vec2 uv=ndc.xy*.5+.5;
    float b=lighting.shadowParams.x;
    float bias=max(b*(1-max(dot(N,L),0)),b*.35);
    vec2 step=1.0/vec2(textureSize(shadowMap,0));
    float lit=0;
    for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
        vec2 tap=uv+vec2(x,y)*1.2*step;
        float weight=(x==0?6:5)*(y==0?6:5);
        bool inside=all(greaterThanEqual(tap,vec2(0))) && all(lessThanEqual(tap,vec2(1)));
        lit+=weight*(inside?textureLod(shadowMap,vec3(tap,ndc.z-bias),0):1);
    }
    return mix(1-lighting.shadowParams.w,1,lit/256);
}
const float PI=3.141592653589793;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20 ? value*inversesqrt(magnitude) : fallback;
}
// The diffuse layer weight follows the interpolated surface normal, not the
// normal map's (Vulkan mesh.frag). Set before lighting; negative keeps the
// BRDF's own cosine.
float layerViewCosine=-1.0;
#define PBR_LAYER_NV(nv) (layerViewCosine>=0.0?layerViewCosine:(nv))
// The base lobe's grazing reflectance (Vulkan mesh.frag): MDL's OmniPBR layering gives mix(specular, 1, metallic)
// and the layer's own weight, UsdPreviewSurface mix(1, diffuseColor, metallic); the default rule's 1 overstated both
// (a warehouse floor's grazing reflections by a third). Applied only to the lobe recognised by its F0.
vec3 shadingF0=vec3(-1.0),shadingF90=vec3(-1.0);
float shadingLayerF0=-1.0,shadingLayerF90=-1.0;
#define PBR_F90(f0) (shadingF90.x>=0.0 && all(lessThan(abs((f0)-shadingF0),vec3(1e-6)))?shadingF90:clamp(50.0*(f0),0.0*(f0),0.0*(f0)+1.0))
#define PBR_LAYER_F90(f0) (shadingLayerF90>=0.0 && abs((f0)-shadingLayerF0)<1e-6?shadingLayerF90:clamp(50.0*(f0),0.0,1.0))
#include "../../../shaders/pbr.h"
#include "shading_frame.glsl"
#define OVR_CLUSTER_SHADING
#include "../../../shaders/cluster.h"
#include "../../../shaders/lighting_lut.h"
// Screen-space specular occlusion (screenReflectionVisibility below). The environment's reflection keeps
// screenSpecularVisibility; a rectangle light's is occluded only when the trace's hit (screenHitDistance along
// screenReflection) comes before the reflection reaches the light's plane.
float screenSpecularVisibility=1.0,screenHitDistance=1e30,screenHitWeight=0.0;
vec3 screenReflection=vec3(0,0,1);
float screenLightVisibility(vec3 lightPosition,vec3 lightNormal) {
    if(screenHitWeight<=0.0) return 1.0;
    vec3 toLight=lightPosition-worldPosition;
    float along=dot(screenReflection,lightNormal);
    float reach=abs(along)>1e-4?dot(toLight,lightNormal)/along:length(toLight);
    if(!(reach>0.0)) reach=length(toLight);
    return screenHitDistance<reach?1.0-screenHitWeight:1.0;
}
#define AREA_SPECULAR_VISIBILITY screenLightVisibility(light.positionRange.xyz,light.directionOuter.xyz)
// Ratio-estimated broad-rectangle specular (area_light.h areaRatioSpecular): OVR_AREA_SPECULAR_SAMPLES directions.
layout(constant_id=76) const uint areaRatioSamples=0u;
#define AREA_RATIO_SAMPLES areaRatioSamples
// The frame serial (displayControl.y) gives each frame new directions: jittered or accumulated frames average
// independent estimates instead of repeating one per-pixel pattern fixed to the screen.
#define AREA_RATIO_SEED (uint(gl_FragCoord.x)*1973u+uint(gl_FragCoord.y)*9277u+\
                         uint(lighting.displayControl.y)*2654435761u)
#ifdef OVR_DIFFUSE_REFLECTION
// Sky portals (DiffuseGi::skyPortals): the clear panes the environment enters through, grouped by wall plane.
layout(set=3,binding=5,std430) readonly buffer SkyPortals { uvec4 skyPortalCount; vec4 skyPortalBoxes[]; };
// Whether the mirror ray from P leaves through a portal before the screen trace's hit (1 or 0), or -1 without
// portals. Lit only through openings, a closed hall shows the environment in a reflection exactly where its ray
// passes a pane; the probes, metres apart, spread a clerestory band over every glossy direction near it.
float skyPortalOpen(vec3 P,vec3 R) {
    uint groups=skyPortalCount.x;
    if(groups==0u)return -1.0;
    vec3 inverse=1.0/mix(R,vec3(1e-12),lessThan(abs(R),vec3(1e-12)));
    uint rectangles=groups*3u;
    float nearest=1e30;
    for(uint g=0u;g<groups;++g) {
        vec4 low=skyPortalBoxes[3u*g],high=skyPortalBoxes[3u*g+1u],range=skyPortalBoxes[3u*g+2u];
        vec3 a=(low.xyz-P)*inverse,b=(high.xyz-P)*inverse;
        vec3 near=min(a,b),far=max(a,b);
        if(min(min(far.x,far.y),far.z)<max(max(max(near.x,near.y),near.z),0.0))continue;
        int axis=int(low.w);
        float t=(high.w-P[axis])*inverse[axis];
        if(!(t>0.0) || t>=nearest)continue;
        vec3 q=P+R*t;
        vec2 uv=vec2(q[(axis+1)%3],q[(axis+2)%3]);
        uint first=uint(range.x),count=uint(range.y);
        for(uint m=0u;m<count;++m) {
            vec4 r=skyPortalBoxes[rectangles+first+m];
            if(all(greaterThanEqual(uv,r.xy)) && all(lessThanEqual(uv,r.zw))) { nearest=t; break; }
        }
    }
    return nearest<screenHitDistance?1.0:0.0;
}
// The portal answer for this fragment's reflection and its weight (main).
float skyPortal=-1.0,skyPortalWeight=0.0;
#endif
#include "../../../shaders/area_light.h"
#include "../../../shaders/diffuse_light.h"
layout(set=0,binding=8,std430) readonly buffer LightData { LightRecord lights[]; };
layout(set=0,binding=9,std430) readonly buffer Counts { uint counts[]; };
layout(set=0,binding=10,std430) readonly buffer Indices { uint indices[]; };
layout(set=0,binding=11,std140) uniform Parameters { ClusterParams clusters; };
#include "../../../shaders/light_shadow.h"
layout(set=0,binding=13,std140) uniform ShadowParameters { mat4 lightShadowMatrices[256]; };
layout(set=0,binding=14) uniform sampler2DShadow lightShadowAtlas;
#define OVR_AREA_EXPLICIT_LOD
#include "../../../shaders/area_shadow.h"
float lightShadowGather(ivec2 tile,ivec2 pixel,vec2 uv,vec2 gradient,
                        float z,float resolution,float bias,float direction,vec2 wx,vec2 wy) {
    vec4 blockers=textureGather(lightShadowRawAtlas,(vec2(tile+pixel)+1)/float(OVR_SHADOW_ATLAS_SIDE));
    vec2 low=(vec2(pixel)+.5)/resolution,high=(vec2(pixel)+1.5)/resolution;
    // Gather order is (0,1), (1,1), (1,0), (0,0).
    vec4 dx=(vec4(low.x,high.x,high.x,low.x)-uv.x)*2;
    vec4 dy=(vec4(high.y,high.y,low.y,low.y)-uv.y)*2;
    // Extrapolation may leave the light frustum. Clamp after bias so cleared
    // far-depth texels remain visible without changing interior comparisons.
    vec4 depth=clamp(z+gradient.x*dx+gradient.y*dy-bias*direction,vec4(0),vec4(1))*direction;
    blockers*=direction;
    vec4 weights=vec4(wx.x*wy.y,wx.y*wy.y,wx.y*wy.x,wx.x*wy.x);
    return dot(weights,vec4(lessThanEqual(depth,blockers)));
}
// Derivatives are evaluated before the divergent per-light loops.
vec3 receiverDx,receiverDy;
float perspectiveShadowTap(ivec2 tile,vec2 samplePosition,vec2 uv,vec2 gradient,float z,float resolution,float bias) {
    ivec2 start=ivec2(floor(samplePosition));
    vec2 f=fract(samplePosition);
    vec2 wx=vec2(1-f.x,f.x),wy=vec2(1-f.y,f.y);
    if(all(greaterThanEqual(start,ivec2(0))) && all(lessThan(start,ivec2(int(resolution)-1))))
        return lightShadowGather(tile,start,uv,gradient,z,resolution,bias,-1,wx,wy);
    float sum=0;
    for(int y=0;y<2;++y)for(int x=0;x<2;++x) {
        ivec2 pixel=clamp(start+ivec2(x,y),ivec2(0),ivec2(int(resolution)-1));
        vec2 center=(vec2(pixel)+.5)/resolution;
        float depth=clamp(z+dot(gradient,(center-uv)*2)+bias,0,1);
        float blocker=texelFetch(lightShadowRawAtlas,tile+pixel,0).r;
        sum+=wx[x]*wy[y]*(depth>=blocker?1:0);
    }
    return sum;
}
float lightShadowPcf(uint view,vec3 ndc,vec3 receiverNormal,float resolution,vec3 depthParameters,bool reversed) {
    uint grid=uint(float(OVR_SHADOW_ATLAS_SIDE)/resolution);
    if(any(greaterThan(abs(ndc.xy),vec2(1))) || ndc.z<0 || ndc.z>1)return 1;
    vec2 uv=ndc.xy*.5+.5;
    vec2 gradient=lightShadowGradient(lightShadowMatrices[view],ndc,receiverNormal,depthParameters,reversed);
    float bias=lightShadowDepthBias(lightShadowMatrices[view],worldPosition,ndc,depthParameters,gradient,resolution,reversed);
    float direction=reversed?-1:1;
    vec2 position=uv*resolution-.5;
    ivec2 start=ivec2(floor(position))-1;
    vec2 fraction=fract(position);
    vec4 wx=vec4(1-fraction.x,1,1,fraction.x),wy=vec4(1-fraction.y,1,1,fraction.y);
    ivec2 tile=ivec2(view%grid,view/grid)*int(resolution);
    if(reversed) {
        vec2 variance=lightShadowVariance(lightShadowMatrices[view],worldPosition,ndc,receiverDx,receiverDy,resolution);
        if(all(lessThanEqual(variance,vec2(0))))
            return perspectiveShadowTap(tile,position,uv,gradient,ndc.z,resolution,bias);
        // Four distinct strata on each axis, zero mean/covariance and unit
        // axis variance. The rotated pattern avoids two-column filter steps.
        vec2 radius=min(vec2(3),sqrt(max(vec2(0),variance)))*.4472135955;
        float a=perspectiveShadowTap(tile,position+radius*vec2(-3,-1),uv,gradient,ndc.z,resolution,bias);
        float b=perspectiveShadowTap(tile,position+radius*vec2(-1,3),uv,gradient,ndc.z,resolution,bias);
        float c=perspectiveShadowTap(tile,position+radius*vec2(1,-3),uv,gradient,ndc.z,resolution,bias);
        float d=perspectiveShadowTap(tile,position+radius*vec2(3,1),uv,gradient,ndc.z,resolution,bias);
        return (a+b+c+d)*.25;
    }
    // Interior footprints need four vector gathers. Keep clamped scalar
    // reads at atlas tile boundaries, where a gather would sample neighbors.
    if(all(greaterThanEqual(start,ivec2(0))) &&
       all(lessThanEqual(start,ivec2(int(resolution)-4)))) {
        float a=lightShadowGather(tile,start,uv,gradient,ndc.z,resolution,bias,direction,wx.xy,wy.xy);
        float b=lightShadowGather(tile,start+ivec2(2,0),uv,gradient,ndc.z,resolution,bias,direction,wx.zw,wy.xy);
        float c=lightShadowGather(tile,start+ivec2(0,2),uv,gradient,ndc.z,resolution,bias,direction,wx.xy,wy.zw);
        float d=lightShadowGather(tile,start+ivec2(2,2),uv,gradient,ndc.z,resolution,bias,direction,wx.zw,wy.zw);
        return (a+b+c+d)/9;
    }
    float sum=0;
    for(int y=0;y<4;++y)for(int x=0;x<4;++x) {
        ivec2 pixel=clamp(start+ivec2(x,y),ivec2(0),ivec2(int(resolution)-1));
        vec2 center=(vec2(pixel)+.5)/resolution;
        float depth=clamp(ndc.z+dot(gradient,(center-uv)*2)-bias*direction,0,1)*direction;
        float blocker=texelFetch(lightShadowRawAtlas,tile+pixel,0).r*direction;
        sum+=wx[x]*wy[y]*(depth<=blocker?1:0);
    }
    return sum/9;
}
#ifdef OVR_DIFFUSE_IRRADIANCE
// OVR_AREA_SHADOW_RAY_SAMPLES=N with scene-probe GI: shadowed rectangles' visibility from N segments per pixel to
// points on the emitter, tested against GI's software scene (the Vulkan hardware estimator, area_shadow_ray.glsl,
// on software queries). The sample pattern is fixed per pixel and light: a frame seed in the lighting block would
// change it every frame and make the GI field relight every probe; supersampled frames still average distinct ones.
layout(constant_id=77) const uint areaShadowRaySamples=0u;
// OVR_AREA_SHADOW_RAY_PASS: traced lights (shadowed rectangles, and spheres, spots and suns with
// OVR_AREA_SHADOW_SPHERES=1 / _SUN=1; a positive view marker with no views) read the denoised reduced-resolution
// ray-traced visibility (area_visibility.comp, area_denoise.comp) instead of shadow maps.
layout(constant_id=78) const uint areaTracedVisibility=0u;
// Per grid pixel: half2 (visibility, receiver distance from the eye; 0 = no surface), octahedral normal (snorm2x16).
// Plane 0 (rectangles) then, from the next 256-byte boundary, plane 1 (spheres, spots and suns).
layout(set=0,binding=37,std430) readonly buffer AreaResolved { uvec2 areaResolved[]; };
vec3 areaOctahedralDecode(vec2 e) {
    vec3 n=vec3(e,1-abs(e.x)-abs(e.y));
    if(n.z<0)n.xy=(1-abs(n.yx))*vec2(n.x>=0?1:-1,n.y>=0?1:-1);
    return normalize(n);
}
// The traced visibility at this fragment from the reduced grid: the four cells around it, bilinearly weighted and
// kept only where their receiver lies at this fragment's distance (within 3%) and faces its way, so a shadow does not
// bleed across a silhouette or a contact edge onto the surface beside it. With none kept, the best-matching cell.
float areaTracedResolve(uint divisor,vec3 normal,bool points) {
    uint width=(uint(textureSize(cameraDepth,0).x)+divisor-1u)/divisor;
    uint height=(uint(textureSize(cameraDepth,0).y)+divisor-1u)/divisor;
    uint plane=points?(width*height+31u)/32u*32u:0u;
    vec2 grid=gl_FragCoord.xy/float(divisor)-.5;
    ivec2 base=ivec2(floor(grid));
    vec2 f=grid-vec2(base);
    float here=length(worldPosition-lighting.eye.xyz);
    float sum=0,total=0,best=-1,bestValue=1;
    for(int i=0;i<4;++i) {
        ivec2 q=clamp(base+ivec2(i&1,i>>1),ivec2(0),ivec2(width-1u,height-1u));
        uvec2 cell=areaResolved[plane+uint(q.y)*width+uint(q.x)];
        vec2 value=unpackHalf2x16(cell.x);
        if(!(value.y>0))continue;
        float depth=max(0,1-abs(value.y-here)/(.03*here));
        float facing=pow(max(dot(areaOctahedralDecode(unpackSnorm2x16(cell.y)),normal),0),4);
        float bilinear=((i&1)!=0?f.x:1-f.x)*((i>>1)!=0?f.y:1-f.y);
        float match=depth*facing;
        if(match*(bilinear+.01)>best){best=match*(bilinear+.01);bestValue=value.x;}
        sum+=bilinear*match*value.x;
        total+=bilinear*match;
    }
    return total>1e-4?sum/total:bestValue;
}
uint areaRayHash(uint x) {
    x^=x>>16; x*=0x7feb352du; x^=x>>15; x*=0x846ca68bu; return x^(x>>16);
}
float areaSoftwareRayVisibility(LightRecord light,vec3 point,vec3 N) {
    if(dot(light.intensityType.rgb,vec3(1))<=0)return 1;
    vec3 R=point-light.positionRange.xyz;
    float receiver=dot(R,light.directionOuter.xyz);
    if(receiver<=1e-6 || dot(R,R)>=light.positionRange.w*light.positionRange.w)return 1;
    if(dot(N,R)>=abs(dot(N,light.axisU.xyz))+abs(dot(N,light.axisV.xyz)))return 1;
    uvec2 pixel=uvec2(gl_FragCoord.xy);
    uint seed=areaRayHash(pixel.x+pixel.y*7919u+areaRayHash(floatBitsToUint(light.positionRange.x)));
    vec2 rotation=vec2(float(seed>>8),float(areaRayHash(seed)>>8))*(1.0/16777216.0);
    // The software scene holds coarse LOD proxies: start the segments a few pixel footprints off the surface.
    float footprint=max(length(receiverDx),length(receiverDy));
    float magnitude=max(max(abs(point.x),abs(point.y)),abs(point.z));
    vec3 origin=point+N*max(2*footprint,max(1e-4,2e-6*magnitude));
    float weighted=0,total=0;
    for(uint i=0u;i<areaShadowRaySamples;++i) {
        vec2 uv=fract(vec2((float(i)+.5)/float(areaShadowRaySamples),float(bitfieldReverse(i))*2.3283064365386963e-10)+
                      rotation);
        vec3 source=light.positionRange.xyz+light.axisU.xyz*(2*uv.x-1)+light.axisV.xyz*(2*uv.y-1);
        vec3 incident=source-point;
        float cosine=max(dot(N,incident),0);
        if(cosine<=0)continue;
        float distance2=dot(incident,incident);
        float weight=cosine*receiver/max(distance2*distance2,1e-20);
        // t=1 is the emitter; geometry beyond it must not occlude.
        weighted+=weight*raySegmentVisibilityWorld(origin,source-origin,uintBitsToFloat(0x3f7fffffu));
        total+=weight;
    }
    return total>0?clamp(weighted/total,0,1):1;
}
#endif
// prepareLights partitions directional lights before clustered local lights.
// Literal call-site flags let the compiler remove perspective work from suns.
float lightVisibility(LightRecord light,vec3 receiverNormal,bool directional) {
    if(!evaluateLightShadows || light.axisU.w<=0) return 1;
    uint first=uint(light.axisU.w)-1, count=uint(light.axisV.w)&OVR_SHADOW_VIEW_MASK;
    float resolution=float(uint(light.axisV.w)>>OVR_SHADOW_VIEW_BITS);
#ifdef OVR_DIFFUSE_IRRADIANCE
    if(areaTracedVisibility>0u && count==0u && (light.intensityType.w<2.5 || (!directional && evaluateAreaLights))) {
        // The grid is 1/areaTracedVisibility of the frame; its width from the frame extent (binding 2's).
        // max(): the division is compiled even when the constant is 0 (pass off), and Tint rejects dividing by zero.
        return areaTracedResolve(max(areaTracedVisibility,1u),receiverNormal,light.intensityType.w<2.5);
    }
    if(areaShadowRaySamples>0u && !directional && evaluateAreaLights && light.intensityType.w>2.5)
        return areaSoftwareRayVisibility(light,worldPosition,receiverNormal);
#endif
    // A traced light without its visibility here (no views): unshadowed, as a traced rectangle in areaShadowVisibility.
    if(count==0u)return 1;
    if(!directional && evaluateAreaLights && light.intensityType.w>2.5)
        return areaShadowVisibility(light,worldPosition,receiverNormal,resolution);
    float depth=dot(clusters.depthRow,vec4(worldPosition,1));
    uint cascade=directional?lightShadowCascade(light,depth):0u;
    uint view=first+(directional?cascade:count==6u?lightShadowFace(light,worldPosition):0u);
    vec3 depthParameters=directional?vec3(0):light.axisU.xyz;
    vec3 ndc=lightShadowCoord(lightShadowMatrices[view],worldPosition,receiverNormal,resolution,depthParameters,!directional);
    float visibility=lightShadowPcf(view,ndc,receiverNormal,resolution,depthParameters,!directional);
    float blend=directional?lightShadowBlend(light,depth,cascade):0;
    if(blend>0) {
        vec3 next=lightShadowCoord(lightShadowMatrices[view+1],worldPosition,receiverNormal,resolution,depthParameters,!directional);
        visibility=mix(visibility,lightShadowPcf(view+1,next,receiverNormal,resolution,depthParameters,!directional),blend);
    }
    return visibility;
}
vec3 direct(vec3 L,vec3 radiance,vec3 N,vec3 V,vec3 base,float roughness,float metallic,vec3 materialPbr,vec3 energy) {
    return pbrDirect(L,N,V,base,roughness,metallic,materialPbr,energy)*radiance;
}
#include "../../../shaders/environment.h"
vec3 environmentDirection(vec3 d) {
    return vec3(dot(lighting.environmentRotation[0].xyz,d),
                dot(lighting.environmentRotation[1].xyz,d),
                dot(lighting.environmentRotation[2].xyz,d));
}
vec3 environmentSample(vec3 d,float roughness) {
    int index=int(lighting.environmentControl.x);
    float lod=min(environmentSpecularLod(roughness,lighting.environmentControl.z),float(textureQueryLevels(textures[nonuniformEXT(index)])-1));
    vec2 extent=vec2(mipExtent(textureSize(textures[nonuniformEXT(index)],0),int(ceil(lod))));
    vec2 uv=vec2(atan(d.z,d.x)/(2*PI)+.5,acos(clamp(d.y,-1,1))/PI);
    uv.y=clamp(uv.y,.5/extent.y,1-.5/extent.y);
    return textureLod(textures[nonuniformEXT(index)],uv,lod).rgb;
}
vec4 environmentDfg(float nv,float roughness) {
    int index=int(lighting.environmentControl.y);
    vec2 halfTexel=.5/vec2(textureSize(textures[nonuniformEXT(index)],0));
    vec4 value=textureLod(textures[nonuniformEXT(index)],clamp(vec2(nv,roughness),halfTexel,1-halfTexel),0);
    // Prepared GGX tables have no samples below their first texel center.
    // Restore the missing energy variation, anchored to that supplied sample.
    // Legacy RG-only tables retain their authored response.
    if(value.z<=-1.0 && nv<halfTexel.x) {
        vec2 energy=max(value.xy+lightingBrdf(nv,roughness).xy
            -lightingBrdf(halfTexel.x,roughness).xy,vec2(0));
        value.xy=energy/max(1.0,energy.x+energy.y);
    }
    return value;
}
#include "../../../shaders/environment_lobes.h"
vec3 environmentPreparedDiffuseIrradiance(vec3 d,float coat) {
    if(lighting.environmentDiffuseControl.x>=0) {
        int index=int(lighting.environmentDiffuseControl.x);
        vec2 size=vec2(textureSize(textures[nonuniformEXT(index)],0));
        vec2 angular=vec2(atan(d.z,d.x)/(2*PI)+.5,acos(clamp(d.y,-1.0,1.0))/PI);
        vec2 texel=angular*vec2(size.x,size.y-1);
        // Hardware bilinear weights can be quantized. The linear-band
        // correction needs the same full-precision weights as the fetches,
        // or bright HDR fields leak light near a dark-facing normal.
        ivec2 lower=ivec2(floor(texel)),extent=ivec2(size);
        int x0=lower.x%extent.x,x1=(x0+1)%extent.x;
        int y0=clamp(lower.y,0,extent.y-1),y1=min(y0+1,extent.y-1);
        vec2 f=fract(texel);
        vec3 value=mix(
            mix(texelFetch(textures[nonuniformEXT(index)],ivec2(x0,y0),0).rgb,
                texelFetch(textures[nonuniformEXT(index)],ivec2(x1,y0),0).rgb,f.x),
            mix(texelFetch(textures[nonuniformEXT(index)],ivec2(x0,y1),0).rgb,
                texelFetch(textures[nonuniformEXT(index)],ivec2(x1,y1),0).rgb,f.x),f.y);
        value=max(value+environmentIrradianceInterpolation(d,fract(texel),
            vec2(2*PI/size.x,PI/(size.y-1)),lighting.environmentSH),vec3(0));
        if(coat>0) {
            int coated=int(lighting.environmentDiffuseControl.y);
            vec2 coatedSize=vec2(textureSize(textures[nonuniformEXT(coated)],0));
            vec2 coatedUv=(angular*vec2(coatedSize.x,coatedSize.y-1)+.5)/coatedSize;
            value=mix(value,value*clamp(textureLod(textures[nonuniformEXT(coated)],coatedUv,0).rgb,vec3(0),vec3(.96)),coat);
        }
        return max(value,vec3(0));
    }
    return coat>0?environmentCoatedIrradiance(d,lighting.environmentSH,coat)
                 :environmentIrradiance(d,lighting.environmentSH);
}
// The fraction of a reflection that reaches the sky, as the probes saw it (their escaped fraction, narrowed by the
// sky portals and the screen trace): Vulkan's environment visibility is not available here. 1 without probes.
float probeOpen() {
#ifdef OVR_DIFFUSE_REFLECTION
    // What the screen trace finds blocked nearby is surroundings too.
    // The portals only remove sky: a mirror ray that passes no pane sees none, while one that does may still be
    // blocked by what the probes see and the screen does not.
    return diffuseReflection.a*(skyPortal>=0.0?mix(1.0,skyPortal,skyPortalWeight):1.0)*screenSpecularVisibility;
#else
    return screenSpecularVisibility;
#endif
}
#include "probe_reflection.glsl"
// Over the part of the lobe geometry blocks (with a dome), else over the whole lobe.
vec3 probeReflection(float open,bool sky) {
#ifdef OVR_DIFFUSE_REFLECTION
    return sky?probeSceneRadiance()*(1-open):diffuseReflection.rgb;
#else
    return vec3(0);
#endif
}
// Vulkan's imageBasedLight without environment visibility or reflection guides; with scene-probe GI, the probes
// occlude its reflections and supply what they hide (probeReflection).
vec3 imageBasedLight(vec3 N,vec3 V,vec3 base,float roughness,float metallic,vec3 material,float ao,vec4 materialDfg) {
    float nv=pbrViewCosine(dot(N,V));
    vec3 f0=mix(vec3(.08*material.x),base,metallic);
    vec4 dfg=environmentDfg(nv,roughness);
    vec3 reflectance=environmentReflectance(f0,dfg.x,dfg.y);
    vec3 diffuse=vec3(0);
#ifndef OVR_DIFFUSE_IRRADIANCE // The probe field supplies occluded sky and scene bounce.
    if(metallic<1 && lighting.environmentLobes.x>0)
        diffuse=environmentPreparedDiffuseIrradiance(environmentDirection(N),material.y)
            *base*(1-metallic)*layerBaseWeight(.08*material.x,PBR_LAYER_NV(nv))*ao*lighting.environmentLobes.x;
#endif
    // The probes see the dome in their open directions whatever its specular multiplier: only its blocked part is scene.
    bool sky=any(greaterThan(lighting.environmentTint.rgb,vec3(0)));
    float open=probeOpen();
    vec3 specular=vec3(0),scene=vec3(0);
    if(any(greaterThan(reflectance,vec3(0)))) {
        if(lighting.environmentLobes.y>0)
            specular=environmentRadiance(N,V,roughness,dfg,environmentFresnelWeight(f0,dfg.x,dfg.y),environmentFresnelWeights(f0,dfg.x,dfg.y))
                *open*reflectance*environmentSpecularOcclusion(nv,ao,roughness)*lighting.environmentLobes.y;
        scene=probeReflection(open,sky)*reflectance*environmentSpecularOcclusion(nv,ao,roughness);
    }
    vec3 result=diffuse+specular;
    if(material.y>0) {
        float attenuation=1-material.y*pbrCoatFresnel(nv);
        vec3 transmission=environmentCoatTransmission(f0,material.y,materialDfg.x,materialDfg.y,materialDfg.z,materialDfg.w);
        specular*=transmission;
        scene*=transmission*attenuation;
        result=(diffuse+specular)*attenuation;
        vec4 coatDfg=environmentDfg(nv,material.z);
        float coatWeight=environmentFresnelWeight(vec3(.04),coatDfg.x,coatDfg.y);
        float coatScale=material.y*(.04*coatDfg.x+coatDfg.y)*environmentSpecularOcclusion(nv,ao,material.z);
        if(lighting.environmentLobes.y>0)
            result+=environmentRadiance(N,V,material.z,coatDfg,coatWeight,vec3(coatWeight))*open*coatScale
                *lighting.environmentLobes.y;
        scene+=probeReflection(open,sky)*coatScale;
    }
    return result*lighting.environmentTint.rgb+scene;
}
vec3 srgb(vec3 value) {
    return mix(12.92*value,1.055*pow(value,vec3(1/2.4))-.055,greaterThan(value,vec3(.0031308)));
}
vec3 toneMap(vec3 linear) {
    vec3 mapped=ovrToneCurve(linear);
    return lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):srgb(mapped);
}
// Vulkan's materialNormal: the authored front normal, bent by the instance
// normal map in its UV tangent frame (shading_frame.glsl).
vec3 materialNormal(vec3 interpolated,vec3 geometric,vec3 V,vec3 dx,vec3 dy,
                    vec2 uv,vec2 ux,vec2 uy,out float mipVariance) {
    float side=(gl_FrontFacing!=(opacityMap.z!=0))?1.0:-1.0;
    vec3 frontNormal=shadingFrontNormal(interpolated,geometric,V,side);
    vec3 N=frontNormal*side;
    mipVariance=0;
    if(textureIndices.w>=0) {
        mat3 frame;
        if(shadingTangentFrame(frontNormal,dx,dy,ux,uy,uint(int(emission.w)),side,frame)) {
            vec4 normalSample=ovrWrappedSampleGrad(textureIndices.w,uv,ux,uy);
            // Outside a black-wrapped normal map (zero) the surface keeps its own normal.
            if(normalSample!=vec4(0)) {
                vec3 mapN=normalSample.xyz*2-1;
                if(occlusionFactors.y>0) mipVariance=max(normalSample.w,0)*surface.w*surface.w;
                mapN.xy*=surface.w;
                N=shadingNormalize(frame*mapN,N);
            }
        }
    }
    return N;
}
// IES profiles of local lights (photometric_light.glsl): the light buffer's
// tail, read through a second binding of it (tools/webgpu_shader.py moves the
// alias to binding 208). Scenes without profiles skip the lookup.
#include "photometric_light.glsl"
#include "far_field_light.glsl"
// Screen-space specular occlusion (OVR_SCREEN_SPECULAR_OCCLUSION): a contact term for reflections. Four directions of
// the GGX lobe are traced through the camera depth (binding 2, the prepass depth when SSAO runs) in 6 jittered,
// quadratically spaced steps out to 4 world units; a hit within a thickness of the ray blocks (1 - t / 4)^2 of its
// quarter of the lobe: a glossy floor darkens toward the base of a table or pallet, as a path tracer's does, without
// mirroring distant racks (a single ray reaching across the hall drew them as sharp dark reflections). Sky occlusion
// at a distance stays with the probes and sky portals. Mode 2 shows the visibility, the hit and the roughness.
layout(constant_id=75) const int screenSpecularOcclusion=0; // 1 on, 2 shows the visibility
float screenSpecularBlocked=0.0;
float screenReflectionVisibility(vec3 P,vec3 N,vec3 V,float roughness) {
    // No trace past roughness .9: a lobe that broad is the probes' and sky portals' to occlude.
    if(screenSpecularOcclusion==0 || lighting.ssao.x<=0.0 || roughness>.9) return 1.0;
    ivec2 size=textureSize(cameraDepth,0);
    // The camera's clip-to-texel convention, from this fragment's own position.
    vec4 self=clusters.viewProjection*vec4(P,1);
    if(self.w<=0.0) return 1.0;
    vec2 selfNdc=self.xy/self.w;
    float flip=abs((.5-.5*selfNdc.y)*float(size.y)-gl_FragCoord.y)<abs((.5+.5*selfNdc.y)*float(size.y)-gl_FragCoord.y)?-1.0:1.0;
    // Quadratically spaced steps (dense near the surface) from a per-pixel offset (interleaved gradient noise), so
    // neighbouring pixels sample different distances instead of banding.
    const int rays=4,steps=6;
    const float reach=4.0;
    // Interleaved gradient noise, shifted along the frame serial so that frames step from new offsets.
    vec2 cell=gl_FragCoord.xy+5.588238*float(uint(lighting.displayControl.y)&63u);
    float jitter=fract(52.9829189*fract(dot(cell,vec2(.06711056,.00583715)))),t=0.0,blocked=0.0;
    // Four directions of the GGX lobe (alpha = roughness^2), stratified over its half-vector distribution (Walter et
    // al. 2007) and rotated per pixel and frame, each marched in 6 steps: a hit blocks (1 - t / 4)^2 of its quarter, so
    // the result follows the fraction of the lobe that blockers cover. The mirror ray alone counted a small blocker (a
    // robot's base, a cube on a table) as covering most of a rough lobe, drawing dark streaks a path tracer's glossy
    // reflection does not show; one random lobe direction per pixel instead left a table top grainy.
    vec3 mirror=reflect(-V,N);
    float alpha=roughness*roughness,nearest=1e30;
    vec3 T=normalize(abs(N.z)<.999?cross(N,vec3(0,0,1)):cross(N,vec3(1,0,0))),Bt=cross(N,T);
    float stratum=fract(52.9829189*fract(dot(cell+vec2(47,17),vec2(.06711056,.00583715))));
    float rotation=fract(52.9829189*fract(dot(cell.yx+vec2(13,71),vec2(.06711056,.00583715))));
    for(int k=0;k<rays;++k) {
        vec3 R=mirror;
        if(alpha>1e-3) {
            float u=(float(k)+stratum)/float(rays),phi=6.2831853*fract(rotation+.618034*float(k));
            float cos2=(1.0-u)/(1.0+(alpha*alpha-1.0)*u),c=sqrt(cos2),s=sqrt(max(1.0-cos2,0.0));
            vec3 sampled=reflect(-V,normalize((T*cos(phi)+Bt*sin(phi))*s+N*c));
            if(dot(sampled,N)>0.0) R=sampled;
        }
        for(int i=0;i<steps;++i) {
            float u=(float(i)+jitter)/float(steps);
            t=max(.02,reach*u*u);
            vec4 clip=clusters.viewProjection*vec4(P+R*t,1);
            if(clip.w<=0.0) break;
            vec3 ndc=clip.xyz/clip.w;
            if(any(greaterThan(abs(ndc.xy),vec2(1.0))) || ndc.z<=0.0) break;
            ivec2 texel=clamp(ivec2(vec2(.5+.5*ndc.x,.5+flip*.5*ndc.y)*vec2(size)),ivec2(0),size-1);
            // The camera depth is reverse-Z; the cluster projection is forward (z = A + B / w, solved from this
            // fragment and the ray point), so the depth surface's view distance is B / (z - A).
            float surfaceZ=1.0-texelFetch(cameraDepth,texel,0).r;
            if(surfaceZ<ndc.z) {
                float selfZ=self.z/self.w;
                float B=(ndc.z-selfZ)/(1.0/clip.w-1.0/self.w),A=ndc.z-B/clip.w;
                float surface=abs(surfaceZ-A)>1e-9?B/(surfaceZ-A):0.0;
                // A depth sample on the receiver's own plane (where the camera ray through the march point meets
                // it) is the receiver, not a blocker: lobe directions near grazing run just above it, where a texel's
                // depth snapped across a sloped plane would read as a hit.
                vec3 eyeToPoint=P+R*t-lighting.eye.xyz;
                float across=dot(eyeToPoint,N);
                float plane=abs(across)>1e-6?clip.w*dot(P-lighting.eye.xyz,N)/across:-1.0;
                bool receiver=plane>0.0 && abs(surface-plane)<.02*surface+.01;
                if(surface>0.0 && !receiver && clip.w-surface<max(.15,.25*t)) {
                    // A near blocker covers the lobe; a farther one only part of it (the lobe widens with distance).
                    float fade=1.0-t/reach;
                    blocked+=fade*fade/float(rays);
                    nearest=min(nearest,t);
                    break;
                }
            }
        }
    }
    if(nearest<1e30) screenHitDistance=nearest;
    screenSpecularBlocked=blocked;
    screenReflection=mirror;
    screenHitWeight=blocked;
    return 1.0-screenHitWeight;
}
bool photometricLights() { return photometricWords[clusters.counts.x*OVR_LIGHT_RECORD_WORDS]!=0u; }
vec3 photometric(vec3 contribution,uint index,bool enabled) {
    return enabled && max(max(contribution.x,contribution.y),contribution.z)>0
        ? contribution*photometricLightFactor(index,worldPosition) : contribution;
}
void clusterRange(out uint offset,out uint end,out bool overflow) {
    uint cell=clusterIndex(worldPosition,gl_FragCoord.xy,clusters),count=counts[cell];
    uint n=clusters.grid.x*clusters.grid.y*clusters.grid.z;
    offset=counts[n+cell]+counts[2*n+cell/256];
    uint capacity=n*clusters.grid.w;
    overflow=count>0 && (offset>=capacity || count>capacity-offset);
    end=overflow?clusters.counts.x-clusters.counts.y:count;
}

void main() {
    ivec4 ti=textureIndices;
    vec2 uv=texcoord;
    // Derivatives first, as the Vulkan minimal pass takes them: a cutout discard ends the invocation (OpKill), so
    // a quad's derivatives after it are undefined at cutout edges.
    vec3 positionDx=dFdxFine(derivativePosition),positionDy=dFdyFine(derivativePosition);
    vec2 uvDx=dFdxFine(uv),uvDy=dFdyFine(uv);
    // Cutout discards below coverage; opaque variants return 1 (no discard).
    float alpha=materialAlpha(uv,opacityParams,opacityMap.xy);
    vec3 albedo=vertexColor;
    if(ti.x>=0) albedo*=OVR_MATERIAL_SAMPLE(ti.x,uv).rgb;
    if(lighting.renderControl.x>1.5) {
        // Fast diffuse: tint-only dome plus key, fill and scene diffuse.
        vec3 geometric=safeNormalize(cross(positionDx,positionDy),vec3(0,0,1));
        vec3 N=lighting.renderControl.x>2.5 ? geometric : safeNormalize(worldNormal,geometric);
        if(dot(N,lighting.eye.xyz-worldPosition)<0) N=-N;
        // Diffuse (not FlatDiffuse) bends the shading normal by the instance
        // normal map with Lit's frame, as Vulkan does.
        if(lighting.renderControl.x<=2.5 && ti.w>=0) {
            float unusedVariance;
            vec3 V=safeNormalize(lighting.eye.xyz-worldPosition,N);
            N=materialNormal(worldNormal,geometric,V,positionDx,positionDy,uv,uvDx,uvDy,unusedVariance);
        }
        // Vulkan's minimalDiffuse: a dielectric diffuse base (F0 .04) under the
        // layer weight (layer_weight.h), one weight per pixel for every light and the dome.
        float nv=clamp(dot(N,safeNormalize(lighting.eye.xyz-worldPosition,N)),0.0,1.0);
        vec3 linear=albedo*diffuseDomeRadiance(N);
        linear+=albedo*(lighting.keyRadiance.rgb*max(dot(N,safeNormalize(lighting.keyDirection.xyz,N)),0.0)
                       +lighting.fillRadiance.rgb*max(dot(N,safeNormalize(lighting.fillDirection.xyz,N)),0.0))/PI;
        bool profiles=photometricLights();
        for(uint i=0;i<clusters.counts.y;++i)
            linear+=photometric(fastDiffuseSceneLight(lights[i],worldPosition,N,albedo),i,profiles);
        if(clusters.counts.x>clusters.counts.y) {
            uint offset,end; bool overflow;
            clusterRange(offset,end,overflow);
            for(uint i=0;i<end;++i) {
                uint index=overflow?i+clusters.counts.y:indices[offset+i];
                linear+=photometric(fastDiffuseSceneLight(lights[index],worldPosition,N,albedo),index,profiles);
            }
        }
        linear*=layerBaseWeight(.04,nv);
        color=vec4(toneMap(max(linear,vec3(0))*lighting.display.x),alpha);
        return;
    }
    if(surface.z<.5 || lighting.renderControl.x>.5) {
        if(lighting.renderControl.x>.5)
            albedo=lighting.display.z>0?pow(max(albedo,vec3(0)),vec3(lighting.display.z)):srgb(max(albedo,vec3(0)));
        color=vec4(albedo,alpha);
        return;
    }

    // Evaluate once before any divergent clustered-light loop.
    receiverDx=dFdx(derivativePosition); receiverDy=dFdy(derivativePosition);
    vec3 geometric=cross(receiverDx,receiverDy);
    vec3 N=safeNormalize(worldNormal,safeNormalize(geometric,vec3(0,0,1)));
    vec3 V=safeNormalize(lighting.eye.xyz-worldPosition,N);
    vec3 receiverNormal=safeNormalize(geometric,N);
    if(dot(receiverNormal,V)<0) receiverNormal=-receiverNormal;
    // Raster facing selects the authored side before normal mapping (materialNormal).
    layerViewCosine=pbrViewCosine(abs(dot(N,V)));
    float mipVariance;
    N=materialNormal(worldNormal,geometric,V,receiverDx,receiverDy,uv,uvDx,uvDy,mipVariance);
    vec3 base=max(albedo,vec3(0));
    float roughness=surface.x,metallic=surface.y;
    if(ti.y>=0) {
        vec4 s=OVR_MATERIAL_SAMPLE(ti.y,uv);
        roughness=s[int(textureParams.x)]*textureParams.z+textureParams.w;
    }
    if(ti.z>=0) {
        vec4 s=OVR_MATERIAL_SAMPLE(ti.z,uv);
        // Channel, plus 4 * thousandths of a constant blend's scale (adapter materials.cpp); surface.y the bias.
        int code=int(textureParams.y);
        metallic=s[code&3];
        if(code>=4) metallic=surface.y+metallic*float(code>>2)*.001;
    }
    roughness=clamp(roughness,.04,1.0);
    metallic=clamp(metallic,0.0,1.0);
    vec3 materialPbr=pbr.xyz;
    if(pbr.w>=0) materialPbr=OVR_MATERIAL_SAMPLE(int(pbr.w),uv).rgb;
    materialPbr=clamp(materialPbr,vec3(0,0,.04),vec3(12.5,1,1));
    // MDL materials (surface.z 2) without a coat, whose lobe (F0 .04) could share the base's F0; UsdPreviewSurface's
    // metallic workflow (surface.z 1).
    if(surface.z>1.5 && materialPbr.y<=0) {
        float level=min(materialPbr.x,1.0);
        shadingLayerF0=.08*materialPbr.x;
        shadingLayerF90=level;
        shadingF0=mix(vec3(shadingLayerF0),base,metallic);
        shadingF90=vec3(mix(level,1.0,metallic));
    } else if(surface.z>.5 && surface.z<1.5 && metallic>0) {
        shadingF0=mix(vec3(.08*materialPbr.x),base,metallic);
        shadingF90=mix(vec3(1),base,metallic);
    }
    vec3 normalDx=dFdx(N),normalDy=dFdy(N);
    float normalVariance=mipVariance+.5*(dot(normalDx,normalDx)+dot(normalDy,normalDy));
    roughness=pbrFilteredRoughness(roughness,normalVariance);
    screenSpecularVisibility=screenReflectionVisibility(worldPosition,N,V,roughness);
    materialPbr.z=pbrFilteredRoughness(materialPbr.z,normalVariance);
    vec4 materialDfg=lightingBrdf(pbrViewCosine(dot(N,V)),roughness);
    vec3 energy=pbrCompensation(mix(vec3(.08*materialPbr.x),base,metallic),materialDfg.x+materialDfg.y);
    vec3 linear=vec3(0);
    if(any(notEqual(lighting.fillRadiance.rgb,vec3(0)))) {
        vec3 fillL=safeNormalize(lighting.fillDirection.xyz,N);
        linear=lighting.display.w>.5
            ? pbrDiffuse(fillL,N,V,base,metallic,materialPbr)*lighting.fillRadiance.rgb
            : direct(fillL,lighting.fillRadiance.rgb,N,V,base,roughness,metallic,materialPbr,energy);
    }
    if(any(notEqual(lighting.keyRadiance.rgb,vec3(0)))) {
        vec3 keyL=safeNormalize(lighting.keyDirection.xyz,N);
        linear+=direct(keyL,lighting.keyRadiance.rgb,N,V,base,roughness,metallic,materialPbr,energy)
            *keyVisibility(receiverNormal,keyL);
    }
    AreaReceiver areaReceiver=prepareAreaReceiver(N,V,base,roughness,metallic,materialPbr,energy);
    for(uint i=0;i<clusters.counts.y;++i) {
        vec3 contribution=sceneLight(lights[i],worldPosition,N,V,base,roughness,metallic,materialPbr,energy,areaReceiver);
        if(evaluateLightShadows && max(max(contribution.x,contribution.y),contribution.z)>0)
            contribution*=lightVisibility(lights[i],receiverNormal,true);
        linear+=contribution;
    }
    if(clusters.counts.x>clusters.counts.y) {
        bool profiles=photometricLights();
        uint offset,end; bool overflow;
        clusterRange(offset,end,overflow);
        for(uint i=0;i<end;++i) {
            uint index=overflow?i+clusters.counts.y:indices[offset+i];
            vec3 contribution=photometric(
                sceneLight(lights[index],worldPosition,N,V,base,roughness,metallic,materialPbr,energy,areaReceiver),
                index,profiles);
            if(evaluateLightShadows && max(max(contribution.x,contribution.y),contribution.z)>0)
                contribution*=lightVisibility(lights[index],receiverNormal,false);
            linear+=contribution;
        }
    }
    // Far part of unshadowed local lights (far_field_light.glsl), as on Vulkan: diffuse from the cosine-convolved
    // SH, specular from its radiance around the reflection direction with the split-sum reflectance.
    {
        FarFieldSH far=farFieldCoefficients(worldPosition);
        if(far.valid) {
            float farNv=pbrViewCosine(dot(N,V));
            vec3 farF0=mix(vec3(.08*materialPbr.x),base,metallic);
            vec4 farDfg=environmentDfg(farNv,roughness);
            linear+=farFieldDiffuse(far,N)*base*(1-metallic)*layerBaseWeight(.08*materialPbr.x,PBR_LAYER_NV(farNv))
                   +farFieldRadiance(far,reflect(-V,N),roughness*roughness)
                    *environmentReflectance(farF0,farDfg.x,farDfg.y);
        }
    }

    vec3 F0=mix(vec3(.08*materialPbr.x),base,metallic);
    vec3 F=F0+(1.0-F0)*pow(clamp(1.0-pbrViewCosine(dot(N,V)),0.0,1.0),5.0);
    vec3 diffuse=(1.0-F)*(1.0-metallic);
    float hemisphere=clamp(N.z*.5+.5,0.0,1.0);
    float ao=occlusionFactors.x;
    if(extraTextures.x>=0) ao*=OVR_MATERIAL_SAMPLE(extraTextures.x,uv).r;
    if(lighting.ssao.x>0.0)
        ao*=mix(1.0,textureLod(screenOcclusion,gl_FragCoord.xy/vec2(textureSize(cameraDepth,0)),0).r,lighting.ssao.w);
#ifdef OVR_DIFFUSE_IRRADIANCE
    // The gather runs first: it also leaves the probes' view along the reflection's dominant direction (Frostbite's
    // roughness bend toward N) for imageBasedLight.
    if(lighting.renderControl.z>.5) {
        float nv=pbrViewCosine(dot(N,V));
        vec3 response=base*(1-metallic)*layerBaseWeight(.08*materialPbr.x,PBR_LAYER_NV(nv))*ao;
        if(materialPbr.y>0)
            response*=(1-materialPbr.y*.04)*(1-materialPbr.y*pbrCoatFresnel(nv));
        vec3 R=reflect(-V,N);
        diffuseReflectionDirection=normalize(mix(N,R,(1-roughness)*(sqrt(1-roughness)+roughness)));
        // Every surface reflects: the gather supplies the probes' view with or without a dome (probeReflection).
        linear+=diffuseIrradiance(worldPosition,N,receiverNormal)*response;
        // The mirror ray against the sky portals; a rough lobe keeps roughness^2 of the probes' estimate.
        // Only where the probes see enough sky for the reflection to matter (2%).
        if(lighting.environmentControl.w>.5 && lighting.environmentLobes.y>0 && diffuseReflection.a>.02 &&
           roughness<.95) {
            skyPortal=skyPortalOpen(worldPosition,R);
            skyPortalWeight=1.0-roughness*roughness;
        }
    }
#endif
    if(lighting.environmentControl.w>.5)
        linear+=imageBasedLight(N,V,base,roughness,metallic,materialPbr,ao,materialDfg);
    else
        linear+=(diffuse*base*mix(1.4,2.5,hemisphere)+F*.4)*lighting.fillRadiance.rgb*lighting.ambient.x*ao
            +sceneReflection(N,V,base,roughness,metallic,materialPbr,ao,materialDfg);
    vec3 emitted=max(emission.rgb,vec3(0));
    if(extraTextures.y>=0) emitted*=OVR_MATERIAL_SAMPLE(extraTextures.y,uv).rgb;
    linear+=emitted;
    linear*=lighting.display.x;
    vec3 displayColor=toneMap(linear);
    if(lighting.display.y>0) {
        float hazeDistance=length(lighting.eye.xyz-worldPosition)/lighting.display.y;
        float haze=clamp((hazeDistance-1.125)/5.0,0.0,1.0)*.55;
        displayColor=mix(displayColor,lighting.background.rgb,haze);
    }
    color=vec4(displayColor,alpha);
    if(screenSpecularOcclusion==2) color=vec4(screenSpecularVisibility,screenSpecularBlocked,roughness,1);
}
