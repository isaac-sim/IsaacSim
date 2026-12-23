#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#if defined(OVR_FIELD_RAY_QUERY) || defined(OVR_DIRECT_LIGHT_SAMPLING)
#extension GL_EXT_ray_query : require
#endif
#extension GL_EXT_nonuniform_qualifier : require
#extension GL_EXT_control_flow_attributes : require
#extension GL_GOOGLE_include_directive : require
layout(constant_id=73) const bool evaluateCommonMaterials=false;
// OVR_SUN_PENUMBRA=1: sun penumbra from the DistantLight angle. Off, the
// driver removes it; present, it cost Lit ~0.55 ms on lamp-hall (480 lights,
// no sun) through registers alone.
layout(constant_id=74) const bool evaluateSunPenumbra=false;
#define OVR_COMMON_MATERIAL_ENABLED evaluateCommonMaterials
#ifdef OVR_SURFACE_RESOLVE
#include "surface_reconstruct.glsl"
#ifdef OVR_AREA_SHADOW_CACHE
#define OVR_AREA_VISIBILITY_CONSUMER
#include "area_visibility_cache.glsl"
#endif
#if defined(OVR_SURFACE_MATERIAL_READ) || defined(OVR_SURFACE_MATERIAL_CAPTURE)
#include "surface_material.glsl"
#ifdef OVR_SURFACE_TEMPORAL
#include "surface_history.glsl"
#endif
#endif
#else
#include "mesh_inputs.glsl"
#endif
#ifdef OVR_SURFACE_COMPUTE
layout(constant_id=17) const bool coarseShading=false;
vec4 color,computeFragmentCoordinate;
#define OVR_PIXEL_COORD computeFragmentCoordinate
#define OVR_MATERIAL_EXIT return
#else
#ifdef OVR_DENSE_CAPTURE
vec4 color; // Only the receiver buffer is written in this pass.
#else
layout(location=0) out vec4 color;
#endif
#define OVR_PIXEL_COORD gl_FragCoord
#define OVR_MATERIAL_EXIT discard
#endif
#ifdef OVR_REFLECTION_GUIDES
#define OVR_REFLECTION_BINDING 20
#include "reflection_buffer.glsl"
vec3 reflectionBaseWeight=vec3(0),reflectionCoatWeight=vec3(0);
vec3 reflectionBaseFallback=vec3(0),reflectionCoatFallback=vec3(0);
#endif
#ifdef OVR_HDR_SCENE_COLOR
#ifdef OVR_SURFACE_COMPUTE
vec4 linearSceneColor;
#else
layout(location=1) out vec4 linearSceneColor;
#endif
void captureLinearColor(vec3 radiance,float alpha) {
    // Keep the auxiliary half-float source finite even for extreme authored
    // emission. This does not clamp or change the existing display path.
    linearSceneColor=vec4(clamp(radiance,vec3(0),vec3(65504)),alpha);
}
#endif
#ifdef OVR_DIRECT_LIGHT_CAPTURE
layout(location=1) out vec4 directSpecularOutput;
#endif
#ifdef OVR_SURFACE_VISIBILITY_CAPTURE
layout(location=1) out vec4 visibilitySpecularOutput;
layout(location=2) out vec4 visibilityCoatOutput;
layout(location=3) out vec4 visibilityGuideOutput;
#endif
layout(constant_id=5) const bool environmentVisibility=false;
layout(constant_id=6) const bool environmentImportance=false;
// Profile-only visibility ablation. Material/environment radiance evaluation
// stays enabled; bits select diffuse, base-specular and clearcoat visibility.
layout(constant_id=8) const uint profileEnvironmentLobes=7u;
#extension GL_GOOGLE_include_directive : require
#define OVR_DEFER_OPACITY_DISCARD
#include "opacity.glsl"
// The base lobe's grazing reflectance for MDL materials (raster programs). The distilled OmniPBR family layers a
// metal, df::tint(base, ggx), over df::custom_curve_layer(0.08, 1.0, weight: specular) on the diffuse: the metal
// reflects its tint at every angle and the dielectric curve's grazing value is its weight, so f90 = mix(specular,
// base, metallic), not the default rule's 1 (which overstated a warehouse floor's grazing reflections by a third and
// made a partly metallic one brighter than a dielectric). Applied only to the base lobe, recognised by its F0.
#include "material_fresnel.glsl"
#include "lighting.glsl"
#ifdef OVR_DIFFUSE_IRRADIANCE
#ifndef OVR_DIFFUSE_RECEIVER_CACHE
// The per-pixel gather also leaves the probes' view along the reflection (diffuseReflection) for imageBasedLight.
#define OVR_DIFFUSE_REFLECTION 1
#endif
#include "diffuse_irradiance.glsl"
#endif
#ifdef OVR_DIFFUSE_RECEIVER_CACHE
#include "diffuse_receiver_cache.glsl"
#ifdef OVR_DIFFUSE_RECEIVER_SCREEN
#include "diffuse_receiver_resolve.glsl"
#endif
#ifndef OVR_SURFACE_RESOLVE
layout(location=16) flat in uint receiverInstance;
layout(push_constant) uniform ReceiverCamera {layout(offset=64) uint firstIndex;} receiverCamera;
#endif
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
    // Shadow pass uses a positive-height viewport, so +Y maps to +V.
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
// GGX/Schlick direct BRDF and ACES fit ported from ovrtx-gl shaders_gles.h.
const float PI=3.141592653589793;
vec3 safeNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20 ? value*inversesqrt(magnitude) : fallback;
}
#include "../../../shaders/pbr.h"
#define OVR_CLUSTER_SHADING
#include "../../../shaders/cluster.h"
#define OVR_LIGHTING_DATA_WRITABLE 1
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
float areaSpecularRatio(LightRecord,float);
#define AREA_SPECULAR_VISIBILITY (screenLightVisibility(light.positionRange.xyz,light.directionOuter.xyz)*\
    areaSpecularRatio(light,receiver.roughness))
// Ratio-estimated rectangle specular (area_light.h areaRatioSpecular): OVR_AREA_SPECULAR_SAMPLES directions per light.
layout(constant_id=76) const uint areaRatioSamples=0u;
#define AREA_RATIO_SAMPLES areaRatioSamples
// The frame serial (displayControl.y) gives each frame new directions: jittered or accumulated frames average
// independent estimates instead of repeating one per-pixel pattern fixed to the screen.
#define AREA_RATIO_SEED (uint(OVR_PIXEL_COORD.x)*1973u+uint(OVR_PIXEL_COORD.y)*9277u+\
                         uint(lighting.displayControl.y)*2654435761u)
#include "../../../shaders/area_light.h"
#include "../../../shaders/diffuse_light.h"
layout(set=0,binding=8,std430) readonly buffer LightData { LightRecord lights[]; };
layout(set=0,binding=9,std430) readonly buffer Counts { uint counts[]; };
layout(set=0,binding=10,std430) readonly buffer Indices { uint indices[]; };
layout(set=0,binding=11,std140) uniform Parameters { ClusterParams clusters; };
#include "cluster_list.glsl"
#if defined(OVR_DENSE_CAPTURE) || defined(OVR_DENSE_READ)
#include "dense/layout.glsl"
#endif
#include "screen_specular_occlusion.glsl"
#include "../../../shaders/light_shadow.h"
layout(set=0,binding=13,std140) uniform ShadowParameters { mat4 lightShadowMatrices[256]; };
layout(set=0,binding=14) uniform sampler2DShadow lightShadowAtlas;
#define OVR_AREA_EXPLICIT_LOD
#include "../../../shaders/area_shadow.h"
#ifdef OVR_FILTERABLE_AREA_SHADOWS
#include "filterable_area_shadow.glsl"
#endif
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
    // The nine bilinear PCF taps share a 4x4 texel footprint. Correct the
    // reference depth at each actual texel center, removing the conservative
    // slope bias needed when four comparisons share one reference depth.
    for(int y=0;y<4;++y)for(int x=0;x<4;++x) {
        ivec2 pixel=clamp(start+ivec2(x,y),ivec2(0),ivec2(int(resolution)-1));
        vec2 center=(vec2(pixel)+.5)/resolution;
        float depth=clamp(ndc.z+dot(gradient,(center-uv)*2)-bias*direction,0,1)*direction;
        float blocker=texelFetch(lightShadowRawAtlas,tile+pixel,0).r*direction;
        sum+=wx[x]*wy[y]*(depth<=blocker?1:0);
    }
    return sum/9;
}
layout(constant_id=3) const bool cachedAreaVisibility=false;
#include "area_specular_ratio.glsl"
#ifdef OVR_VISIBILITY_MSAA
layout(set=0,binding=16) uniform sampler2DMS cachedPosition;
layout(set=0,binding=17) uniform sampler2DMS cachedNormal;
uint cachedSample=0u;
#ifdef OVR_SURFACE_MSAA
uint firstPreparedReceiverSample(uint sampleIndex) {
    if(sampleIndex==0u)return 0u;
    ivec2 pixel=ivec2(gl_FragCoord.xy);
    vec4 position=texelFetch(cachedPosition,pixel,int(sampleIndex));
    vec3 normal=texelFetch(cachedNormal,pixel,int(sampleIndex)).xyz;
    // visibility.comp deduplicates receiver values across primitive identities,
    // too. Adjacent coplanar triangles can therefore share one evaluated slot.
    // Match its exact equality, including position.w and excluding normal.w.
    for(uint earlier=0u;earlier<sampleIndex;++earlier)
        if(all(equal(position,texelFetch(cachedPosition,pixel,int(earlier)))) &&
           all(equal(normal,texelFetch(cachedNormal,pixel,int(earlier)).xyz)))
            return earlier;
    return sampleIndex;
}
#else
uint findReceiverSample(vec3 N,float nearDepth,out bool hidden) {
    hidden=true;
    uint best=0u;
    float score=3.402823466e38;
    float normalScale=max(dot(worldPosition,worldPosition),1.0)*1e-8;
    for(uint sampleIndex=0u;sampleIndex<4u;++sampleIndex) {
        vec4 position=texelFetch(cachedPosition,ivec2(gl_FragCoord.xy),int(sampleIndex));
        if(position.w<=0){hidden=false;continue;}
        vec4 normalDepth=texelFetch(cachedNormal,ivec2(gl_FragCoord.xy),int(sampleIndex));
        hidden=hidden && nearDepth<normalDepth.w;
        vec3 normal=normalDepth.xyz;
        vec3 delta=position.xyz-worldPosition;
        float distance=dot(delta,delta)+normalScale*max(1-dot(normal,N),0.0);
        // Keep the first equal-score sample: visibility.comp evaluates only
        // the first occurrence of identical receiver position/normal data.
        if(distance<score) {score=distance;best=sampleIndex;}
    }
    return best;
}
#endif
#endif
// prepareLights partitions directional lights before clustered local lights.
// Sun penumbra from the DistantLight angle (tan(angle/2) in params.y). A 5x5
// blocker search over the widest possible penumbra estimates the blocker
// depth; when the penumbra it implies exceeds two texels, a receiver-plane
// corrected 5x5 filter of that width replaces the ordinary PCF. Narrower
// penumbrae (the 0.53 degree sun at contact) keep the ordinary result.
float sunShadowVisibility(uint view,vec3 ndc,vec3 receiverNormal,float resolution,float tanHalf) {
    float base=lightShadowPcf(view,ndc,receiverNormal,resolution,vec3(0),false);
    if(!evaluateSunPenumbra || !(tanHalf>1e-5) || any(greaterThan(abs(ndc.xy),vec2(1))) || ndc.z<0 || ndc.z>1)return base;
    mat4 m=lightShadowMatrices[view];
    float radius=1.0/max(length(vec3(m[0][0],m[1][0],m[2][0])),1e-20);
    float span=1.0/max(length(vec3(m[0][2],m[1][2],m[2][2])),1e-20);
    float texel=2.0*radius/resolution;
    uint grid=uint(float(OVR_SHADOW_ATLAS_SIDE)/resolution);
    ivec2 tile=ivec2(view%grid,view/grid)*int(resolution);
    vec2 uv=ndc.xy*.5+.5;
    vec2 position=uv*resolution;
    vec2 gradient=lightShadowGradient(m,ndc,receiverNormal,vec3(0),false);
    float bias=lightShadowDepthBias(m,worldPosition,ndc,vec3(0),gradient,resolution,false);
    float search=clamp(tanHalf*ndc.z*span/texel,1.0,24.0);
    float blockers=0,count=0;
    // Rolled loops: unrolled, the two 5x5 kernels enlarged the whole light
    // loop's code and registers and cost scenes without a sun ~0.7 ms.
    [[dont_unroll]] for(int i=0;i<25;++i) {
        int x=i%5-2,y=i/5-2;
        vec2 offset=vec2(x,y)*(search*.5);
        ivec2 pixel=clamp(ivec2(position+offset),ivec2(0),ivec2(int(resolution)-1));
        float receiver=ndc.z+dot(gradient,offset/resolution*2)-bias;
        float blocker=texelFetch(lightShadowRawAtlas,tile+pixel,0).r;
        if(blocker<receiver){blockers+=blocker;++count;}
    }
    if(count<1)return base;
    float penumbra=2.0*tanHalf*(ndc.z-blockers/count)*span/texel;
    if(penumbra<2.0)return base;
    float width=min(penumbra,48.0);
    float lit=0;
    [[dont_unroll]] for(int i=0;i<25;++i) {
        int x=i%5-2,y=i/5-2;
        vec2 offset=(vec2(x,y)+.5*vec2(fract(.618*float(y+2)),fract(.382*float(x+2))))*(width*.2);
        ivec2 pixel=clamp(ivec2(position+offset),ivec2(0),ivec2(int(resolution)-1));
        float receiver=ndc.z+dot(gradient,offset/resolution*2)-bias;
        lit+=texelFetch(lightShadowRawAtlas,tile+pixel,0).r>=receiver?1.0:0.0;
    }
    return lit/25.0;
}
float lightVisibility(LightRecord light,vec3 receiverNormal,bool directional) {
    if(!evaluateLightShadows || light.axisU.w<=0) return 1;
    uint first=uint(light.axisU.w)-1, count=uint(light.axisV.w)&OVR_SHADOW_VIEW_MASK;
    float resolution=float(uint(light.axisV.w)>>OVR_SHADOW_VIEW_BITS);
    if(!directional && evaluateAreaLights && light.intensityType.w>2.5) {
        if(cachedAreaVisibility) {
            uint slot=uint(light.directionOuter.w)-1u;
            uint pixel=uint(OVR_PIXEL_COORD.y)*clusters.counts.z+uint(OVR_PIXEL_COORD.x);
#ifdef OVR_VISIBILITY_MSAA
            slot=slot*2u+(cachedSample>>1u);
#endif
            uint index=OVR_LIGHTING_TABLE_FLOATS+slot*clusters.counts.z*clusters.counts.w+pixel;
            float value=lightingData[index>>2u][index&3u];
#ifdef OVR_VISIBILITY_MSAA
            return unpackHalf2x16(floatBitsToUint(value))[cachedSample&1u];
#else
            return value;
#endif
        }
#ifdef OVR_FILTERABLE_AREA_SHADOWS
        return filterableAreaVisibility(light,worldPosition,receiverNormal,resolution);
#else
        return areaShadowVisibility(light,worldPosition,receiverNormal,resolution);
#endif
    }
    float traced=tracedSphereVisibility(light);
    if(traced>=0)return traced;
    float depth=dot(clusters.depthRow,vec4(worldPosition,1));
    uint cascade=directional?lightShadowCascade(light,depth):0u;
    uint view=first+(directional?cascade:count==6u?lightShadowFace(light,worldPosition):0u);
    vec3 depthParameters=directional?vec3(0):light.axisU.xyz;
    vec3 ndc=lightShadowCoord(lightShadowMatrices[view],worldPosition,receiverNormal,resolution,depthParameters,!directional);
    float visibility=directional?sunShadowVisibility(view,ndc,receiverNormal,resolution,light.params.y)
                                :lightShadowPcf(view,ndc,receiverNormal,resolution,depthParameters,!directional);
    float blend=directional?lightShadowBlend(light,depth,cascade):0;
    if(blend>0) {
        vec3 next=lightShadowCoord(lightShadowMatrices[view+1],worldPosition,receiverNormal,resolution,depthParameters,!directional);
        // The cascade blend band keeps ordinary PCF: one penumbra call site.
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
#include "environment_field.glsl"
#ifdef OVR_DIRECT_LIGHT_SAMPLING
#include "direct_light_sampling.glsl"
#elif defined(OVR_DIRECT_LIGHT_RASTER_SAMPLING)
#include "direct_light_raster.glsl"
#endif
#if defined(OVR_DIRECT_LIGHT_CAPTURE) || defined(OVR_DIRECT_LIGHT_READ)
#include "direct_light_signals.glsl"
#endif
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
#include "environment_visibility.glsl"
#ifdef OVR_ENVIRONMENT_RESULT_REUSE
#include "surface_result_reuse.glsl"
#endif
#if defined(OVR_SURFACE_VISIBILITY_RECONSTRUCT) || defined(OVR_SURFACE_VISIBILITY_CLASSIFY)
#include "surface_visibility.glsl"
#endif
#if defined(OVR_SURFACE_VISIBILITY_CLASSIFY) || defined(OVR_SURFACE_VISIBILITY_QUEUED_RESOLVE)
#include "surface_visibility_work.glsl"
#endif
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
#include "probe_reflection.glsl"
#ifdef OVR_DIFFUSE_REFLECTION
// Over the part of the lobe geometry blocks (with a dome), else over the whole lobe.
vec3 probeReflection(vec3 blocked,bool sky) {
    return sky?probeSceneRadiance()*blocked:diffuseReflection.rgb;
}
#endif
vec3 imageBasedLight(vec3 N,vec3 V,vec3 geometric,vec3 base,float roughness,float metallic,vec3 material,float ao,vec4 materialDfg) {
    float nv=pbrViewCosine(dot(N,V));
    vec3 f0=mix(vec3(.08*material.x),base,metallic);
    vec4 dfg=environmentDfg(nv,roughness);
    vec3 reflectance=environmentReflectance(f0,dfg.x,dfg.y);
    bvec3 needed=environmentVisibilityNeeded(metallic,reflectance,material);
#ifdef OVR_DIFFUSE_IRRADIANCE
    needed.x=false; // The retained field supplies occluded sky and scene bounce.
#endif
#ifdef OVR_REFLECTION_GUIDES
    reflectionBaseWeight=reflectance*environmentSpecularOcclusion(nv,ao,roughness)*lighting.environmentLobes.y;
    reflectionCoatWeight=vec3(0);
    if(material.y>0) {
        reflectionBaseWeight*=environmentCoatTransmission(f0,material.y,materialDfg.x,materialDfg.y,materialDfg.z,materialDfg.w)*(1-material.y*pbrCoatFresnel(nv));
        vec4 coatDfg=environmentDfg(nv,material.z);
        reflectionCoatWeight=vec3(material.y*(.04*coatDfg.x+coatDfg.y)*environmentSpecularOcclusion(nv,ao,material.z)*lighting.environmentLobes.y);
    }
#endif
#ifdef OVR_ENVIRONMENT_PROBE_RADIANCE
    EnvironmentProbeRadiance prepared=environmentProbeRadiance(N,V,geometric,roughness,material,needed);
#ifdef OVR_DIFFUSE_IRRADIANCE
    vec3 diffuse=vec3(0);
#else
    vec3 diffuse=prepared.diffuse*base*(1-metallic)*layerBaseWeight(.08*material.x,PBR_LAYER_NV(nv))*ao*lighting.environmentLobes.x;
#endif
    vec3 specular=prepared.specular*reflectance*environmentSpecularOcclusion(nv,ao,roughness)*lighting.environmentLobes.y;
    if(material.y>0) {
        specular*=environmentCoatTransmission(f0,material.y,materialDfg.x,materialDfg.y,materialDfg.z,materialDfg.w);
        vec4 coatDfg=environmentDfg(nv,material.z);
        vec3 coat=prepared.coat*material.y*(.04*coatDfg.x+coatDfg.y)
            *environmentSpecularOcclusion(nv,ao,material.z)*lighting.environmentLobes.y;
#ifdef OVR_REFLECTION_GUIDES
        reflectionBaseFallback=specular*(1-material.y*pbrCoatFresnel(nv))*lighting.environmentTint.rgb;
        reflectionCoatFallback=coat*lighting.environmentTint.rgb;
#endif
        return ((diffuse+specular)*(1-material.y*pbrCoatFresnel(nv))+coat)*lighting.environmentTint.rgb;
    }
#ifdef OVR_REFLECTION_GUIDES
    reflectionBaseFallback=specular*lighting.environmentTint.rgb;
#endif
    return (diffuse+specular)*lighting.environmentTint.rgb;
#else
#ifdef OVR_SURFACE_VISIBILITY_QUEUED_RESOLVE
    uint pixel=uint(gl_FragCoord.y)*uint(textureSize(surfaceIds,0).x)+uint(gl_FragCoord.x);
    ResolvedVisibility stored=loadResolvedVisibility(pixel);
    EnvironmentVisibilitySignals visibility=EnvironmentVisibilitySignals(stored.diffuse.rgb,stored.specular.rgb,stored.coat.rgb);
#else
    bvec3 reused=bvec3(false);
    EnvironmentVisibilitySignals cached;
#ifdef OVR_SURFACE_VISIBILITY_RECONSTRUCT
    reused=reconstructEnvironmentVisibility(N,roughness,metallic,material,cached);
    reportEnvironmentReuse(needed,reused);
#endif
    EnvironmentVisibilitySignals visibility=evaluateEnvironmentVisibility(N,V,geometric,roughness,f0,material,
        bvec3(needed.x && !reused.x,needed.y && !reused.y,needed.z && !reused.z));
#ifdef OVR_SURFACE_VISIBILITY_RECONSTRUCT
    if(reused.x) visibility.diffuse=cached.diffuse;
    if(reused.y) visibility.specular=cached.specular;
    if(reused.z) visibility.coat=cached.coat;
#endif
#endif
    vec3 diffuse=vec3(0);
#ifndef OVR_DIFFUSE_IRRADIANCE
    if(metallic<1 && lighting.environmentLobes.x>0)
        diffuse=environmentPreparedDiffuseIrradiance(environmentDirection(N),material.y)*visibility.diffuse
        *base*(1-metallic)*layerBaseWeight(.08*material.x,PBR_LAYER_NV(nv))*ao*lighting.environmentLobes.x;
#endif
    vec3 specular=vec3(0);
    if(lighting.environmentLobes.y>0 && any(greaterThan(reflectance,vec3(0))))
        specular=environmentRadiance(N,V,roughness,dfg,environmentFresnelWeight(f0,dfg.x,dfg.y),environmentFresnelWeights(f0,dfg.x,dfg.y))*reflectance
            *environmentSpecularOcclusion(nv,ao,roughness)*lighting.environmentLobes.y;
    bool specularVisibility=environmentVisibility && (profileEnvironmentLobes&2u)!=0u;
    if(specularVisibility && lighting.environmentLobes.y>0 && any(greaterThan(reflectance,vec3(0))))
        specular*=visibility.specular;
    specular*=screenSpecularVisibility;
    // DDGI's glossy fallback (probeReflection): the probes' view of the scene where geometry blocks the sky.
    vec3 probeSpecular=vec3(0);
#ifdef OVR_DIFFUSE_REFLECTION
    if(any(greaterThan(reflectance,vec3(0)))) {
        // The probes see the dome in their open directions whatever its specular multiplier: only its blocked part is scene.
        bool sky=any(greaterThan(lighting.environmentTint.rgb,vec3(0)));
        vec3 blocked=specularVisibility && lighting.environmentLobes.y>0 && sky?min(clamp(1-visibility.specular,0,1),vec3(1-diffuseReflection.a))
                                                                           :vec3(1-diffuseReflection.a);
        // What the screen trace finds blocked nearby is surroundings too.
        blocked=1-(1-blocked)*screenSpecularVisibility;
        if(!specularVisibility)specular*=diffuseReflection.a;
        probeSpecular=probeReflection(blocked,sky)*reflectance*environmentSpecularOcclusion(nv,ao,roughness);
    }
#endif
    vec3 result=diffuse+specular;
    if(material.y>0) {
        float attenuation=1-material.y*pbrCoatFresnel(nv);
        vec3 transmission=environmentCoatTransmission(f0,material.y,materialDfg.x,materialDfg.y,materialDfg.z,materialDfg.w);
        specular*=transmission;
        probeSpecular*=transmission*attenuation;
        result=(diffuse+specular)*attenuation;
        if(lighting.environmentLobes.y>0) {
            vec4 coatDfg=environmentDfg(nv,material.z);
            float coatWeight=environmentFresnelWeight(vec3(.04),coatDfg.x,coatDfg.y);
            vec3 coatRadiance=environmentRadiance(N,V,material.z,coatDfg,coatWeight,vec3(coatWeight));
            if(environmentVisibility && (profileEnvironmentLobes&4u)!=0u)
                coatRadiance*=visibility.coat;
#ifdef OVR_REFLECTION_GUIDES
            reflectionCoatFallback=coatRadiance*material.y*(.04*coatDfg.x+coatDfg.y)*environmentSpecularOcclusion(nv,ao,material.z)*lighting.environmentLobes.y*lighting.environmentTint.rgb;
#endif
            result+=coatRadiance*material.y*(.04*coatDfg.x+coatDfg.y)
                *environmentSpecularOcclusion(nv,ao,material.z)*lighting.environmentLobes.y;
        }
    }
#ifdef OVR_REFLECTION_GUIDES
    reflectionBaseFallback=specular*(1-material.y*pbrCoatFresnel(nv))*lighting.environmentTint.rgb+probeSpecular;
#endif
    return result*lighting.environmentTint.rgb+probeSpecular;
#endif
}
#include "minimal_diffuse.glsl"
#include "shading_frame.glsl"
float materialRasterSide() {
#ifdef OVR_SURFACE_RESOLVE
    return surfaceIsFrontFacing(surfaceIdentity)?1:-1;
#else
    return (gl_FrontFacing!=(rasterReflection!=0))?1:-1;
#endif
}
#ifdef OVR_RASTER_MATERIAL_DISPATCH
#if defined(OVR_SURFACE_COMPUTE) || defined(OVR_SURFACE_MATERIAL_READ)
#error Compact raster material dispatch requires forward or direct fragment surface shading
#endif
#endif
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
// The compact graph supplies a tangent-space normal. Use derivatives from the
// winning triangle, never from unrelated neighboring visibility IDs.
vec3 rasterProgramNormal(vec3 tangentNormal,vec3 interpolated,vec3 geometric,
                         vec3 V,vec3 dx,vec3 dy,vec2 ux,vec2 uy) {
    float side=materialRasterSide();
    vec3 frontNormal=shadingFrontNormal(interpolated,geometric,V,side);
    return shadingMappedNormal(tangentNormal,frontNormal,dx,dy,ux,uy,side);
}
#endif
vec3 materialNormal(vec3 interpolated,vec3 geometric,vec3 V,vec3 dx,vec3 dy,
                    vec2 uv,vec2 ux,vec2 uy,out float mipVariance) {
    float side=materialRasterSide();
    vec3 frontNormal=shadingFrontNormal(interpolated,geometric,V,side);
    vec3 N=frontNormal*side;
    mipVariance=0;
    if(textureIndices.w>=0) {
        mat3 frame;
        if(shadingTangentFrame(frontNormal,dx,dy,ux,uy,uint(int(emission.w)),side,frame)) {
            vec4 normalSample=ovrSampleGrad(textureIndices.w,uv,ux,uy,vec4(.5,.5,1,0));
            vec3 mapN=normalSample.xyz*2-1;
            if(normalMipVariance>0)mipVariance=max(normalSample.w,0)*surface.w*surface.w;
            mapN.xy*=surface.w;
            N=shadingNormalize(frame*mapN,N);
        }
    }
    return N;
}
#ifdef OVR_SURFACE_COMPUTE
void shadeSurface(ivec2 pixel) {
    computeFragmentCoordinate=vec4(vec2(pixel)+.5,0,1);
    reconstructSurfaceAt(computeFragmentCoordinate.xy);
    // One coarse result covers a 2x2 pixel footprint. Preserve the geometric
    // receiver gradients, but filter material textures at that shading rate.
    if(coarseShading) {
        materialUvDx*=2;
        materialUvDy*=2;
    }
#else
void main() {
#if defined(OVR_SURFACE_RESOLVE) && !defined(OVR_SURFACE_MSAA) && !defined(OVR_SURFACE_COMPUTE) && !defined(OVR_SURFACE_VISIBILITY_CAPTURE)
    // A camera-visible dome (environmentDiffuseRadiance.w) fills pixels with
    // no surface: the environment source along the view ray, in the display
    // transform surfaces use. The fullscreen resolve otherwise discards them.
    if(lighting.environmentDiffuseRadiance.w>.5 && lighting.environmentDiffuseRadiance.w<1.5 &&
       lighting.environmentControl.w>.5 &&
       texelFetch(surfaceIds,ivec2(gl_FragCoord.xy),0).x==0xffffffffu) {
        vec2 uv=gl_FragCoord.xy/vec2(textureSize(surfaceIds,0));
        // Two depths on the pixel's ray: their difference is the direction,
        // whether the matrix is world or eye-relative (AO). Reversed depth.
        vec4 a=lighting.inverseViewProjection*vec4(uv.x*2-1,1-uv.y*2,.5,1);
        vec4 b=lighting.inverseViewProjection*vec4(uv.x*2-1,1-uv.y*2,.25,1);
        vec3 d=normalize(b.xyz/b.w-a.xyz/a.w);
        vec3 e=environmentDirection(d);
        int index=int(lighting.environmentControl.x);
        vec2 extent=vec2(textureSize(textures[nonuniformEXT(index)],0));
        vec2 st=vec2(atan(e.z,e.x)/(2*PI)+.5,acos(clamp(e.y,-1,1))/PI);
        st.y=clamp(st.y,.5/extent.y,1-.5/extent.y);
        vec3 radiance=max(textureLod(textures[nonuniformEXT(index)],st,0).rgb,vec3(0))*lighting.environmentTint.rgb;
#ifdef OVR_HDR_SCENE_COLOR
        captureLinearColor(radiance,1);
#endif
        vec3 mapped=ovrToneCurve(radiance*lighting.display.x);
        color=vec4(lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):srgb(mapped),1);
        return;
    }
#endif
#ifdef OVR_SURFACE_RESOLVE
    reconstructSurface();
#ifdef OVR_SURFACE_TEMPORAL
    configureHistorySampling(ivec2(gl_FragCoord.xy)*int(surfaceCamera.lightingStride));
#endif
#endif
#endif
#ifdef OVR_REFLECTION_GUIDES
    uint reflectionPixel=uint(OVR_PIXEL_COORD.y)*uint(textureSize(surfaceIds,0).x)+uint(OVR_PIXEL_COORD.x);
    reflectionClearEligibility(reflectionPixel);
#endif
#if defined(OVR_VISIBILITY_MSAA) && !defined(OVR_SURFACE_MSAA)
    // Evaluate the bound before an opacity discard can diverge the quad.
    float nearDepth=gl_FragCoord.z+.5*fwidth(gl_FragCoord.z)+1e-5;
#endif
#ifdef OVR_SURFACE_MATERIAL_READ
    ivec2 preparedPixel=ivec2(gl_FragCoord.xy);
#ifdef OVR_SURFACE_VISIBILITY_CAPTURE
    preparedPixel*=int(surfaceCamera.lightingStride);
#endif
    SurfaceMaterial prepared=preparedMaterials[uint(preparedPixel.y)*uint(textureSize(surfaceIds,0).x)+uint(preparedPixel.x)];
    float alpha=prepared.baseAlpha.w;
    if(prepared.normalRoughness.w<0) {
#ifdef OVR_SURFACE_VISIBILITY_CAPTURE
        discard;
#endif
#ifdef OVR_HDR_SCENE_COLOR
        captureLinearColor(prepared.baseAlpha.rgb,alpha);
#endif
        color=prepared.baseAlpha;return;
    }
    receiverDx=surfaceDx[surfaceLane>>1u]; receiverDy=surfaceDy[surfaceLane&1u];
    vec3 geometric=cross(receiverDx,receiverDy);
    vec3 rawNormal=safeNormalize(worldNormal,safeNormalize(geometric,vec3(0,0,1)));
    vec3 V=safeNormalize(lighting.eye.xyz-worldPosition,rawNormal);
    vec3 receiverNormal=safeNormalize(geometric,rawNormal);
    if(dot(receiverNormal,V)<0) receiverNormal=-receiverNormal;
    layerViewCosine=pbrViewCosine(abs(dot(rawNormal,V)));
    vec3 N=prepared.normalRoughness.xyz,base=prepared.baseAlpha.xyz;
    float roughness=prepared.normalRoughness.w,metallic=prepared.pbrMetallic.w;
    vec3 materialPbr=prepared.pbrMetallic.xyz,emitted=prepared.emissionAo.xyz;
    float ao=prepared.emissionAo.w;
#else
    float alpha = materialAlpha(texcoord, opacityParams, opacityMap);
#if defined(OVR_COMMON_MATERIAL_BINDINGS) && defined(OVR_COMMON_FORWARD_BLEND)
    OvrCommonMaterial commonMaterial=ovrCommonMaterialAt(ovrMaterialInstance());
    vec3 commonEmission=vec3(0),materialColor;
    if(commonMaterial.kind!=OVR_MATERIAL_INSTANCE_FALLBACK)
        materialColor=ovrCommonSurfaceColors(ovrFragmentCoordinates(texcoord),commonMaterial,
            surface.z>=.5 && lighting.renderControl.x<=.5,commonEmission);
    else
        materialColor=textureIndices.x>=0 ? OVR_MATERIAL_SAMPLE(textureIndices.x,texcoord).rgb
                                         : vec3(1);
    vec3 albedo=vertexColor*materialColor;
#else
    vec3 albedo = vertexColor * materialBaseColor(texcoord,textureIndices.x);
#endif
    if(lighting.renderControl.x>1.5) {
#ifdef OVR_SURFACE_RESOLVE
        vec3 dx=surfaceDx[surfaceLane>>1u],dy=surfaceDy[surfaceLane&1u];
#else
        vec3 dx=dFdxFine(derivativePosition),dy=dFdyFine(derivativePosition);
#endif
        vec3 geometric=safeNormalize(cross(dx,dy),vec3(0,0,1));
        vec3 N=lighting.renderControl.x>2.5
            ? geometric : safeNormalize(worldNormal,geometric);
        if(dot(N,lighting.eye.xyz-worldPosition)<0)N=-N;
        // Diffuse (not FlatDiffuse) bends the shading normal by the instance
        // normal map with Lit's frame: on a rough bumped floor the map is
        // most of the image (usd-render-harness normal_map).
        if(lighting.renderControl.x<=2.5 && textureIndices.w>=0) {
#ifdef OVR_SURFACE_RESOLVE
            vec2 ux=materialUvDx,uy=materialUvDy;
#else
            vec2 ux=dFdxFine(texcoord),uy=dFdyFine(texcoord);
#endif
            float unusedVariance;
            vec3 V=safeNormalize(lighting.eye.xyz-worldPosition,N);
            N=materialNormal(worldNormal,geometric,V,dx,dy,texcoord,ux,uy,unusedVariance);
        }
        if(!materialCovered) OVR_MATERIAL_EXIT;
        color=vec4(minimalDiffuse(N,max(albedo,vec3(0))),alpha);
#ifdef OVR_HDR_SCENE_COLOR
        linearSceneColor.a=alpha;
#endif
        return;
    }
    if(surface.z<.5 || lighting.renderControl.x>.5) {
#ifdef OVR_SURFACE_MATERIAL_CAPTURE
        uint pixel=uint(gl_FragCoord.y)*uint(textureSize(surfaceIds,0).x)+uint(gl_FragCoord.x);
        preparedMaterials[pixel]=SurfaceMaterial(vec4(albedo,alpha),vec4(0,0,0,-1),vec4(0),vec4(0,0,0,1));
        return;
#endif
#ifdef OVR_SURFACE_VISIBILITY_CAPTURE
        discard;
#endif
        if(!materialCovered) OVR_MATERIAL_EXIT;
#ifdef OVR_HDR_SCENE_COLOR
        captureLinearColor(albedo,alpha);
#endif
        if(lighting.renderControl.x>.5)albedo=lighting.display.z>0?pow(max(albedo,vec3(0)),vec3(lighting.display.z)):srgb(max(albedo,vec3(0)));
        color=vec4(albedo,alpha); return;
    }
#ifdef OVR_SURFACE_RESOLVE
    receiverDx=surfaceDx[surfaceLane>>1u];
    receiverDy=surfaceDy[surfaceLane&1u];
#else
    receiverDx=dFdxFine(derivativePosition); receiverDy=dFdyFine(derivativePosition);
#endif
    vec3 geometric=cross(receiverDx,receiverDy);
    vec3 N=safeNormalize(worldNormal,safeNormalize(geometric,vec3(0,0,1)));
    vec3 V=safeNormalize(lighting.eye.xyz-worldPosition,N);
    vec3 receiverNormal=safeNormalize(geometric,N);
    if(dot(receiverNormal,V)<0) receiverNormal=-receiverNormal;
    layerViewCosine=pbrViewCosine(abs(dot(N,V)));
#ifdef OVR_VISIBILITY_MSAA
#ifdef OVR_SURFACE_MSAA
    // The matching grouped receiver pass populated every covered sample using
    // this same identity and center reconstruction. Select the producer's first
    // exact receiver alias; no approximate match or hidden-fragment test is
    // needed, and the ordinary sample-zero interior performs no image lookups.
    if(cachedAreaVisibility)
        cachedSample=firstPreparedReceiverSample(surfaceCamera.firstIndex);
#else
    bool hidden=false;
    if(cachedAreaVisibility)cachedSample=findReceiverSample(receiverNormal,nearDepth,hidden);
#endif
#endif
    float mipVariance=0;
#ifdef OVR_RASTER_MATERIAL_DISPATCH
    uint rasterClass=ovrMaterialClass();
    bool rasterProgram=ovrRasterHasProgram(rasterClass);
    OvrRasterSurface rasterSurface;
    if(rasterProgram)
        rasterSurface=ovrRasterDispatchSurface(ovrMaterialUv(texcoord),ovrMaterialArgumentBase(),rasterClass);
#elif defined(OVR_COMMON_MATERIAL_BINDINGS)
#ifndef OVR_COMMON_FORWARD_BLEND
    OvrCommonMaterial commonMaterial=ovrCommonMaterialAt(ovrMaterialInstance());
#endif
    bool rasterProgram=commonMaterial.kind==OVR_MATERIAL_INSTANCE_RASTER;
    OvrRasterSurface rasterSurface;
#ifdef OVR_COMMON_FORWARD_BLEND
    if(rasterProgram)rasterSurface=ovrCommonSurface(ovrFragmentCoordinates(texcoord),commonMaterial,commonEmission);
#else
    if(rasterProgram)rasterSurface=ovrCommonSurface(ovrFragmentCoordinates(texcoord),commonMaterial);
#endif
    if(rasterProgram)mipVariance=rasterSurface.normalVariance;
#endif
#ifdef OVR_SURFACE_RESOLVE
    vec3 normalDx=vec3(0),normalDy=vec3(0);
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    if(rasterProgram) {
        N=rasterProgramNormal(rasterSurface.normal,
                              worldNormal,geometric,V,receiverDx,receiverDy,
                              materialUvDx,materialUvDy);
#ifdef OVR_COMMON_MATERIAL_BINDINGS
        // Match ordinary normal filtering: reconstruct helper normals on this
        // triangle, with each lookup's footprint, then filter the specular lobe
        // with both stored mip variance and the world-normal derivatives.
        // The current normal needs only horizontal and vertical neighbors.
        // Keep all reconstructed quad inputs for their UV footprints, but
        // avoid the unused diagonal normal and a dynamically indexed array.
        for(uint axis=0u;axis<2u;++axis) {
            uint lane=surfaceLane^(1u<<axis);
            vec3 dx=surfaceDx[lane>>1u],dy=surfaceDy[lane&1u];
            vec2 ux=surfaceUvDx[lane>>1u],uy=surfaceUvDy[lane&1u];
#ifdef OVR_SURFACE_COMPUTE
            if(coarseShading) { ux*=2; uy*=2; }
#endif
            OvrCommonCoordinates uv=ovrCommonMaterialUv(
                ovrCommonCoordinates(surfaceUvQ[lane],ux,uy),commonMaterial);
            vec3 normal=ovrCommonNormalProperty(uv,commonMaterial.argumentBase);
            vec3 helperN=safeNormalize(surfaceNormalQ[lane],safeNormalize(cross(dx,dy),vec3(0,0,1)));
            vec3 helperV=safeNormalize(lighting.eye.xyz-surfacePositionQ[lane],helperN);
            vec3 mapped=rasterProgramNormal(normal,surfaceNormalQ[lane],cross(dx,dy),helperV,dx,dy,ux,uy);
            vec3 difference=(surfaceLane&(1u<<axis))!=0u ? N-mapped : mapped-N;
            if(axis==0u) normalDx=difference; else normalDy=difference;
        }
#endif
    } else {
#endif
    N=materialNormal(worldNormal,geometric,V,receiverDx,receiverDy,
                     texcoord,materialUvDx,materialUvDy,mipVariance);
    for(uint axis=0u;axis<2u;++axis) {
        uint lane=surfaceLane^(1u<<axis);
        vec3 dx=surfaceDx[lane>>1u];
        vec3 dy=surfaceDy[lane&1u];
        vec2 ux=surfaceUvDx[lane>>1u];
        vec2 uy=surfaceUvDy[lane&1u];
#ifdef OVR_SURFACE_COMPUTE
        if(coarseShading) { ux*=2; uy*=2; }
#endif
        vec3 helperN=safeNormalize(surfaceNormalQ[lane],safeNormalize(cross(dx,dy),vec3(0,0,1)));
        vec3 helperV=safeNormalize(lighting.eye.xyz-surfacePositionQ[lane],helperN);
        float variance;
        vec3 mapped=materialNormal(surfaceNormalQ[lane],cross(dx,dy),helperV,dx,dy,surfaceUvQ[lane],ux,uy,variance);
        vec3 difference=(surfaceLane&(1u<<axis))!=0u ? N-mapped : mapped-N;
        if(axis==0u) normalDx=difference; else normalDy=difference;
    }
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    }
#endif
#else
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    if(rasterProgram)
        N=rasterProgramNormal(rasterSurface.normal,
                              worldNormal,geometric,V,dFdxFine(derivativePosition),
                              dFdyFine(derivativePosition),dFdxFine(texcoord),dFdyFine(texcoord));
    else
#endif
    N=materialNormal(worldNormal,geometric,V,receiverDx,receiverDy,
                     texcoord,dFdxFine(texcoord),dFdyFine(texcoord),mipVariance);
    vec3 normalDx=dFdxFine(N), normalDy=dFdyFine(N);
#endif
    vec3 base=max(albedo,vec3(0));
    float roughness=surface.x, metallic=surface.y;
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    if(rasterProgram) {
        roughness=sqrt(clamp(rasterSurface.roughness,0,1));
        metallic=rasterSurface.metallic;
    } else {
#endif
    if(textureIndices.y>=0) {
        vec4 sampleValue=OVR_MATERIAL_SAMPLE(textureIndices.y,texcoord);
        roughness=sampleValue[int(textureParams.x)]*textureParams.z+textureParams.w;
    }
    if(textureIndices.z>=0) {
        vec4 sampleValue=OVR_MATERIAL_SAMPLE(textureIndices.z,texcoord);
        // Channel, plus 4 * thousandths of a constant blend's scale (adapter materials.cpp); surface.y the bias.
        int code=int(textureParams.y);
        metallic=sampleValue[code&3];
        if(code>=4) metallic=surface.y+metallic*float(code>>2)*.001;
    }
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    }
#endif
    roughness=clamp(roughness,.04,1);
    metallic=clamp(metallic,0,1);
    vec3 materialPbr=pbr.xyz;
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    if(rasterProgram) {
        materialPbr=vec3(rasterSurface.specular,rasterSurface.coat,
                         sqrt(clamp(rasterSurface.coatRoughness,0,1)));
    } else {
#endif
    if(pbr.w>=0) materialPbr=OVR_MATERIAL_SAMPLE(int(pbr.w),texcoord).rgb;
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    }
#endif
    materialPbr=clamp(materialPbr,vec3(0,0,.04),vec3(12.5,1,1));
    // MDL materials (surface.z 2, or a raster program) take MDL's grazing reflectance (PBR_F90 above). A coat's lobe
    // (F0 .04) could share the base's F0; coated materials keep the default rule.
    bool mdlLayering=surface.z>1.5;
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    mdlLayering=mdlLayering || rasterProgram;
#endif
    if(mdlLayering && materialPbr.y<=0) {
        float level=min(materialPbr.x,1.0);
        shadingLayerF0=.08*materialPbr.x;
        shadingLayerF90=level;
        shadingF0=mix(vec3(shadingLayerF0),base,metallic);
        shadingF90=vec3(mix(level,1.0,metallic));
    } else if(surface.z>.5 && surface.z<1.5 && metallic>0) {
        // UsdPreviewSurface's metallic workflow (surface.z 1) reflects mix(1, diffuseColor, metallic) at grazing
        // angles, as USD's reference (previewSurface.glslfx) and RTX's UsdPreviewSurface.mdl do, not 1: the robot
        // demo's table (metallic 0.6) reflected its 55 m ceiling panel 1.3x RTX at 73 degrees from the normal.
        shadingF0=mix(vec3(.08*materialPbr.x),base,metallic);
        shadingF90=mix(vec3(1),base,metallic);
    }
    float normalVariance=mipVariance+.5*(dot(normalDx,normalDx)+dot(normalDy,normalDy));
    roughness=pbrFilteredRoughness(roughness,normalVariance);
    areaStoreRoughness(roughness);
    materialPbr.z=pbrFilteredRoughness(materialPbr.z,normalVariance);
    screenSpecularVisibility=screenReflectionVisibility(worldPosition,N,V,roughness);
#if defined(OVR_SURFACE_MATERIAL_CAPTURE) || (!defined(OVR_SURFACE_VISIBILITY_CAPTURE) && !defined(OVR_SURFACE_VISIBILITY_CLASSIFY))
    float ao=materialOcclusion;
    if(occlusionTexture>=0)
        ao*=OVR_MATERIAL_SAMPLE(occlusionTexture,texcoord).r;
    vec3 emitted=emission.rgb;
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    if(rasterProgram)
        emitted=max(rasterSurface.emission,vec3(0))*(1.0/PI);
    else {
#endif
    if(emissiveTexture>=0)
        emitted*=OVR_MATERIAL_SAMPLE(emissiveTexture,texcoord).rgb;
#if defined(OVR_RASTER_MATERIAL_DISPATCH) || defined(OVR_COMMON_MATERIAL_BINDINGS)
    }
#endif
#else
    float ao=1;
    vec3 emitted=vec3(0);
#endif
#ifdef OVR_SURFACE_MATERIAL_CAPTURE
    uint pixel=uint(gl_FragCoord.y)*uint(textureSize(surfaceIds,0).x)+uint(gl_FragCoord.x);
    preparedMaterials[pixel]=SurfaceMaterial(vec4(base,alpha),vec4(N,roughness),vec4(materialPbr,metallic),vec4(emitted,ao));
    return;
#endif
#endif
#ifdef OVR_SURFACE_VISIBILITY_CAPTURE
#ifdef OVR_ENVIRONMENT_RESULT_REUSE
    if(resultReuseEligible(preparedPixel)) {
        ivec2 oldPixel=ivec2(gl_FragCoord.xy);
        color=texelFetch(oldDiffuse,oldPixel,0);
        visibilitySpecularOutput=texelFetch(oldSpecular,oldPixel,0);
        visibilityCoatOutput=texelFetch(oldCoat,oldPixel,0);
        visibilityGuideOutput=texelFetch(oldGuide,oldPixel,0);
        return;
    }
#endif
    vec3 f0=mix(vec3(.08*materialPbr.x),base,metallic);
    vec4 dfg=environmentDfg(pbrViewCosine(dot(N,V)),roughness);
    bvec3 needed=environmentVisibilityNeeded(metallic,environmentReflectance(f0,dfg.x,dfg.y),materialPbr);
    EnvironmentVisibilitySignals visibility=evaluateEnvironmentVisibility(N,V,receiverNormal,roughness,f0,materialPbr,needed);
    // Negative metadata retains the value while marking an unevaluated lobe.
    color=vec4(visibility.diffuse,needed.x?materialPbr.y:-1-materialPbr.y);
    visibilitySpecularOutput=vec4(visibility.specular,needed.y?materialPbr.x:-1-materialPbr.x);
    visibilityCoatOutput=vec4(visibility.coat,needed.z?materialPbr.z:-1-materialPbr.z);
    visibilityGuideOutput=vec4(N,roughness);
    return;
#endif
#ifdef OVR_SURFACE_VISIBILITY_CLASSIFY
    vec3 f0=mix(vec3(.08*materialPbr.x),base,metallic);
    vec4 dfg=environmentDfg(pbrViewCosine(dot(N,V)),roughness);
    bvec3 needed=environmentVisibilityNeeded(metallic,environmentReflectance(f0,dfg.x,dfg.y),materialPbr);
    EnvironmentVisibilitySignals cached;
    bvec3 reused=reconstructEnvironmentVisibility(N,roughness,metallic,materialPbr,cached);
    reportEnvironmentReuse(needed,reused);
    uint pixel=uint(gl_FragCoord.y)*uint(textureSize(surfaceIds,0).x)+uint(gl_FragCoord.x);
    storeVisibilityLobe(pixel,0u,needed.x&&reused.x?cached.diffuse:vec3(1));
    storeVisibilityLobe(pixel,1u,needed.y&&reused.y?cached.specular:vec3(1));
    storeVisibilityLobe(pixel,2u,needed.z&&reused.z?cached.coat:vec3(1));
    uint mask=(needed.x&&!reused.x?1u:0u)|(needed.y&&!reused.y?2u:0u)|(needed.z&&!reused.z?4u:0u);
#ifdef OVR_ENVIRONMENT_RESULT_REUSE
    currentEvaluated[pixel]=mask;
#endif
    if(mask!=0u) {
        uint index=atomicAdd(workCount,1u);
#ifdef OVR_SURFACE_MATERIAL_READ
        visibilityWork[index]=(pixel<<3u)|mask;
#else
        visibilityWork[index]=VisibilityWork(vec4(worldPosition,roughness),vec4(N,materialPbr.y),
            vec4(receiverNormal,materialPbr.z),vec4(f0,uintBitsToFloat((pixel<<3u)|mask)));
#endif
    }
    return;
#endif
    if(lighting.ssao.x>0)
#if defined(OVR_SURFACE_COMPUTE) || defined(OVR_SURFACE_MSAA)
        ao*=mix(1,textureLod(screenOcclusion,OVR_PIXEL_COORD.xy/vec2(textureSize(cameraDepth,0)),0).r,lighting.ssao.w);
#else
        ao*=mix(1,texture(screenOcclusion,OVR_PIXEL_COORD.xy/vec2(textureSize(cameraDepth,0))).r,lighting.ssao.w);
#endif
    // Keep the quad intact through material sampling and normal filtering.
    // Discarding cutouts earlier makes subsequent implicit derivatives undefined.
    if(!materialCovered) OVR_MATERIAL_EXIT;
#if defined(OVR_VISIBILITY_MSAA) && !defined(OVR_SURFACE_MSAA)
    // All implicit material lookups and derivatives execute before this exit.
    // Hidden fragments retain normal depth writes/order; their color cannot win.
    if(hidden){
#ifdef OVR_HDR_SCENE_COLOR
        captureLinearColor(vec3(0),alpha);
#endif
        color=vec4(0,0,0,alpha);return;
    }
#endif
    vec4 materialDfg=lightingBrdf(pbrViewCosine(dot(N,V)),roughness);
    vec3 energy=pbrCompensation(mix(vec3(.08*materialPbr.x),base,metallic),materialDfg.x+materialDfg.y);
#ifdef OVR_DIRECT_LIGHT_CAPTURE
    PbrDirectLobes sampled=sampleDirectRectangles(N,V,receiverNormal,base,roughness,metallic,materialPbr,energy);
    // Remove base color from diffuse before reconstruction. Zero-albedo
    // channels have zero diffuse response and are explicitly represented as 0.
    sampled.diffuse=vec3(base.x>0?sampled.diffuse.x/base.x:0,
                         base.y>0?sampled.diffuse.y/base.y:0,
                         base.z>0?sampled.diffuse.z/base.z:0);
    color=encodeDirectRadiance(sampled.diffuse);
    directSpecularOutput=encodeDirectRadiance(sampled.specular);
    return;
#endif
    vec3 linear=vec3(0);
    if(any(notEqual(lighting.fillRadiance.rgb,vec3(0)))) {
        vec3 fillL=safeNormalize(lighting.fillDirection.xyz,N);
        linear=lighting.display.w>.5
            ? pbrDiffuse(fillL,N,V,base,metallic,materialPbr)*lighting.fillRadiance.rgb
            : direct(fillL,lighting.fillRadiance.rgb,N,V,base,roughness,metallic,materialPbr,energy);
    }
    if(any(notEqual(lighting.keyRadiance.rgb,vec3(0)))) {
        vec3 keyL=safeNormalize(lighting.keyDirection.xyz,N);
        linear+=direct(keyL,lighting.keyRadiance.rgb,N,V,base,roughness,metallic,materialPbr,energy)*keyVisibility(receiverNormal,keyL);
    }
#ifdef OVR_AREA_SHADOW_CACHE
    if(evaluateLightShadows)prepareAreaShadowChart(receiverNormal);
#endif
    AreaReceiver areaReceiver=prepareAreaReceiver(N,V,base,roughness,metallic,materialPbr,energy);
#ifdef OVR_DENSE_CAPTURE
    if(panelHeader.y>0u && screenHitWeight<=0 && areaRatioSamples==0u && profileAreaLobes==7u) {
        uvec2 pixel=uvec2(gl_FragCoord.xy),mask=panelMask(pixel);
        atomicOr(panelCoverage[mask.x],mask.y);
        // The general format fits the same seven vectors. Preserve the
        // raw BRDF inputs and authored grazing response for point/spot lobes.
        if(densePlan.x!=densePanels) {
            receivers[panelPixel(pixel)]=PanelReceiver(
                vec4(worldPosition,metallic),vec4(N,roughness),vec4(V,layerViewCosine),
                vec4(base,shadingLayerF90),vec4(materialPbr,0),vec4(energy,0),vec4(shadingF90,0));
            return;
        }
        receivers[panelPixel(pixel)]=PanelReceiver(
            vec4(worldPosition,metallic),vec4(N,materialPbr.y),
            vec4(areaReceiver.tangent,any(greaterThan(areaReceiver.f0,vec3(0)))?1:0),
            vec4(areaReceiver.diffuseColor*layerBaseWeight(.08*materialPbr.x,PBR_LAYER_NV(areaReceiver.nv)),
                 areaReceiver.coatColor),
            vec4(areaReceiver.specularColor,areaReceiver.coatTransmission),
            areaReceiver.matrix,areaReceiver.coatMatrix);
    }
    return;
#endif
    // Keep a single lighting evaluator for the directional prefix and
    // clustered suffix. Preserve their accumulation order and overflow fallback.
    ClusterList local=ClusterList(0u,0u,0u);
    uint lightCell=0u;
    if(clusters.counts.x>clusters.counts.y) {
        lightCell=clusterIndex(worldPosition,OVR_PIXEL_COORD.xy,clusters);
        local=clusterList(lightCell);
    }
#ifdef OVR_DENSE_READ
#ifdef OVR_PANEL_AUDIT
    vec3 sun=linear,unshadowed=linear;
#endif
    bool usePanels=false;
    uvec2 pixel=uvec2(gl_FragCoord.xy);
    // A full-list overflow can still consume a gathered plan: its small
    // residual list is derived from that same overflow representation.
    bool compact=densePlan.z>0u && local.count-panelHeader.y<=residualLimit;
    if(panelHeader.y>0u && (densePlan.y==local.commonCount || compact) &&
       (evaluateAreaLights || densePlan.x==densePunctual) &&
       screenHitWeight<=0 && profileAreaLobes==7u && areaRatioSamples==0u) {
        uvec2 mask=panelMask(pixel);
        usePanels=(panelCoverage[mask.x]&mask.y)!=0u && panelHeader.w!=2u;
    }
#endif
    // Scenes without IES profiles skip the per-light photometric lookup.
    bool photometric=photometricWords[clusters.counts.x*OVR_LIGHT_RECORD_WORDS]!=0u;
    for(uint i=0u;i<clusters.counts.y+local.count;++i) {
#ifdef OVR_DENSE_READ
        if(usePanels && i==clusters.counts.y) {
            linear+=receivers[panelPixel(pixel)].position.rgb;
            uint skip=compact?panelHeader.y:local.commonCount;
            if(skip>0u) {
                i+=skip-1u;
                continue;
            }
        }
#endif
        bool directional=i<clusters.counts.y;
#if defined(OVR_DIRECT_LIGHT_SAMPLING) || defined(OVR_DIRECT_LIGHT_RASTER_SAMPLING) || defined(OVR_DIRECT_LIGHT_READ)
        uint index=directional?i:sortedClusterLightIndex(local,i-clusters.counts.y);
        if(!directional && evaluateAreaLights && lights[index].intensityType.w>2.5)continue;
#elif defined(OVR_DENSE_READ)
        uint index=i;
        if(!directional) {
            uint rank=i-clusters.counts.y;
            if(usePanels && compact)
                index=panelCoverage[densePlan.w+lightCell*residualLimit+(rank-panelHeader.y)];
            else {
                index=clusterLightIndex(local,rank);
                if(usePanels && densePlan.z>0u && denseExplicit(index))continue;
            }
        }
#else
        uint index=directional?i:clusterLightIndex(local,i-clusters.counts.y);
#endif
        vec3 contribution=sceneLight(lights[index],worldPosition,N,V,base,roughness,metallic,materialPbr,energy,areaReceiver);
        // IES profiles (photometric_light.glsl), as in Fast Diffuse.
        if(photometric && !directional && max(max(contribution.x,contribution.y),contribution.z)>0)
            contribution*=photometricLightFactor(index,worldPosition);
#ifdef OVR_PANEL_AUDIT
        if(directional)unshadowed+=contribution;
#endif
        if(evaluateLightShadows && max(max(contribution.x,contribution.y),contribution.z)>0) {
            // Literal flags retain specialized orthographic/perspective shadow
            // evaluation while the larger material/light evaluator is shared.
            if(directional)contribution*=lightVisibility(lights[index],receiverNormal,true);
            else {
#ifdef OVR_AREA_SHADOW_CACHE
                float visibility;
                // A cache miss falls back to the shadow map from the emitter's center, but not for a broad light:
                // that cast hard point-light silhouettes (moving robots under a 55 m panel).
                LightRecord l=lights[index];
                bool retained=l.intensityType.w>2.5 && l.axisU.w>0;
                if(retained && areaRetainedVisibility(index,visibility))contribution*=visibility;
                else if(!retained || max(length(l.axisU.xyz),length(l.axisV.xyz))<=.25*length(l.positionRange.xyz-worldPosition))
#endif
                    contribution*=lightVisibility(lights[index],receiverNormal,false);
            }
        }
        linear+=contribution;
#ifdef OVR_PANEL_AUDIT
        if(directional)sun+=contribution;
#endif
    }
    // Far part of unshadowed local lights (far_field_light.glsl): diffuse
    // from the cosine-convolved SH, specular from its radiance around the
    // reflection direction with the split-sum reflectance, as for the dome.
    // Without the specular term metals lost every far-field light.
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
#ifdef OVR_DIRECT_LIGHT_READ
    if(evaluateAreaLights) {
        ivec2 pixel=ivec2(gl_FragCoord.xy);
        linear+=decodeDirectRadiance(texelFetch(directDiffuseSignal,pixel,0))*base
               +decodeDirectRadiance(texelFetch(directSpecularSignal,pixel,0));
    }
#elif defined(OVR_DIRECT_LIGHT_SAMPLING) || defined(OVR_DIRECT_LIGHT_RASTER_SAMPLING)
    if(evaluateAreaLights) {
        PbrDirectLobes sampled=sampleDirectRectangles(N,V,receiverNormal,base,roughness,metallic,materialPbr,energy);
        linear+=sampled.diffuse+sampled.specular;
    }
#endif
    vec3 F0=mix(vec3(.08*materialPbr.x),base,metallic);
    vec3 F=F0+(1-F0)*pow(clamp(1-pbrViewCosine(dot(N,V)),0,1),5);
    vec3 diffuse=(1-F)*(1-metallic);
    float hemisphere=clamp(N.z*.5+.5,0,1);
#ifdef OVR_PANEL_AUDIT
    vec3 totalDirect=linear;
#endif
    // The gather runs first: imageBasedLight takes the probes' view along the reflection from it.
#ifdef OVR_DIFFUSE_IRRADIANCE
    if(lighting.renderControl.z>.5) {
        vec3 response=base*(1-metallic)*layerBaseWeight(.08*materialPbr.x,PBR_LAYER_NV(pbrViewCosine(dot(N,V))))*ao;
        if(materialPbr.y>0)
            response*=(1-materialPbr.y*.04)*(1-materialPbr.y*pbrCoatFresnel(pbrViewCosine(dot(N,V))));
        // Material response is already known. Avoid the field gather and
        // primitive visibility tests when this surface cannot consume GI.
#ifdef OVR_DIFFUSE_REFLECTION
        // Frostbite's dominant direction of the reflection lobe (bent toward N with roughness).
        vec3 R=reflect(-V,N);
        diffuseReflectionDirection=normalize(mix(N,R,(1-roughness)*(sqrt(1-roughness)+roughness)));
        // Every surface reflects: the gather supplies the probes' view with or without a dome (probeReflection).
#else
        if(any(notEqual(response,vec3(0))))
#endif
#ifdef OVR_DIFFUSE_RECEIVER_CACHE
        {
#ifdef OVR_SURFACE_RESOLVE
            uvec2 receiverId=surfaceIdentity;
#else
            uvec2 receiverId=uvec2(receiverCamera.firstIndex+uint(gl_PrimitiveID)*3u,receiverInstance);
#endif
#ifdef OVR_DIFFUSE_RECEIVER_SCREEN
            linear+=resolvedDiffuseIrradiance(receiverId,worldPosition,N,receiverNormal)*response;
#else
            linear+=cachedDiffuseIrradiance(receiverId,worldPosition,N,receiverNormal)*response;
#endif
        }
#else
#ifdef OVR_DIFFUSE_VISIBILITY_MASK
            diffuseReceiverFootprint=max(length(receiverDx),length(receiverDy));
#endif
            linear+=diffuseIrradiance(worldPosition,N,receiverNormal)*response;
#endif
    }
#endif
#ifdef OVR_PANEL_AUDIT
    vec3 beforeDome=linear;
#endif
    if(lighting.environmentControl.w>.5)
        linear += imageBasedLight(N,V,receiverNormal,base,roughness,metallic,materialPbr,ao,materialDfg);
    else
        linear += (diffuse*base*mix(1.4,2.5,hemisphere)+F*.4)*lighting.fillRadiance.rgb*lighting.ambient.x*ao
            +sceneReflection(N,V,base,roughness,metallic,materialPbr,ao,materialDfg);
#ifdef OVR_PANEL_AUDIT
    if(panelHeader.w!=0u) {
        // One record per opaque sample. All terms precede tone mapping.
        receivers[panelPixel(pixel)]=PanelReceiver(
            vec4(worldPosition,lighting.display.x),vec4(sun,receiverNormal.x),
            vec4(unshadowed,receiverNormal.y),vec4(totalDirect-sun,receiverNormal.z),
            vec4(beforeDome-totalDirect,roughness),vec4(linear-beforeDome,metallic),
            vec4(linear+max(emitted,vec3(0)),usePanels?2:1));
    }
#endif
    linear += max(emitted,vec3(0));
#ifdef OVR_HDR_SCENE_COLOR
    captureLinearColor(linear,alpha);
#ifdef OVR_REFLECTION_GUIDES
    // Shading/normal-map normals can send a mirror ray below the geometric
    // hemisphere. Keep the prepared environment response instead of tracing
    // through the receiver's back face.
    if(reflectionWordStride==8u && dot(reflect(-V,N),receiverNormal)<=0) {
        reflectionBaseWeight=vec3(0);
        reflectionCoatWeight=vec3(0);
    }
    uint reflectionRoughness=packHalf2x16(vec2(roughness,materialPbr.z));
    reflectionWriteShading(reflectionPixel,ReflectionGuide(packSnorm2x16(reflectionOct(N)),reflectionRoughness,
        reflectionPack(reflectionBaseWeight),reflectionPack(reflectionCoatWeight),
        reflectionPack(reflectionBaseFallback),reflectionPack(reflectionCoatFallback),0u,0u));
    vec2 selectedRoughness=unpackHalf2x16(reflectionRoughness);
    if(any(greaterThan(reflectionBaseWeight+reflectionCoatWeight,vec3(0))) && (selectedRoughness.x<=.35009765625 || selectedRoughness.y<=.35009765625))
        reflectionWriteMaterial(reflectionPixel,F0,receiverNormal,materialDfg.x+materialDfg.y,ao,materialPbr.y);
#endif
#endif
    linear *= lighting.display.x;
    vec3 mapped=ovrToneCurve(linear);
    vec3 displayColor=lighting.display.z>0 ? pow(mapped,vec3(lighting.display.z)) : srgb(mapped);
    if(lighting.display.y>0) {
        float hazeDistance=length(lighting.eye.xyz-worldPosition)/lighting.display.y;
        float haze=clamp((hazeDistance-1.125)/5,0,1)*.55;
        displayColor=mix(displayColor,lighting.background.rgb,haze);
    }
    color=vec4(displayColor,alpha);
}
#ifdef OVR_SURFACE_COMPUTE
#include "adaptive_shading_resolve.glsl"
#endif
