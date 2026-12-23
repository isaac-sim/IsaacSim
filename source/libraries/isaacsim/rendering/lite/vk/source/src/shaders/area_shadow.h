// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_AREA_SHADOW_H
#define OVR_AREA_SHADOW_H
#include "../../include/ovr/detail/shadow_metadata.h"
// PCSS-style blocker search and emitter-shaped filtering; see the derivation
// and limits in docs/backend-interface.md. Each tap selects its own cube face;
// a wide penumbra must never clamp against a face boundary.
#ifdef __METAL_VERSION__
constant bool areaShadowMultiview [[function_constant(4)]];
#define AS_VEC2 float2
#define AS_VEC3 float3
#define AS_RESOURCES , depth2d_array<float> atlas,sampler comparison
#define AS_PASS , atlas,comparison
#else
layout(constant_id=4) const bool areaShadowMultiview=false;
layout(constant_id=14) const bool areaShadowPcf=false;
#define AS_VEC2 vec2
#define AS_VEC3 vec3
#define AS_RESOURCES
#define AS_PASS
layout(set=0,binding=15) uniform sampler2D lightShadowRawAtlas;
#endif
uint areaShadowReverse4(uint i) {
#ifdef __METAL_VERSION__
    return ((i&1u)<<3)|((i&2u)<<1)|((i&4u)>>1)|((i&8u)>>3);
#else
    return bitfieldReverse(i)>>28u;
#endif
}
// Same face basis as shadowPerspective for the six axis-aligned cube views.
AS_VEC3 areaCubeVector(AS_VEC3 v,uint face) {
    float sign=(face&1u)==0u?1.0:-1.0;
    if(face<2u)return AS_VEC3(-sign*v.z,v.y,sign*v.x);
    if(face<4u)return AS_VEC3(-sign*v.x,v.z,sign*v.y);
    return AS_VEC3(sign*v.x,v.y,sign*v.z);
}
#ifdef OVR_PROFILE_AREA_SHADOWS
// A strict bound keeps the entire emitter footprint inside one cube face.
// Six denotes uncertainty; every tap then uses its original face selection.
uint areaShadowFootprintFace(LightRecord light,AS_VEC3 R,float scale) {
    AS_VEC3 a=abs(R),extent=(abs(light.axisU.xyz)+abs(light.axisV.xyz))*abs(scale);
    uint axis=a.x>=a.y && a.x>=a.z?0u:a.y>=a.z?1u:2u;
    float lower=a[axis]-extent[axis];
    float upper=max(a[(axis+1u)%3u]+extent[(axis+1u)%3u],a[(axis+2u)%3u]+extent[(axis+2u)%3u]);
    float guard=1e-5*max(max(a.x+extent.x,max(a.y+extent.y,a.z+extent.z)),1e-10);
    return lower>upper+guard?axis*2u+(R[axis]<0?1u:0u):6u;
}
#endif
// Receiver-plane quantities are invariant across every tap of one origin.
struct AreaShadowReceiver { float plane,invPlane,scale,invDistance,horizonBiasScale; bool horizon; AS_VEC3 bias; };
AreaShadowReceiver areaShadowReceiver(LightRecord light,AS_VEC3 R,AS_VEC3 N,float resolution,bool corrected) {
    AreaShadowReceiver receiver;
    receiver.plane=dot(N,R);
    receiver.horizon=corrected && receiver.plane<0;
    receiver.invDistance=1/dot(light.directionOuter.xyz,R);
    receiver.invPlane=abs(receiver.plane)>1e-12?1/receiver.plane:0;
    receiver.scale=1-4/resolution;
    receiver.horizonBiasScale=2*abs(light.params.y*receiver.invDistance/receiver.scale)/resolution;
    AS_VEC3 gradient=abs(light.params.y*N*(receiver.invPlane/receiver.scale));
    receiver.bias=2*AS_VEC3(gradient.z+gradient.y,gradient.x+gradient.z,gradient.x+gradient.y)/resolution+1e-7;
    return receiver;
}
struct AreaShadowTap { uint view; AS_VEC3 ndc; float bias,emitterCosine; bool valid; };
AreaShadowTap areaShadowTap(LightRecord light,AreaShadowReceiver receiver,AS_VEC3 N,AS_VEC3 ray,float resolution AS_RESOURCES) {
    AreaShadowTap tap;
    AS_VEC3 a=abs(ray);
    uint axis=a.x>=a.y && a.x>=a.z?0u:a.y>=a.z?1u:2u;
    uint face=axis*2u+(ray[axis]<0?1u:0u);
    AS_VEC3 local=areaCubeVector(ray,face);
    // Cube-face bases are orthonormal: the plane denominator is unchanged.
    float plane=receiver.plane,denom=dot(N,ray);
    // An offset PCSS ray can point away from the receiver plane even while
    // its emitter sample illuminates the receiver. There is then no forward
    // plane intersection; declaring the tap unoccluded leaks blocker coverage.
    // For four-origin centers on the illuminated side, compare against the receiver's
    // finite emitter-normal distance instead. Keep ordinary plane correction
    // for rays that intersect the receiver plane in front of the origin.
    bool aboveHorizon=receiver.horizon && denom>=0;
    tap.valid=abs(plane)>1e-12 && (plane*denom>0 || aboveHorizon) && local.z>1e-12;
    tap.view=uint(light.axisU.w)-1+face;
    float scale=receiver.scale,invZ=1/max(local.z,1e-12);
    float invPlane=receiver.invPlane;
    float A=light.params.x,B=light.params.y;
    float depth=A+B*denom*invZ*invPlane;
    tap.emitterCosine=dot(ray,light.directionOuter.xyz)*invZ;
    if(aboveHorizon)depth=A+B*tap.emitterCosine*receiver.invDistance;
    tap.ndc=AS_VEC3(local.xy*(scale*invZ),depth);
    tap.valid=tap.valid && tap.ndc.z>=0 && tap.ndc.z<=1;
    // Perspective depth on a plane is affine in projected x/y. This is the
    // exact receiver gradient, with a full bilinear-footprint depth bias.
    tap.bias=receiver.bias[axis];
    if(aboveHorizon) {
        // The comparison plane changed, so its bilinear-footprint bias must
        // use the emitter normal rather than the receiver's grazing slope.
        AS_VEC3 n=abs(light.directionOuter.xyz);
        float slope=axis==0u?n.z+n.y:axis==1u?n.x+n.z:n.x+n.y;
        tap.bias=receiver.horizonBiasScale*slope+1e-7;
    }
    return tap;
}
#ifndef __METAL_VERSION__
// Atlas and tile dimensions are powers of two.
// Avoid integer division/modulo for each projected shadow tap.
uvec2 areaShadowAtlasTile(uint view,float resolution) {
    uint shift=uint(findMSB(OVR_SHADOW_ATLAS_SIDE))-uint(findMSB(uint(resolution)));
    return uvec2(view&((1u<<shift)-1u),view>>shift);
}
#endif
float areaShadowRaw(AreaShadowTap tap,float resolution AS_RESOURCES) {
#ifdef OVR_PROFILE_AREA_SHADOWS
    shadowSampleEvent(3u);
#endif
#ifdef __METAL_VERSION__
    float2 uv=float2(tap.ndc.x,-tap.ndc.y)*.5+.5;
    uint2 pixel=uint2(clamp(floor(uv*resolution),float2(0),float2(resolution-1)));
    return atlas.read(pixel,tap.view);
#else
    vec2 uv=tap.ndc.xy*.5+.5;
    ivec2 tile=ivec2(areaShadowAtlasTile(tap.view,resolution))*int(resolution);
    ivec2 pixel=ivec2(clamp(floor(uv*resolution),vec2(0),vec2(resolution-1)));
#ifdef OVR_SHADOW_REUSE
    shadowReuseRaw(tile+pixel);
#endif
#ifdef OVR_SHADOW_TILE_REUSE
    shadowTileRaw(tap.view,tile+pixel);
#endif
    return texelFetch(lightShadowRawAtlas,tile+pixel,0).r;
#endif
}
float areaShadowCompare(AreaShadowTap tap,float resolution AS_RESOURCES) {
    if(!tap.valid)return 1;
#ifdef OVR_PROFILE_AREA_SHADOWS
    shadowSampleEvent(4u);
#endif
#ifdef __METAL_VERSION__
    float2 uv=float2(tap.ndc.x,-tap.ndc.y)*.5+.5;
    uv=clamp(uv,float2(.5/resolution),float2(1-.5/resolution));
    return atlas.sample_compare(comparison,uv,tap.view,tap.ndc.z-tap.bias);
#else
    vec2 uv=clamp(tap.ndc.xy*.5+.5,vec2(.5/resolution),vec2(1-.5/resolution));
    vec2 tile=vec2(areaShadowAtlasTile(tap.view,resolution));
#ifdef OVR_AREA_EXPLICIT_LOD
#if defined(OVR_SHADOW_REUSE) || defined(OVR_SHADOW_TILE_REUSE)
    vec2 atlasUv=(tile+uv)*(resolution/float(OVR_SHADOW_ATLAS_SIDE));
#ifdef OVR_SHADOW_REUSE
    shadowReuseCompare(atlasUv);
#endif
#ifdef OVR_SHADOW_TILE_REUSE
    shadowTileCompare(tap.view,atlasUv);
#endif
    return textureLod(lightShadowAtlas,vec3(atlasUv,tap.ndc.z-tap.bias),0);
#else
    return textureLod(lightShadowAtlas,vec3((tile+uv)*(resolution/float(OVR_SHADOW_ATLAS_SIDE)),tap.ndc.z-tap.bias),0);
#endif
#else
    vec3 query=vec3((tile+uv)*(resolution/float(OVR_SHADOW_ATLAS_SIDE)),tap.ndc.z-tap.bias);
    // The depth atlas has one mip. Fixed-origin filtering needs no implicit
    // gradients, including in divergent transparent-material shading.
    if(areaShadowPcf)return textureLod(lightShadowAtlas,query,0);
    return texture(lightShadowAtlas,query);
#endif
#endif
}
// Decode cube depth along the emitter normal. A/B come directly from the
// planner, avoiding cancellation against large world-space translations.
float areaBlockerDistance(AreaShadowTap tap,float depth,LightRecord light AS_RESOURCES) {
    return light.params.y/(depth-light.params.x)*tap.emitterCosine;
}
AS_VEC2 areaShadowQuadrature(LightRecord light,AS_VEC3 position,AS_VEC3 N,float resolution,bool corrected,bool retainWeights AS_RESOURCES) {
    AS_VEC3 R=position-light.positionRange.xyz;
    float receiver=dot(R,light.directionOuter.xyz);
    if(receiver<=1e-6)return AS_VEC2(0);
    // Every quadrature weight below would be zero when the whole emitter is
    // behind the geometric receiver plane. Avoid searching its depth maps.
    if(dot(N,R)>=abs(dot(N,light.axisU.xyz))+abs(dot(N,light.axisV.xyz)))return AS_VEC2(0);
    AreaShadowReceiver receiverPlane=areaShadowReceiver(light,R,N,resolution,corrected);
#ifdef OVR_PROFILE_AREA_SHADOWS
    shadowSampleEvent(1u); // Origins which enter blocker search.
#endif
    float sum=0,count=0,minimum=receiver,maximum=0;
    for(uint level=0;level<2u;++level) {
      if(count>0)break;
#ifdef OVR_PROFILE_AREA_SHADOWS
      if(level==1u)shadowSampleEvent(2u);
#endif
      float search=level==0u?1.0:4.0;
#ifdef OVR_PROFILE_AREA_SHADOWS
      if(profileShadowSamples && areaShadowFootprintFace(light,R,search)<6u)
          shadowSampleEvent(level==0u?8u:9u);
#endif
      for(uint i=0;i<(level==0u?17u:16u);++i) {
        AS_VEC2 q=AS_VEC2(0);
        if(i<16u) {
            // Stratify in 2D without repeating only four x/y coordinates.
            // Thin axis-aligned blockers can fall between every grid column.
            uint reverse=areaShadowReverse4(i);
            q=(AS_VEC2(float(i),float(reverse))+.5)/8.0-1;
        }
        AS_VEC3 ray=R+(light.axisU.xyz*q.x+light.axisV.xyz*q.y)*search;
        AreaShadowTap tap=areaShadowTap(light,receiverPlane,N,ray,resolution AS_PASS);
        if(!tap.valid)continue;
        float depth=areaShadowRaw(tap,resolution AS_PASS);
        if(depth<tap.ndc.z-tap.bias) {
            float blocker=areaBlockerDistance(tap,depth,light AS_PASS);
            if(blocker>0 && blocker<receiver) {sum+=blocker;count+=1;minimum=min(minimum,blocker);maximum=max(maximum,blocker);}
        }
      }
    }
#ifdef OVR_PROFILE_AREA_SHADOWS
    if(count==0)shadowSampleEvent(5u);
#endif
    if(count==0 && !retainWeights)return AS_VEC2(1);
    // Similar triangles on an estimated blocker plane parallel to the emitter.
    float penumbra=count>0?max(0.0,receiver/(sum/count)-1):0;
#ifdef OVR_PROFILE_AREA_SHADOWS
    if(profileShadowSamples && count>0) {
        shadowSampleEvent(11u);
        if(areaShadowFootprintFace(light,R,penumbra)<6u)shadowSampleEvent(10u);
    }
#endif
    float visibility=0,totalWeight=0;
    // Sixteen emitter taps retain the full blocker search while reducing
    // steady-frame cost. Multiview already used this quadrature density.
    uint samples=16u;
    for(uint i=0;i<samples;++i) {
        // Stratify over the actual rectangular emitter, not a circular disk.
        uint reversed=areaShadowReverse4(i);
        AS_VEC2 q=(AS_VEC2(float(i),float(reversed))+.5)*(2.0/float(samples))-1;
        AS_VEC3 source=light.axisU.xyz*q.x+light.axisV.xyz*q.y;
        AS_VEC3 incident=R-source;
        float cosine=max(-dot(N,incident),0.0);
        // Samples behind the receiver plane have exactly zero quadrature
        // weight. They cannot affect either visibility or its normalization.
        if(cosine==0)continue;
        float distance2=dot(incident,incident);
        float weight=cosine*receiver/max(distance2*distance2,1e-20);
        AS_VEC3 ray=R+source*penumbra;
        AreaShadowTap tap=areaShadowTap(light,receiverPlane,N,ray,resolution AS_PASS);
        float value=1;
        if(count>0) {
          if(corrected) {
            // Preserve separate blocker depths, then correct each source ray
            // against the depth actually found at its projected intersection.
            // This remains a bounded approximation within each emitter quarter.
            uint layers=maximum-minimum>receiver*.001?2u:1u;
            for(uint layer=0u;layer<layers;++layer) {
                float depth=layers==1u?sum/count:layer==0u?minimum:maximum;
                AS_VEC3 layerRay=R+source*max(0.0,receiver/depth-1);
                AreaShadowTap layerTap=areaShadowTap(light,receiverPlane,N,layerRay,resolution AS_PASS);
                if(!layerTap.valid)continue;
                float sampled=areaShadowRaw(layerTap,resolution AS_PASS);
                if(sampled<layerTap.ndc.z-layerTap.bias) {
                    float actual=areaBlockerDistance(layerTap,sampled,light AS_PASS);
                    if(actual>0 && actual<receiver) {
                        layerRay=R+source*max(0.0,receiver/actual-1);
                        layerTap=areaShadowTap(light,receiverPlane,N,layerRay,resolution AS_PASS);
                    }
                }
                value=min(value,areaShadowCompare(layerTap,resolution AS_PASS));
                if(value<=0)break;
            }
          } else value=areaShadowCompare(tap,resolution AS_PASS);
        }
        visibility+=weight*value;
        totalWeight+=weight;
    }
    return AS_VEC2(visibility,totalWeight);
}
#ifndef __METAL_VERSION__
#include "area_shadow_sampled.h"
#endif
float areaShadowVisibility(LightRecord light,AS_VEC3 position,AS_VEC3 N,float resolution AS_RESOURCES) {
    if(dot(light.intensityType.rgb,AS_VEC3(1))<=0)return 1;
    AS_VEC3 R=position-light.positionRange.xyz;
    if(dot(R,R)>=light.positionRange.w*light.positionRange.w)return 1;
    // A ray-traced rectangle has no shadow views; a frame without its visibility pass leaves it
    // unshadowed.
    if ((uint(light.axisV.w) & OVR_SHADOW_VIEW_MASK) == 0u) return 1;
#ifndef __METAL_VERSION__
    if(areaShadowPcf && (uint(light.axisV.w)&OVR_SHADOW_VIEW_MASK)==24u) {
        AS_VEC2 sampled=areaShadowSampled(light,position,N,resolution);
        if(sampled.y>0)return sampled.x/sampled.y;
        // No quarter has a positive source-side/receiver-side weight.
        return 1;
    }
    // Atlas pressure retains the existing center-map PCSS estimator instead
    // of substituting a hard single-sample shadow for a finite emitter.
#endif
    AS_VEC2 result=AS_VEC2(0);
    if(areaShadowMultiview && (uint(light.axisV.w)&OVR_SHADOW_VIEW_MASK)==24u) {
        // One logical light and one material evaluation. Equal-area quarters
        // share the original radiance; combine quadrature weights before
        // normalizing so their different distances/cosines remain physical.
        for(uint source=0u;source<4u;++source) {
            LightRecord part=light;
            part.positionRange.xyz+=light.axisU.xyz*((source&1u)!=0u?.5:-.5)
                                   +light.axisV.xyz*((source&2u)!=0u?.5:-.5);
            part.axisU.xyz*=.5;
            part.axisV.xyz*=.5;
            part.axisU.w+=float(source*6u);
            result+=areaShadowQuadrature(part,position,N,resolution,true,true AS_PASS);
        }
    } else result=areaShadowQuadrature(light,position,N,resolution,false,false AS_PASS);
    return result.y>0?result.x/result.y:1;
}

#undef AS_VEC2
#undef AS_VEC3
#undef AS_RESOURCES
#undef AS_PASS
#endif
