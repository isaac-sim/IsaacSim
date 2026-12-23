#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
layout(constant_id=73) const bool evaluateCommonMaterials=false;
#define OVR_COMMON_MATERIAL_ENABLED evaluateCommonMaterials
#ifdef OVR_FORWARD_PREVIEW
#include "mesh_inputs.glsl"
#else
#define OVR_SURFACE_RESOLVE 1
#include "surface_reconstruct.glsl"
#endif
layout(set=1,binding=3) uniform sampler2D textures[];
#include "opacity.glsl"
#include "lighting.glsl"
#include "../../../shaders/cluster.h"
layout(set=0,binding=8,std430) readonly buffer LightData { LightRecord lights[]; };
layout(set=0,binding=9,std430) readonly buffer Counts { uint counts[]; };
layout(set=0,binding=10,std430) readonly buffer Indices { uint indices[]; };
layout(set=0,binding=11,std140) uniform Parameters { ClusterParams clusters; };
#include "cluster_list.glsl"
layout(location=0) out vec4 color;
layout(location=1) out vec4 linearSceneColor;

const float inversePi=0.3183098861837907;
vec3 safeDirection(vec3 value,vec3 fallback) {
    float squared=dot(value,value);
    return squared>1e-20 ? value*inversesqrt(squared) : fallback;
}
vec3 previewLight(LightRecord light,vec3 N,vec3 base) {
    if(light.params.z<=0) return vec3(0);
    vec3 L=-light.directionOuter.xyz;
    float attenuation=1;
    if(light.intensityType.w>.5) {
        vec3 delta=light.positionRange.xyz-worldPosition;
        float d2=dot(delta,delta),d=sqrt(d2);
        if(d>=light.positionRange.w)return vec3(0);
        L=safeDirection(delta,N);
        float ratio=d/light.positionRange.w;
        float window=1-ratio*ratio*ratio*ratio;
        attenuation=window*window;
        if(light.intensityType.w>2.5) {
            float area=4*length(cross(light.axisU.xyz,light.axisV.xyz));
            float facing=max(dot(-L,light.directionOuter.xyz),0);
            float solid=clamp(area*facing*max(dot(N,L),0)*inversePi/
                              max(d2+area*inversePi,1e-10),0,1);
            return base*light.intensityType.rgb*(attenuation*solid*light.params.z);
        }
        attenuation/=max(max(d,light.params.y)*max(d,light.params.y),1e-12);
        if(light.intensityType.w>1.5) {
            attenuation*=spotConeFalloff(dot(-L,light.directionOuter.xyz),light.directionOuter.w,light.params.x,
                                         light.params.y,d);
        }
    }
    return base*light.intensityType.rgb*
           (max(dot(N,L),0)*attenuation*light.params.z*inversePi);
}
vec3 srgb(vec3 value) {
    return mix(12.92*value,1.055*pow(value,vec3(1/2.4))-.055,
               greaterThan(value,vec3(.0031308)));
}
void main() {
#ifndef OVR_FORWARD_PREVIEW
    reconstructSurface();
#endif
    float alpha=materialAlpha(texcoord,opacityParams,opacityMap);
    vec3 base=max(vertexColor*materialBaseColor(texcoord,textureIndices.x),vec3(0));
    if(surface.z<.5) {
        linearSceneColor=vec4(base,alpha);
        color=vec4(base,alpha);
        return;
    }
    vec3 linear=base;
    if(surface.z>=.5 && lighting.renderControl.x<.5) {
        vec3 N=safeDirection(worldNormal,vec3(0,0,1));
        if(dot(N,lighting.eye.xyz-worldPosition)<0) N=-N;
        linear=base*diffuseDomeRadiance(N);
        linear+=base*(lighting.keyRadiance.rgb*
                     max(dot(N,safeDirection(lighting.keyDirection.xyz,N)),0)+
                     lighting.fillRadiance.rgb*
                     max(dot(N,safeDirection(lighting.fillDirection.xyz,N)),0))*inversePi;
        for(uint i=0;i<clusters.counts.y;++i)
            linear+=previewLight(lights[i],N,base);
        if(clusters.counts.x>clusters.counts.y) {
            ClusterList list=clusterList(clusterIndex(worldPosition,gl_FragCoord.xy,clusters));
            for(uint i=0u;i<list.count;++i) {
                uint index=clusterLightIndex(list,i);
                linear+=previewLight(lights[index],N,base);
            }
        }
        linear+=max(emission.rgb,vec3(0));
    }
    linear=max(linear,vec3(0));
    linearSceneColor=vec4(min(linear,vec3(65504)),alpha);
    vec3 exposure=linear*lighting.display.x;
    if(surface.z>=.5 && lighting.renderControl.x<.5) {
        vec3 N=safeDirection(worldNormal,vec3(0,0,1));
        // The full shader may get most of its light from GI. Its radiance
        // exposure can be tiny, so keep this temporary fill in display space.
        exposure=max(exposure,base*(.35+.25*clamp(N.z*.5+.5,0,1)));
    }
    vec3 mapped=ovrToneCurve(exposure);
    color=vec4(lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):
               srgb(mapped),alpha);
}
