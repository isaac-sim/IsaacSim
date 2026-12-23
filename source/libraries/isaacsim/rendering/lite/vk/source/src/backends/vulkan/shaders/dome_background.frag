#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
// Camera-visible dome under the finished color pass. The color target was
// cleared with alpha zero, opaque surfaces wrote alpha one and blended ones
// their coverage; the pipeline blends this result with ONE_MINUS_DST_ALPHA,
// so the dome fills the background and shows through transparency without a
// depth test or any scene geometry (Fast Diffuse, scenes with no geometry).
// Camera-visible rectangle lights use the emitter specialization first: a
// depth-tested pass that replaces color and writes their depth, so they
// occlude and are occluded like surfaces and appear in the depth output.
#include "lighting.glsl"
layout(set=1,binding=3) uniform sampler2D textures[];
#include "../../../shaders/cluster.h"
layout(set=0,binding=8,std430) readonly buffer LightData { LightRecord lights[]; };
layout(constant_id=0) const bool emitterPass=false;
// World raster matrix (reversed depth): emitter hit depth. The lighting
// block's matrices may be eye-relative (AO).
layout(push_constant) uniform Extent { mat4 viewProjection; vec2 size; uint lightCount; uint dome; } extent;
layout(location=0) out vec4 color;
const float PI=3.141592653589793;
vec3 srgb(vec3 value) {
    return mix(12.92*value,1.055*pow(value,vec3(1/2.4))-.055,greaterThan(value,vec3(.0031308)));
}
void main() {
    vec2 uv=gl_FragCoord.xy/extent.size;
    // Two depths on the pixel's ray: their difference is the direction for
    // world and eye-relative inverses alike (reversed depth).
    vec4 a=lighting.inverseViewProjection*vec4(uv.x*2-1,1-uv.y*2,.5,1);
    vec4 b=lighting.inverseViewProjection*vec4(uv.x*2-1,1-uv.y*2,.25,1);
    vec3 d=normalize(b.xyz/b.w-a.xyz/a.w);
    float nearest=3.4e38;
    vec3 emitted=vec3(0);
    for(uint i=0u;emitterPass && i<extent.lightCount;++i) {
        LightRecord light=lights[i];
        if(light.shapingAxis.w==0.0 || light.intensityType.w<2.5)continue;
        vec3 n=light.directionOuter.xyz;
        float facing=dot(d,n);
        if(facing>=0.0)continue; // Emitters show their emitting side only.
        float t=dot(light.positionRange.xyz-lighting.eye.xyz,n)/facing;
        if(!(t>0.0) || t>=nearest)continue;
        vec3 q=lighting.eye.xyz+d*t-light.positionRange.xyz;
        vec3 U=light.axisU.xyz,V=light.axisV.xyz;
        float s=dot(q,U)/max(dot(U,U),1e-20),r=dot(q,V)/max(dot(V,V),1e-20);
        if(abs(s)>1.0 || abs(r)>1.0)continue;
        vec3 radiance=light.intensityType.rgb*light.shapingCone.z;
        if(light.shapingAxis.w>0.5) {
            int image=int(light.shapingAxis.w+0.5)-1;
            vec2 uv=vec2(.5-s*.5,.5-r*.5); // Matches the RTX orientation (luxtest visibleRect).
            vec3 texel=max(textureLod(textures[nonuniformEXT(image)],uv,0).rgb,vec3(0));
            // The record carries the texture's mean in its intensity.
            float coarsest=float(textureQueryLevels(textures[nonuniformEXT(image)])-1);
            vec3 mean=max(textureLod(textures[nonuniformEXT(image)],vec2(.5),coarsest).rgb,vec3(1e-6));
            radiance*=texel/mean;
        }
        nearest=t;emitted=radiance;
    }
    if(emitterPass) {
        if(!(nearest<3.4e38))discard;
        vec4 clip=extent.viewProjection*vec4(lighting.eye.xyz+d*nearest,1);
        gl_FragDepth=clamp(clip.z/clip.w,0.0,1.0);
        vec3 mapped=ovrToneCurve(emitted*lighting.display.x);
        color=vec4(lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):srgb(mapped),1);
        return;
    }
    if(extent.dome==0u){color=vec4(0,0,0,1);return;}
    vec3 e=vec3(dot(lighting.environmentRotation[0].xyz,d),
                dot(lighting.environmentRotation[1].xyz,d),
                dot(lighting.environmentRotation[2].xyz,d));
    int index=int(lighting.environmentControl.x);
    vec2 texels=vec2(textureSize(textures[nonuniformEXT(index)],0));
    vec2 st=vec2(atan(e.z,e.x)/(2*PI)+.5,acos(clamp(e.y,-1,1))/PI);
    st.y=clamp(st.y,.5/texels.y,1-.5/texels.y);
    // Lit carries the dome tint in environmentTint; Fast Diffuse (whose
    // environmentTint is its own diffuse fill) in ambient.yzw.
    vec3 tint=lighting.environmentControl.w>.5?lighting.environmentTint.rgb:lighting.ambient.yzw;
    vec3 radiance=max(textureLod(textures[nonuniformEXT(index)],st,0).rgb,vec3(0))*tint;
    vec3 mapped=ovrToneCurve(radiance*lighting.display.x);
    color=vec4(lighting.display.z>0?pow(mapped,vec3(lighting.display.z)):srgb(mapped),1);
}
