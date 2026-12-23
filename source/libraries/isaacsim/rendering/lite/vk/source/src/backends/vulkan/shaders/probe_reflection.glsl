// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// DDGI's glossy fallback for the Vulkan and WebGPU mesh shaders: the scene a reflection sees where geometry blocks its
// sky, from the probes' view along it (diffuse_irradiance.glsl's diffuseReflection), in absolute radiance. The sky's
// tint and specular multiplier scale only the sky, so the scene still reflects under a dome of specular 0 or
// intensity 0, or none. Include after environmentPreparedDiffuseIrradiance and environment_lobes.h.
#ifndef OVR_PROBE_REFLECTION_GLSL
#define OVR_PROBE_REFLECTION_GLSL
#ifdef OVR_DIFFUSE_REFLECTION
// The probes' view mixes the sky their escaped rays saw (the fraction .a) with the scene the others hit. Only the
// scene belongs on the blocked part of a lobe: the sky term covers the open part, and the whole view there credited
// bright windows to a dim roof (the robot demo's table top reflected 1.8x RTX's dome light). The probes keep the sky's
// luminance in their view (diffuseReflectionSky); the rest is spread over the blocked directions.
vec3 probeSceneRadiance() {
    float open=diffuseReflection.a;
    float total=dot(diffuseReflection.rgb,vec3(.2126,.7152,.0722));
    float scene=total>0?clamp(1-diffuseReflectionSky/total,0,1):0;
    return diffuseReflection.rgb*scene/max(1-open,.25);
}
#endif
// Without a dome (the fill-light branch) the probes' view holds the open directions' black, so it covers the whole lobe.
vec3 sceneReflection(vec3 N,vec3 V,vec3 base,float roughness,float metallic,vec3 material,float ao,vec4 materialDfg) {
#ifdef OVR_DIFFUSE_REFLECTION
    if(lighting.renderControl.z<=.5)return vec3(0);
    float nv=pbrViewCosine(dot(N,V));
    vec3 f0=mix(vec3(.08*material.x),base,metallic);
    vec4 dfg=environmentDfg(nv,roughness);
    vec3 specular=diffuseReflection.rgb*environmentReflectance(f0,dfg.x,dfg.y)*environmentSpecularOcclusion(nv,ao,roughness);
    if(material.y>0)
        specular*=environmentCoatTransmission(f0,material.y,materialDfg.x,materialDfg.y,materialDfg.z,materialDfg.w)
            *(1-material.y*pbrCoatFresnel(nv));
    return specular;
#else
    return vec3(0);
#endif
}
#endif
