// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Keep lobe visibility separate from prepared radiance and BRDF energy. These
// are RGB ratios, not scalar AO, hit distance, or temporally accumulated light.
struct EnvironmentVisibilitySignals { vec3 diffuse,specular,coat; };
#ifdef OVR_ENVIRONMENT_PROBES
#include "environment_probe_lookup.glsl"
// Below this roughness the probes' low-order field is too wide for the specular lobe (evaluateEnvironmentVisibility).
#define OVR_ENVIRONMENT_PROBE_GLOSSY_ROUGHNESS .5
#ifdef OVR_SOFTWARE_SKY
#include "sky_visibility.glsl"
#endif
#ifdef OVR_ENVIRONMENT_PROBE_RADIANCE
#include "environment_probe_radiance.glsl"
#endif
#endif
bvec3 environmentVisibilityNeeded(float metallic,vec3 reflectance,vec3 material) {
    return bvec3(environmentVisibility && (profileEnvironmentLobes&1u)!=0u && metallic<1 && lighting.environmentLobes.x>0,
                 environmentVisibility && (profileEnvironmentLobes&2u)!=0u && lighting.environmentLobes.y>0 && any(greaterThan(reflectance,vec3(0))),
                 environmentVisibility && (profileEnvironmentLobes&4u)!=0u && material.y>0 && lighting.environmentLobes.y>0);
}
EnvironmentVisibilitySignals evaluateEnvironmentVisibility(vec3 N,vec3 V,vec3 geometric,float roughness,vec3 f0,vec3 material,bvec3 needed) {
#ifdef OVR_ENVIRONMENT_PROBES
    if(environmentPlaneMoments) {
        EnvironmentVisibilitySignals result=environmentProbeEvaluate(N,V,geometric,roughness,material,bvec3(needed.x,false,false));
        if(needed.y)result.specular=vec3(environmentMomentVisibility(worldPosition,N,V,geometric,roughness));
        if(needed.z)result.coat=vec3(environmentMomentVisibility(worldPosition,N,V,geometric,material.z));
        return result;
    }
    // Nine coefficients cannot hold a glossy lobe's visibility: a table reflecting a far wall at 20 degrees took
    // the open sky of the skylights above it (warehouse: 0.019 of sky against RTX's 0.001). Glossy lobes march the
    // field's depth views instead, as without probes; rough lobes and diffuse keep the probes.
    float baseThreshold=OVR_ENVIRONMENT_PROBE_GLOSSY_ROUGHNESS;
#if defined(OVR_DIFFUSE_IRRADIANCE) && !defined(OVR_DIFFUSE_FIELD_WRITE) && !defined(OVR_DIFFUSE_VISIBILITY_MASK)
    // Under constant incident radiance, approximate the base lobe's visibility
    // from the probe field. Preserve directional sources, mirrors and traced planes.
    if(diffuseConnectivity==6u && needed.y && lighting.displayControl.z<.5) {
        int source=environmentSource(1u);
        if(source>=0 && all(equal(textureSize(textures[nonuniformEXT(source)],0),ivec2(1))))
            baseThreshold=.2;
    }
#endif
    bvec2 glossy=bvec2(needed.y && roughness<baseThreshold,
                       needed.z && material.z<OVR_ENVIRONMENT_PROBE_GLOSSY_ROUGHNESS);
    EnvironmentVisibilitySignals result=environmentProbeEvaluate(N,V,geometric,roughness,material,
        bvec3(needed.x,needed.y && !glossy.x,needed.z && !glossy.y));
    // The base lobe reads the traced environment plane where this frame has one (area_specular_ratio.glsl).
    float traced=-1;
#ifdef OVR_ENVIRONMENT_RAY_PLANE
    if(glossy.x)traced=environmentRayPlaneVisibility();
#endif
    bvec2 marched=bvec2(glossy.x && traced<0,glossy.y);
    if(any(marched)) {
        float diffuseSources[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES],specularSources[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES];
        fieldSourceVisibility(worldPosition,N,geometric,false,(marched.x && roughness>.05) || (marched.y && material.z>.05),
            diffuseSources,specularSources);
        if(marched.x) result.specular=fieldGgxVisibility(worldPosition,N,V,geometric,roughness,f0,material.y,specularSources);
        if(marched.y) result.coat=fieldGgxVisibility(worldPosition,N,V,geometric,material.z,vec3(.04),0,specularSources);
    }
    if(traced>=0)result.specular=vec3(traced);
#ifdef OVR_SOFTWARE_SKY
    if(needed.x)result.diffuse=vec3(skyDiffuseVisibility(worldPosition));
#endif
    return result;
#else
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    ++environmentTraversal[0];
    environmentTraversal[1]+=uint(needed.x);
    environmentTraversal[2]+=uint(needed.y);
    environmentTraversal[3]+=uint(needed.z);
#endif
    EnvironmentVisibilitySignals result=EnvironmentVisibilitySignals(vec3(1),vec3(1),vec3(1));
    // The base lobe reads the traced environment plane where this frame has one (area_specular_ratio.glsl).
    float traced=-1;
#ifdef OVR_ENVIRONMENT_RAY_PLANE
    if(needed.y)traced=environmentRayPlaneVisibility();
#endif
    float diffuseSources[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES],specularSources[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES];
    fieldSourceVisibility(worldPosition,N,geometric,needed.x,
        (needed.y && traced<0 && roughness>.05) || (needed.z && material.z>.05),diffuseSources,specularSources);
#ifdef OVR_SURFACE_TEMPORAL
    temporalLobe=0u;
#endif
    if(needed.x) result.diffuse=fieldDiffuseVisibility(worldPosition,N,geometric,material.y,diffuseSources);
#ifdef OVR_SURFACE_TEMPORAL
    temporalLobe=1u;
#endif
    if(needed.y) result.specular=traced>=0?vec3(traced):
        fieldGgxVisibility(worldPosition,N,V,geometric,roughness,f0,material.y,specularSources);
#ifdef OVR_SURFACE_TEMPORAL
    temporalLobe=2u;
#endif
    if(needed.z) result.coat=fieldGgxVisibility(worldPosition,N,V,geometric,material.z,vec3(.04),0,specularSources);
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    environmentTraversalReport();
#endif
    return result;
#endif
}
