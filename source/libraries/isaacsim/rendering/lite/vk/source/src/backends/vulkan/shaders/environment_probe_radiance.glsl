// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Directional incoming radiance on the retained world grid. The current surface
// normal, view, roughness and coating remain in the consumer; this is not a
// cache of a previously shaded camera pixel.
#include "direct_light_signals.glsl"
struct EnvironmentProbeRadiance { vec3 diffuse,specular,coat; };
EnvironmentProbeRadiance environmentProbeRadiance(vec3 N,vec3 V,vec3 geometric,
                                                  float roughness,vec3 material,
                                                  bvec3 needed) {
    EnvironmentProbeRadiance result=EnvironmentProbeRadiance(vec3(0),vec3(0),vec3(0));
    if(!any(needed))return result;
    vec3 spacing=2*field.spacing.xyz/vec3(field.probeCounts.xyz-1u);
    vec3 point=worldPosition-field.origin.xyz+geometric*dot(spacing,abs(geometric));
    vec3 grid=clamp((point+field.spacing.xyz)/(2*field.spacing.xyz),0,1)*vec3(field.probeCounts.xyz-1u);
    vec2 uv=(grid.xy+.5)/float(field.probeCounts.w);
    vec3 R=reflect(-V,N);
    float diffuseBasis[OVR_ENVIRONMENT_PROBE_COEFFICIENTS],specularBasis[OVR_ENVIRONMENT_PROBE_COEFFICIENTS];
    environmentProbeBasis(N,diffuseBasis);environmentProbeBasis(R,specularBasis);
    int band=int(field.probeCounts.w)+OVR_ENVIRONMENT_PROBE_GUARDS;
    float atlasDepth=float(band*OVR_ENVIRONMENT_PROBE_COEFFICIENTS*OVR_ENVIRONMENT_PROBE_SOURCES);
    float specularBand=needed.y?exp(-2*roughness*roughness*1.23370055):0;
    float coatBand=needed.z?exp(-2*material.z*material.z*1.23370055):0;
    for(int k=0;k<OVR_ENVIRONMENT_PROBE_COEFFICIENTS;++k) {
        int degree=k==0?0:k<4?1:2;
        if(needed.x) {
            int begin=k*band;
            vec3 a=textureLod(environmentProbes,vec3(uv,(float(begin)+grid.z+1.5)/atlasDepth),0).rgb;
            float weight=diffuseBasis[k]*(degree==0?1:degree==1?2.0/3:1.0/4);
            weight*=degree==0?1-material.y*(3.0/35):degree==1?1-material.y*(2.0/35):1+material.y/35;
            result.diffuse+=a*weight;
        }
        if(needed.y || needed.z) {
            int begin=(OVR_ENVIRONMENT_PROBE_COEFFICIENTS+k)*band;
            vec3 a=textureLod(environmentProbes,vec3(uv,(float(begin)+grid.z+1.5)/atlasDepth),0).rgb;
            if(needed.y) {
                float weight=degree==0?1:degree==1?specularBand:specularBand*specularBand*specularBand;
                result.specular+=a*(specularBasis[k]*weight);
            }
            if(needed.z) {
                float weight=degree==0?1:degree==1?coatBand:coatBand*coatBand*coatBand;
                result.coat+=a*(specularBasis[k]*weight);
            }
        }
    }
    if(needed.x) {
        vec3 scale=decodeDirectRadiance(texelFetch(environmentProbes,ivec3(1,0,2+int(field.probeCounts.w)),0));
        result.diffuse=max(result.diffuse,vec3(0))*scale;
    }
    if(needed.y || needed.z) {
        int begin=OVR_ENVIRONMENT_PROBE_COEFFICIENTS*band;
        vec3 scale=decodeDirectRadiance(texelFetch(environmentProbes,ivec3(1,0,begin+2+int(field.probeCounts.w)),0));
        // Match the retained SH model's hemisphere support, rather than dimming
        // a rough white conductor merely because the Gaussian extends below N.
        // The hemisphere has only l=0/1 coefficients within our l<=2 basis.
        float nv=clamp(dot(N,V),0,1);
        float specularSupport=.5+.75*specularBand*nv;
        float coatSupport=.5+.75*coatBand*nv;
        result.specular=max(result.specular,vec3(0))*scale/specularSupport;
        result.coat=max(result.coat,vec3(0))*scale/coatSupport;
        if(roughness<=.05 && dot(geometric,R)<=0)result.specular=vec3(0);
        if(material.z<=.05 && dot(geometric,R)<=0)result.coat=vec3(0);
    }
    return result;
}
