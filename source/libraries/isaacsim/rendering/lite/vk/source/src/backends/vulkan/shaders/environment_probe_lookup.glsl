// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment_probe_basis.glsl"
#include "environment_plane_moments.glsl"
layout(set=2,binding=7) uniform sampler3D environmentProbes;
vec3 environmentProbeRatio(vec3 visible,vec3 incident) {
    visible=max(visible,vec3(0));incident=max(incident,vec3(0));
    return clamp(vec3(incident.x>1e-8?visible.x/incident.x:1,
                      incident.y>1e-8?visible.y/incident.y:1,
                      incident.z>1e-8?visible.z/incident.z:1),0,1);
}
// Zonal weights of a glossy lobe for this low-order field: a spherical Gaussian about the GGX lobe's dominant
// direction, Lambda_l = exp(-l(l+1)/(2 lambda)), with the reflected lobe's sharpness lambda = 1/(2 alpha^2). The
// clamp keeps rough lobes at the clamped cosine's width (lambda 2.47: Lambda_1 = 2/3) and bounds the ringing of
// sharp lobes in nine coefficients. Visible and incident radiance share the kernel, so their ratio is the lobe's
// visibility: a glossy reflection toward a wall no longer takes the receiver hemisphere's open sky.
vec3 environmentProbeLobe(vec3 N,vec3 V,float roughness) {
    vec3 R=reflect(-V,N);
    float r=clamp(roughness,0,1);
    return normalize(mix(N,R,(1-r)*(sqrt(1-r)+r)));
}
vec2 environmentProbeZonal(float roughness) {
    float alpha=max(roughness*roughness,1e-3);
    float lambda=clamp(.5/(alpha*alpha),2.47,8.0);
    return vec2(exp(-1/lambda),exp(-3/lambda));
}
EnvironmentVisibilitySignals environmentProbeEvaluate(vec3 N,vec3 V,vec3 geometric,float roughness,vec3 material,bvec3 needed) {
    EnvironmentVisibilitySignals result=EnvironmentVisibilitySignals(vec3(1),vec3(1),vec3(1));
    if(!any(needed))return result;
    vec3 spacing=2*field.spacing.xyz/vec3(field.probeCounts.xyz-1u);
    // Keep the trilinear footprint in the receiver's visible half-space,
    // including when a surface coincides with a grid node. The projected
    // footprint bound also covers tilted normals. This remains an approximate
    // offset: it does not certify that another surface is absent in the gap.
    vec3 point=worldPosition-field.origin.xyz+geometric*dot(spacing,abs(geometric));
    vec3 grid=clamp((point+field.spacing.xyz)/(2*field.spacing.xyz),0,1)*vec3(field.probeCounts.xyz-1u);
    vec2 uv=(grid.xy+.5)/float(field.probeCounts.w);
    vec3 R=reflect(-V,N);
    float diffuseBasis[OVR_ENVIRONMENT_PROBE_COEFFICIENTS],specularBasis[OVR_ENVIRONMENT_PROBE_COEFFICIENTS],
          coatBasis[OVR_ENVIRONMENT_PROBE_COEFFICIENTS];
    environmentProbeBasis(N,diffuseBasis);
    environmentProbeBasis(environmentProbeLobe(N,V,roughness),specularBasis);
    environmentProbeBasis(environmentProbeLobe(N,V,material.z),coatBasis);
    vec2 specularZonal=environmentProbeZonal(roughness),coatZonal=environmentProbeZonal(material.z);
    int band=int(field.probeCounts.w)+OVR_ENVIRONMENT_PROBE_GUARDS;
    float atlasDepth=float(band*OVR_ENVIRONMENT_PROBE_COEFFICIENTS*OVR_ENVIRONMENT_PROBE_SOURCES);
    vec3 dv=vec3(0),di=vec3(0),sv=vec3(0),si=vec3(0),cv=vec3(0),ci=vec3(0);
    for(int k=0;k<OVR_ENVIRONMENT_PROBE_COEFFICIENTS;++k) {
        int degree=k==0?0:k<4?1:2;
        if(needed.x) {
            int begin=k*band;
            vec3 a=textureLod(environmentProbes,vec3(uv,(float(begin)+grid.z+1.5)/atlasDepth),0).rgb;
            vec3 b=texelFetch(environmentProbes,ivec3(0,0,begin+2+int(field.probeCounts.w)),0).rgb;
            float weight=diffuseBasis[k]*(degree==0?samplingPi:degree==1?2*samplingPi/3:samplingPi/4);
            weight*=degree==0?1-material.y*(3.0/35):degree==1?1-material.y*(2.0/35):1+material.y/35;
            dv+=a*weight;di+=b*weight;
        }
        if(needed.y || needed.z) {
            int begin=(OVR_ENVIRONMENT_PROBE_COEFFICIENTS+k)*band;
            vec3 a=textureLod(environmentProbes,vec3(uv,(float(begin)+grid.z+1.5)/atlasDepth),0).rgb;
            vec3 b=texelFetch(environmentProbes,ivec3(0,0,begin+2+int(field.probeCounts.w)),0).rgb;
            // The prepared GGX source keeps the reflection's radiance; this
            // field supplies only the lobe's visible fraction.
            float weight=samplingPi*specularBasis[k]*(degree==0?1:degree==1?specularZonal.x:specularZonal.y);
            sv+=a*weight;si+=b*weight;
            weight=samplingPi*coatBasis[k]*(degree==0?1:degree==1?coatZonal.x:coatZonal.y);
            cv+=a*weight;ci+=b*weight;
        }
    }
    if(needed.x)result.diffuse=environmentProbeRatio(dv,di);
    if(needed.y)result.specular=(roughness<=.05 && dot(geometric,R)<=0)?vec3(0):environmentProbeRatio(sv,si);
    if(needed.z)result.coat=(material.z<=.05 && dot(geometric,R)<=0)?vec3(0):environmentProbeRatio(cv,ci);
    return result;
}
