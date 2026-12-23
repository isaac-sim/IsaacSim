// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "ray_visibility.glsl"
float rayVisibility(vec3 point,vec3 normal,vec3 direction) {
    if(dot(normal,direction)<=0) return 0;
    vec3 relative=point-field.origin.xyz;
    float bias=1e-4*max(field.spacing.x,max(field.spacing.y,field.spacing.z));
    return raySegmentVisibility(relative+normal*bias,direction,1e30);
}
// Cosine proposal with balance-heuristic source MIS. Prepared irradiance remains
// authoritative; this estimates only its RGB visibility ratio. Fixed samples
// deliberately isolate spatial estimator error before any temporal reconstruction.
vec3 rayDiffuseVisibility(vec3 point,vec3 N,vec3 geometric,float coat,
                          float sourceVisibility[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES]) {
    uint count=uint(field.clips.w);
#ifdef OVR_SURFACE_TEMPORAL
    if(temporalSamplingValid.x) count=min(count,historyExtentSamples.w);
#endif
    int source=environmentSource(0u);
    bool importance=environmentImportance && any(notEqual(textureSize(textures[nonuniformEXT(source)],0),ivec2(1)));
    vec3 tangent,bitangent;
    if(N.z<-.99999) {tangent=vec3(0,-1,0);bitangent=vec3(-1,0,0);}
    else {
        float a=1/(1+N.z),b=-N.x*N.y*a;
        tangent=vec3(1-N.x*N.x*a,b,-N.x);
        bitangent=vec3(b,1-N.y*N.y*a,-N.y);
    }
    vec3 incident=vec3(0),visible=vec3(0);
    float total=0,visibleWeight=0;
    uint allCount=count+(importance?OVR_ENVIRONMENT_IMPORTANCE_SAMPLES:0u);
    for(uint i=0u;i<allCount;++i) {
        bool lightSample=i>=count;
        vec3 direction;
        float sourcePdf=0;
        if(lightSample) {
            vec4 selected=environmentDirectionSample(0u,i-count);
            direction=selected.xyz; sourcePdf=selected.w;
            if(sourcePdf<=0) continue;
        } else {
            vec2 sampleUv=vec2((float(i)+.5)/float(count),float(bitfieldReverse(i))*2.3283064365386963e-10);
#ifdef OVR_SURFACE_TEMPORAL
            if(temporalSamplingValid.x) sampleUv=fract(sampleUv+temporalRotation());
#endif
            float radius=sqrt(sampleUv.x);
            float phi=2*samplingPi*sampleUv.y;
            direction=tangent*(radius*cos(phi))+bitangent*(radius*sin(phi))+N*sqrt(1-radius*radius);
        }
        float cosine=max(dot(N,direction),0);
        if(cosine<=0) continue;
        float transmission=mix(1,.96*(1-pow(1-cosine,5)),coat);
        float weight=transmission/float(count);
        vec3 radiance=vec3(weight);
        if(importance) {
            vec2 uv=environmentSourceUv(direction);
            if(!lightSample) sourcePdf=environmentSourcePdf(0u,source,uv);
            weight=cosine*transmission/(float(count)*cosine/samplingPi+
                       float(OVR_ENVIRONMENT_IMPORTANCE_SAMPLES)*sourcePdf);
            radiance=weight*(lightSample?environmentRadianceSample(0u,i-count):environmentSourceIncoming(source,uv));
        }
        float visibility=lightSample?sourceVisibility[i-count]:rayVisibility(point,geometric,direction);
        incident+=radiance;visible+=radiance*visibility;
        total+=weight;visibleWeight+=weight*visibility;
    }
    float fallback=total>0?visibleWeight/total:0;
    return vec3(incident.x>1e-20?visible.x/incident.x:fallback,
                incident.y>1e-20?visible.y/incident.y:fallback,
                incident.z>1e-20?visible.z/incident.z:fallback);
}
