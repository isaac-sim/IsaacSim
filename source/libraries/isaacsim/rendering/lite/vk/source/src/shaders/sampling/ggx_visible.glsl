// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_GGX_VISIBLE_GLSL
#define OVR_GGX_VISIBLE_GLSL
// Local shading frame: view.z > 0, unit view, isotropic alpha = roughness^2 > 0,
// samplePoint in [0,1)^2. Directions below the surface have zero estimator
// weight, including boundary proposals perturbed by antipodal cancellation.
// Uniformly sample the spherical cap visible to the stretched view and map
// its halfway normal back to the GGX ellipsoid. See Dupuy/Benyoub (2023),
// https://arxiv.org/abs/2306.05044 and Heitz, JCGT 7(4), 2018.
vec3 ggxVisibleNormal(vec3 view,float alpha,vec2 samplePoint) {
    vec3 stretched=normalize(vec3(alpha*view.xy,view.z));
    float z=(1-samplePoint.y)*(1+stretched.z)-stretched.z;
    float radial=sqrt(max(0,1-z*z));
    float phi=6.283185307179586*samplePoint.x;
    vec3 cap=vec3(radial*cos(phi),radial*sin(phi),z);
    vec3 halfway=cap+stretched;
    return normalize(vec3(alpha*halfway.xy,max(0,halfway.z)));
}
// The correlated Smith BRDF / visible-normal PDF, before Fresnel. Finite at
// grazing incidence and zero for reflected directions below the horizon.
float ggxVisibleWeight(float nv,float nl,float alpha) {
    if(nv<=0 || nl<=0)return 0;
    float a2=alpha*alpha;
    float v=sqrt(nv*nv*(1-a2)+a2),l=sqrt(nl*nl*(1-a2)+a2);
    return nl*(nv+v)/max(nl*v+nv*l,1e-20);
}
#endif
