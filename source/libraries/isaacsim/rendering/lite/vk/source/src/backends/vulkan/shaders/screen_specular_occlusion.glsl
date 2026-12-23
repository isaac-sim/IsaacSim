// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// mesh.frag's screen-space specular occlusion, after its camera depth (cameraDepth), cluster parameters (clusters),
// lighting block and screen reflection state (screenReflection, screenHitDistance, screenHitWeight).
// Screen-space specular occlusion (OVR_SCREEN_SPECULAR_OCCLUSION), as the WebGPU backend's: a contact term for
// reflections. Four directions of the GGX lobe are traced through the camera depth (binding 2, the SSAO depth) in 6
// jittered, quadratically spaced steps out to 4 world units; a hit within a thickness of the ray blocks (1 - t / 4)^2
// of its quarter of the lobe: a glossy floor darkens toward the base of a table or pallet, as a path
// tracer's does, including the reflections of unshadowed rectangle lights.
layout(constant_id=75) const int screenSpecularOcclusion=0;
float screenSpecularBlocked=0.0;
float screenReflectionVisibility(vec3 P,vec3 N,vec3 V,float roughness) {
    if(screenSpecularOcclusion==0 || lighting.ssao.x<=0.0 || roughness>.9) return 1.0;
    ivec2 size=textureSize(cameraDepth,0);
    vec4 self=clusters.viewProjection*vec4(P,1);
    if(self.w<=0.0) return 1.0;
    vec2 selfNdc=self.xy/self.w;
    // The camera's clip-to-texel convention, from this fragment's own position (the depth shares its pixels).
    vec2 pixel=OVR_PIXEL_COORD.xy;
    float flip=abs((.5-.5*selfNdc.y)*float(size.y)-pixel.y)<abs((.5+.5*selfNdc.y)*float(size.y)-pixel.y)?-1.0:1.0;
    const int rays=4,steps=6;
    const float reach=4.0;
    // Interleaved gradient noise, shifted along the frame serial so that frames step from new offsets.
    vec2 cell=pixel+5.588238*float(uint(lighting.displayControl.y)&63u);
    float jitter=fract(52.9829189*fract(dot(cell,vec2(.06711056,.00583715)))),t=0.0,blocked=0.0;
    // Four directions of the GGX lobe (alpha = roughness^2), stratified over its half-vector distribution (Walter et
    // al. 2007) and rotated per pixel and frame, each marched in 6 steps: a hit blocks (1 - t / 4)^2 of its quarter, so
    // the result follows the fraction of the lobe that blockers cover. The mirror ray alone counted a small blocker (a
    // robot's base, a cube on a table) as covering most of a rough lobe, drawing dark streaks a path tracer's glossy
    // reflection does not show; one random lobe direction per pixel instead left a table top grainy.
    vec3 mirror=reflect(-V,N);
    float alpha=roughness*roughness,nearest=1e30;
    vec3 T=normalize(abs(N.z)<.999?cross(N,vec3(0,0,1)):cross(N,vec3(1,0,0))),Bt=cross(N,T);
    float stratum=fract(52.9829189*fract(dot(cell+vec2(47,17),vec2(.06711056,.00583715))));
    float rotation=fract(52.9829189*fract(dot(cell.yx+vec2(13,71),vec2(.06711056,.00583715))));
    for(int k=0;k<rays;++k) {
        vec3 R=mirror;
        if(alpha>1e-3) {
            float u=(float(k)+stratum)/float(rays),phi=6.2831853*fract(rotation+.618034*float(k));
            float cos2=(1.0-u)/(1.0+(alpha*alpha-1.0)*u),c=sqrt(cos2),s=sqrt(max(1.0-cos2,0.0));
            vec3 sampled=reflect(-V,normalize((T*cos(phi)+Bt*sin(phi))*s+N*c));
            if(dot(sampled,N)>0.0) R=sampled;
        }
        for(int i=0;i<steps;++i) {
            float u=(float(i)+jitter)/float(steps);
            t=max(.02,reach*u*u);
            vec4 clip=clusters.viewProjection*vec4(P+R*t,1);
            if(clip.w<=0.0) break;
            vec3 ndc=clip.xyz/clip.w;
            if(any(greaterThan(abs(ndc.xy),vec2(1.0))) || ndc.z<=0.0) break;
            ivec2 texel=clamp(ivec2(vec2(.5+.5*ndc.x,.5+flip*.5*ndc.y)*vec2(size)),ivec2(0),size-1);
            // The camera depth is reverse-Z; the cluster projection is forward (z = A + B / w, solved from this
            // fragment and the ray point), so the depth surface's view distance is B / (z - A).
            float surfaceZ=1.0-texelFetch(cameraDepth,texel,0).r;
            if(surfaceZ<ndc.z) {
                float selfZ=self.z/self.w;
                float B=(ndc.z-selfZ)/(1.0/clip.w-1.0/self.w),A=ndc.z-B/clip.w;
                float surface=abs(surfaceZ-A)>1e-9?B/(surfaceZ-A):0.0;
                // A depth sample on the receiver's own plane (where the camera ray through the march point meets
                // it) is the receiver, not a blocker: lobe directions near grazing run just above it, where a texel's
                // depth snapped across a sloped plane would read as a hit.
                vec3 eyeToPoint=P+R*t-lighting.eye.xyz;
                float across=dot(eyeToPoint,N);
                float plane=abs(across)>1e-6?clip.w*dot(P-lighting.eye.xyz,N)/across:-1.0;
                bool receiver=plane>0.0 && abs(surface-plane)<.02*surface+.01;
                if(surface>0.0 && !receiver && clip.w-surface<max(.15,.25*t)) {
                    float fade=1.0-t/reach;
                    blocked+=fade*fade/float(rays);
                    nearest=min(nearest,t);
                    break;
                }
            }
        }
    }
    if(nearest<1e30) screenHitDistance=nearest;
    screenSpecularBlocked=blocked;
    screenReflection=mirror;
    screenHitWeight=blocked;
    return 1.0-screenHitWeight;
}
