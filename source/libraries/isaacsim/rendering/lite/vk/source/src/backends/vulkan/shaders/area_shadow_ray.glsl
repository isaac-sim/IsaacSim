// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Experimental finite-segment area visibility. Keep analytic LTC illumination
// and estimate its geometric diffuse shadow ratio. Specular-specific weighting
// and low-sample reconstruction remain separate qualification requirements.
layout(set=1,binding=3) uniform sampler2D textures[];
layout(constant_id=19) const bool areaSolidAngleProposal=false;
#include "../../../shaders/emitter_sampling.h"
#ifdef OVR_AREA_SHADOW_SOFTWARE
#include "software_visibility.glsl"
#else
#include "ray_visibility.glsl"
#endif
uint shadowRayHash(uint x) {
    x^=x>>16; x*=0x7feb352du; x^=x>>15; x*=0x846ca68bu; return x^(x>>16);
}
// The last areaRayVisibility call's penumbra width (world units) at its receiver, from the blocked samples' blocker
// distances (light extent * blocker distance / (source distance - blocker distance)), weighted as the visibility;
// 0 when no sample was blocked or hit distances are unavailable. Sizes the spatial filter (area_shadow_temporal.comp).
float areaRayPenumbra=0;
// Interleaved gradient noise (Jimenez 2014): a cheap per-pixel pattern whose neighbours differ evenly, which a
// spatial filter averages far better than white noise.
float areaRayGradientNoise(vec2 p) {
    return fract(52.9829189*fract(dot(p,vec2(.06711056,.00583715))));
}
// The ray origin's offset along the receiver normal. Ray scenes are relative to rayOrigin, so only the receiver's
// world-space float position (the prepass) is imprecise, by about an ULP of its largest coordinate: ~4 ULPs clear it.
// It was 2e-6 x the magnitude (17 ULPs, 0.2 units at 100 km), which lifted shadows off their casters' contacts there.
float areaRayBias(vec3 point) {
    return max(1e-6,5e-7*max(max(abs(point.x),abs(point.y)),abs(point.z)));
}
// A rectangle's unshadowed diffuse contribution at a receiver, approximately (point-source form factor from its
// centre, floored for receivers beside broad emitters): the weight that picks one light per pixel and combines the
// traced lights' visibility (OVR_AREA_SHADOW_COMBINED, visibility.comp). 0 where areaRayVisibility returns 1 unseen.
float areaRayWeight(LightRecord light,vec3 point,vec3 N) {
    if(dot(light.intensityType.rgb,vec3(1))<=0)return 0;
    vec3 R=point-light.positionRange.xyz;
    float distance2=dot(R,R),facing=dot(R,light.directionOuter.xyz);
    if(facing<=1e-6 || distance2>=light.positionRange.w*light.positionRange.w)return 0;
    if(dot(N,R)>=abs(dot(N,light.axisU.xyz))+abs(dot(N,light.axisV.xyz)))return 0;
    float area=4*length(cross(light.axisU.xyz,light.axisV.xyz));
    float distance=sqrt(distance2);
    float receiverCosine=max(-dot(N,R)/distance,.1);
    return dot(light.intensityType.rgb,vec3(.2126,.7152,.0722))*area*(facing/distance)*receiverCosine/
           max(distance2,area*.3183099);
}
// Visibility of the emitter point a mirror reflection of the eye (rayEye.xyz) sees, clamped onto the rectangle:
// the specular-weighted ratio for glossy receivers (OVR_AREA_SHADOW_SPECULAR). The diffuse-weighted ratio barely
// drops when a small blocker hides the part of a broad emitter a reflection shows, so highlights leaked through it.
// The last areaRaySpecularVisibility call's filter width (world units): its blocked rays' lobe width at their
// blockers, as areaRayPenumbra is for the diffuse plane; 0 when none was blocked.
float areaRaySpecularPenumbra=0;
// A GGX visible-normal sample (Heitz 2018) about N for the view V, with alpha = roughness squared.
vec3 areaRayGgxHalf(vec3 V,vec3 N,float alpha,vec2 u) {
    vec3 T=normalize(abs(N.z)<.999?cross(vec3(0,0,1),N):cross(vec3(1,0,0),N)),B=cross(N,T);
    vec3 vh=normalize(vec3(alpha*dot(V,T),alpha*dot(V,B),max(dot(V,N),1e-4)));
    float l2=dot(vh.xy,vh.xy);
    vec3 t1=l2>0?vec3(-vh.y,vh.x,0)*inversesqrt(l2):vec3(1,0,0),t2=cross(vh,t1);
    float r=sqrt(u.x),phi=6.2831853*u.y,p1=r*cos(phi),s=.5*(1+vh.z);
    float p2=(1-s)*sqrt(max(1-p1*p1,0))+s*r*sin(phi);
    vec3 nh=p1*t1+p2*t2+sqrt(max(1-p1*p1-p2*p2,0))*vh;
    vec3 h=normalize(vec3(alpha*nh.xy,max(nh.z,0)));
    return T*h.x+B*h.y+N*h.z;
}
// The visibility of the emitter points the eye's reflections see, each clamped onto the rectangle: the specular
// ratio for glossy receivers (OVR_AREA_SHADOW_SPECULAR). The diffuse ratio barely drops when a blocker hides the
// part of a broad emitter a reflection shows, so highlights leaked through it. With the receiver's roughness
// (visibility.comp areaReceiverRoughness, above 0) its samples reflections drawn from the GGX lobe, a new pattern
// each frame; without, the one mirror reflection.
float areaRaySpecularVisibility(LightRecord light,vec3 point,vec3 N,float roughness,uint samples,uvec2 pixel,
                                uint lightIndex) {
    areaRaySpecularPenumbra=0;
    if(dot(light.intensityType.rgb,vec3(1))<=0)return 1;
    vec3 R=point-light.positionRange.xyz;
    if(dot(R,light.directionOuter.xyz)<=1e-6 || dot(R,R)>=light.positionRange.w*light.positionRange.w)return 1;
    vec3 V=normalize(rayEye.xyz-point),mirror=reflect(-V,N);
    float alpha=max(roughness*roughness,1e-4);
    uint frame=floatBitsToUint(rayOrigin.w)&63u;
    vec2 cell=vec2(pixel)+5.588238*float(frame)+vec2(13,29);
    vec2 rotation=fract(vec2(areaRayGradientNoise(cell),areaRayGradientNoise(cell.yx+vec2(71,3)))+
                        float(lightIndex)*vec2(.7548776662,.5698402910));
    if(!(roughness>0))samples=1u;
    vec3 origin=point-rayOrigin.xyz+N*areaRayBias(point);
    float visible=0,penumbra=0,blocked=0,count=0;
    // Lobe samples that miss the emitter carry none of its light: only those reaching it count. When none does, the
    // mirror reflection's point (the last pass) stands in, clamped onto the rectangle.
    for(uint i=0u;i<=samples;++i) {
        vec3 reflected=mirror;
        bool lobe=roughness>0 && i<samples;
        if(i==samples && count>0)break;
        if(roughness<=0 && i==samples)break;
        if(lobe) {
            vec2 u=fract(vec2((float(i)+.5)/float(samples),float(bitfieldReverse(i))*2.3283064365386963e-10)+rotation);
            reflected=reflect(-V,areaRayGgxHalf(V,N,alpha,u));
            if(dot(reflected,N)<=0)continue;
        }
        float along=dot(reflected,light.directionOuter.xyz);
        // The emitter plane along the reflection, or the point nearest the reflected ray when it points away.
        float t=along<-1e-4?dot(light.positionRange.xyz-point,light.directionOuter.xyz)/along:
                            max(dot(light.positionRange.xyz-point,reflected),0);
        vec3 offset=point+reflected*t-light.positionRange.xyz;
        vec2 unclamped=vec2(dot(offset,light.axisU.xyz)/max(dot(light.axisU.xyz,light.axisU.xyz),1e-12),
                            dot(offset,light.axisV.xyz)/max(dot(light.axisV.xyz,light.axisV.xyz),1e-12));
        if(lobe && (along>=-1e-4 || any(greaterThan(abs(unclamped),vec2(1)))))continue;
        vec2 local=clamp(unclamped,-1,1);
        vec3 source=light.positionRange.xyz+light.axisU.xyz*local.x+light.axisV.xyz*local.y;
        count+=1;
        if(dot(N,source-point)<=0) {
            visible+=1;
            continue;
        }
        vec3 direction=(source-rayOrigin.xyz)-origin;
#ifdef OVR_RAY_HIT_DISTANCE
        float hit=raySegmentHit(origin,direction,uintBitsToFloat(0x3f7fffffu));
        float seen=hit<0?rayTransmittance:0;
        if(hit<0)hit=rayBlendedHit;
        if(hit>=0 && seen<1) {
            // The lobe's width where the blocker cuts it, about 2 alpha per unit of distance.
            penumbra+=(1-seen)*2*alpha*hit*length(direction);
            blocked+=1-seen;
        }
#else
        float seen=raySegmentVisibility(origin,direction,uintBitsToFloat(0x3f7fffffu));
#endif
        visible+=seen;
    }
    areaRaySpecularPenumbra=roughness>0 && blocked>0?penumbra/blocked:0;
    return count>0?visible/count:1;
}
// The last environmentRayVisibility call's filter width (world units), as areaRaySpecularPenumbra.
// An unbiased frame's estimate exceeds 1 where a ray finds the sun; the denoiser averages it back.
#define OVR_ENVIRONMENT_RAY_MAXIMUM 4.0
float environmentRayPenumbra=0;
#ifdef OVR_ENVIRONMENT_RAY_RADIANCE
#include "environment_sampling.glsl"
// The glossy source's prepared power table (environment_sampling.comp: per channel, prefix sums along each bin row,
// then over the rows' totals) read at bin resolution. A bin's radiance is its mean, so a ray's weight and a dome
// sample's density agree wherever in the bin each falls.
uvec2 environmentRayBins(int source) {
    return min(uvec2(textureSize(textures[nonuniformEXT(source)],0)),
               uvec2(OVR_ENVIRONMENT_BIN_WIDTH,OVR_ENVIRONMENT_BIN_HEIGHT));
}
float environmentRayBinSolidAngle(uvec2 cell,uvec2 bins) {
    return 6.283185307179586/float(bins.x)*(cos(samplingPi*float(cell.y)/float(bins.y))
                                            -cos(samplingPi*float(cell.y+1u)/float(bins.y)));
}
// The bin's mean radiance toward d, and in w the density (per steradian) of environmentRaySample drawing d.
vec4 environmentRayBin(int source,vec3 d) {
    uvec2 bins=environmentRayBins(source);
    vec2 uv=environmentSourceUv(d);
    uvec2 cell=min(uvec2(vec2(fract(uv.x),clamp(uv.y,0,1))*vec2(bins)),bins-1u);
    uint row=OVR_ENVIRONMENT_SOURCE_STRIDE+cell.y*bins.x;
    vec3 power=environmentSamples[row+cell.x].rgb-(cell.x>0u?environmentSamples[row+cell.x-1u].rgb:vec3(0));
    float omega=environmentRayBinSolidAngle(cell,bins);
    vec3 total=environmentSourceTotal(1u);
    float share=0,channels=0;
    for(int c=0;c<3;++c) if(total[c]>0) {share+=power[c]/total[c];channels+=1;}
    return omega>0?vec4(max(power,vec3(0))/omega,channels>0?share/channels/omega:0):vec4(0);
}
// A dome direction drawn in proportion to one channel's power (chosen by u.z among the nonzero ones), uniform within
// its bin; environmentRayBin(d).w is its density over all channels.
vec3 environmentRaySample(int source,vec3 u) {
    uvec2 bins=environmentRayBins(source);
    vec3 total=environmentSourceTotal(1u);
    uint count=0u;int channels[3];
    for(int c=0;c<3;++c) if(total[c]>0) channels[count++]=c;
    if(count==0u)return vec3(0);
    int channel=channels[min(uint(u.z*float(count)),count-1u)];
    const uint base=OVR_ENVIRONMENT_SOURCE_STRIDE;
    float target=u.x*total[channel];
    uint lo=0u,hi=bins.y-1u;
    while(lo<hi) {uint mid=(lo+hi)/2u;if(target<environmentSamples[base+OVR_ENVIRONMENT_BINS+mid][channel]) hi=mid;else lo=mid+1u;}
    uint by=lo;
    float rowStart=by>0u?environmentSamples[base+OVR_ENVIRONMENT_BINS+by-1u][channel]:0;
    target=(u.y)*(environmentSamples[base+OVR_ENVIRONMENT_BINS+by][channel]-rowStart);
    lo=0u;hi=bins.x-1u;
    while(lo<hi) {uint mid=(lo+hi)/2u;if(target<environmentSamples[base+by*bins.x+mid][channel]) hi=mid;else lo=mid+1u;}
    uint bx=lo;
    float start=bx>0u?environmentSamples[base+by*bins.x+bx-1u][channel]:0;
    float width=environmentSamples[base+by*bins.x+bx][channel]-start;
    // The remainder of the row draw places the direction within the bin, decorrelated for the other axis.
    float fx=width>0?clamp((target-start)/width,0,1):.5,fy=fract(fx*7.31+u.y*13.17+u.z*3.71);
    float phi=6.283185307179586*((float(bx)+fx)/float(bins.x)-.5);
    float cosine=mix(cos(samplingPi*float(by)/float(bins.y)),cos(samplingPi*float(by+1u)/float(bins.y)),fy);
    float sine=sqrt(max(0,1-cosine*cosine));
    return mat3(lighting.environmentRotation[0].xyz,lighting.environmentRotation[1].xyz,
                lighting.environmentRotation[2].xyz)*vec3(sine*cos(phi),cosine,sine*sin(phi));
}
#endif
// The share of a receiver's glossy reflection radiance that arrives from the sky (renderer_state.h
// environmentRayPlane), through the whole scene; blended surfaces pass their transmittance. Rays follow its GGX lobe
// (the mirror direction alone without a roughness), a new pattern each frame, and each counts by the dome's luminance
// toward it, as the depth field's estimate (environment_field.glsl fieldGgxVisibility) weighs its samples. With the
// dome's power table (raySamples bit 24) one more ray goes to a direction drawn afresh from it per pixel and frame,
// combined with the lobe's by the balance heuristic: a low evening sun through a warehouse window is a small part of
// a floor's lobe but most of its sheen, and lobe rays alone found it too rarely (unweighted, the floor took 0.83 of
// the field's sheen and 0.63 of RTX's). Reflections below the surface see none.
#ifdef OVR_ENVIRONMENT_RAY_RADIANCE
// Two uniform numbers per pixel and frame without spatial structure (the PCG3D hash): gradient noise is nearly
// constant along diagonals, so neighbouring pixels there drew the same dome and lobe directions and a low sun's
// shadow through window mullions printed as parallel diagonal stripes across the floor and the table top.
vec2 environmentRayHash(uvec2 pixel,uint frame) {
    uvec3 v=uvec3(pixel,frame)*1664525u+1013904223u;
    v.x+=v.y*v.z;v.y+=v.z*v.x;v.z+=v.x*v.y;
    v^=v>>16u;
    v.x+=v.y*v.z;v.y+=v.z*v.x;v.z+=v.x*v.y;
    return vec2(v.xy>>8u)*(1.0/16777216.0);
}
// Direction i of a lobe estimate of lobeSamples GGX directions then domeSamples drawn from the dome's power table.
vec3 environmentRayDirection(uint i,uint lobeSamples,vec3 V,vec3 N,float alpha,vec2 rotation,int source) {
    if(i>=lobeSamples) {
        float k=float(i-lobeSamples);
        return environmentRaySample(source,vec3(fract(rotation+vec2(.618034,.754878)*(1+k)),
                                                fract(rotation.x*5.13+rotation.y*2.71+.381966*k)));
    }
    vec2 u=fract(vec2((float(i)+.5)/float(lobeSamples),float(bitfieldReverse(i))*2.3283064365386963e-10)+rotation);
    return reflect(-V,areaRayGgxHalf(V,N,alpha,u));
}
// A direction's term in a balance-heuristic estimate of the lobe's reflected luminance (fieldGgxVisibility's
// weights, without Fresnel): G2/G1 times the BRDF density's share of the combined one, by the dome's luminance;
// over the GGX samples alone their mean G2/G1 by luminance.
float environmentRayTerm(vec3 L,vec3 N,vec3 V,float a2,float nv,float lambdaV,uint lobeSamples,uint domeSamples,
                         int source) {
    float nl=dot(L,N);
    if(nl<=0)return 0;
    float lambdaL=.5*(sqrt(1+a2*(1/(nl*nl)-1))-1);
    float weight=(1+lambdaV)/(1+lambdaV+lambdaL);
    vec4 bin=domeSamples>0u?environmentRayBin(source,L):vec4(environmentSourceIncoming(source,environmentSourceUv(L)),0);
    weight*=dot(bin.rgb,vec3(.2126,.7152,.0722));
    if(domeSamples==0u)return weight/float(lobeSamples);
    float nh=clamp(dot(N,normalize(V+L)),0,1),denominator=1+(a2-1)*nh*nh;
    float brdfPdf=a2/(samplingPi*denominator*denominator)/(4*nv*(1+lambdaV));
    return weight*brdfPdf/(float(lobeSamples)*brdfPdf+float(domeSamples)*bin.w);
}
// Lobe and dome directions for the unshadowed estimate (environmentRayVisibility): no rays, only the dome's table.
#define OVR_ENVIRONMENT_OPEN_LOBE_SAMPLES 16u
#define OVR_ENVIRONMENT_OPEN_DOME_SAMPLES 4u
#endif
float environmentRayVisibility(vec3 point,vec3 N,float roughness,uint samples,uvec2 pixel) {
    environmentRayPenumbra=0;
    vec3 V=normalize(rayEye.xyz-point),mirror=reflect(-V,N);
    float alpha=max(roughness*roughness,1e-4),a2=alpha*alpha,nv=max(dot(N,V),1e-5);
    float lambdaV=.5*(sqrt(1+a2*(1/(nv*nv)-1))-1);
    uint frame=floatBitsToUint(rayOrigin.w)&63u;
    vec2 cell=vec2(pixel)+5.588238*float(frame)+vec2(37,11);
    vec2 rotation=fract(vec2(areaRayGradientNoise(cell),areaRayGradientNoise(cell.yx+vec2(19,53))));
    if(!(roughness>0))samples=1u;
    uint lights=0u;
    bool weighted=false;
#ifdef OVR_ENVIRONMENT_RAY_RADIANCE
    rotation=environmentRayHash(pixel,floatBitsToUint(rayOrigin.w));
#endif
#ifdef OVR_ENVIRONMENT_RAY_RADIANCE
    int source=environmentSource(1u);
    weighted=lighting.environmentControl.w>.5 && samples>1u;
    if(weighted && (raySamples&0x01000000u)!=0u && any(notEqual(textureSize(textures[nonuniformEXT(source)],0),ivec2(1))))
        lights=1u;
#endif
    const float reach=1e4;
    vec3 origin=point-rayOrigin.xyz+N*areaRayBias(point);
    float visible=0,count=0,penumbra=0,blocked=0;
    for(uint i=0u;i<samples+lights;++i) {
        vec3 L=mirror;
        float weight=1;
#ifdef OVR_ENVIRONMENT_RAY_RADIANCE
        if(weighted) {
            L=environmentRayDirection(i,samples,V,N,alpha,rotation,source);
            weight=environmentRayTerm(L,N,V,a2,nv,lambdaV,samples,lights,source);
        } else
#endif
        if(roughness>0)
            L=reflect(-V,areaRayGgxHalf(V,N,alpha,fract(vec2((float(i)+.5)/float(samples),
                                                              float(bitfieldReverse(i))*2.3283064365386963e-10)+rotation)));
        if(!(weight>0) || dot(L,N)<=0)continue;
        count+=weight;
#ifdef OVR_RAY_HIT_DISTANCE
        float hit=raySegmentHit(origin,L*reach,uintBitsToFloat(0x3f7fffffu));
        float seen=hit<0?rayTransmittance:0;
        if(hit<0)hit=rayBlendedHit;
        if(hit>=0 && seen<1) {
            penumbra+=(1-seen)*2*alpha*hit*reach;
            blocked+=1-seen;
        }
#else
        float seen=raySegmentVisibility(origin,L*reach,uintBitsToFloat(0x3f7fffffu));
#endif
        visible+=seen*weight;
    }
    environmentRayPenumbra=blocked>0?penumbra/blocked:0;
#ifdef OVR_ENVIRONMENT_RAY_RADIANCE
    // Dividing by the traced directions' own sum biased a few rays low (the robot demo's floor took 0.0244 of RTX's
    // 0.0327 at 4+1 rays, 0.0300 at 16+4): the shadowed estimate keeps its traced terms, and the open one is drawn
    // afresh from many more directions, which need no rays.
    if(weighted) {
        uint dome=lights>0u?OVR_ENVIRONMENT_OPEN_DOME_SAMPLES:0u;
        vec2 shifted=fract(rotation+vec2(.5698403,.3141593));
        float open=0;
        for(uint i=0u;i<OVR_ENVIRONMENT_OPEN_LOBE_SAMPLES+dome;++i) {
            vec3 L=environmentRayDirection(i,OVR_ENVIRONMENT_OPEN_LOBE_SAMPLES,V,N,alpha,shifted,source);
            open+=environmentRayTerm(L,N,V,a2,nv,lambdaV,OVR_ENVIRONMENT_OPEN_LOBE_SAMPLES,dome,source);
        }
        return open>0?min(visible/open,OVR_ENVIRONMENT_RAY_MAXIMUM):0;
    }
#endif
    return count>0?visible/count:0;
}
// A shadowed sphere, spot or distant light's visibility from one ray (OVR_AREA_SHADOW_SPHERES / _SUN; record slot
// negated in shapingCone.w), with areaRayPenumbra from the emitter's extent. Spheres and spots (radius params.y; a
// shaped disk is a spot) send it to a point of the disc they present to the receiver; a distant light to a direction
// in its cone (tan of its half angle params.y), to a point far beyond any scene.
float pointRayVisibility(LightRecord light,vec3 point,vec3 N,uvec2 pixel,uint lightIndex) {
    areaRayPenumbra=0;
    if(dot(light.intensityType.rgb,vec3(1))<=0)return 1;
    bool distant=light.intensityType.w<.5;
    vec3 toLight=distant?-light.directionOuter.xyz:light.positionRange.xyz-point;
    float distance=length(toLight);
    if(!(distance>0) || (!distant && distance>=light.positionRange.w))return 1;
    vec3 w=toLight/distance;
    // Disc radius over its distance: the tangent of the emitter's angular radius.
    float extent=distant?max(light.params.y,0):max(light.params.y,1e-4)/distance;
    if(!distant && extent>=1)return 1;
    // Facing away from the whole emitter: unlit, so 0, not 1. Its shading ignores it, but the denoiser's spatial filter
    // averages it into neighbours on nearly the same plane, and 1 there lit the floor along a wall's foot.
    if(dot(N,w)<=-extent)return 0;
    vec3 t=normalize(abs(w.z)<.9?cross(w,vec3(0,0,1)):cross(w,vec3(1,0,0))),b=cross(w,t);
    // One fixed pattern every frame: the denoiser keeps no history for these planes (area_shadow_temporal.comp), so
    // a pattern shifted each frame would only add flicker.
    vec2 cell=vec2(pixel);
    vec2 xi=fract(vec2(areaRayGradientNoise(cell),areaRayGradientNoise(cell.yx+vec2(47,17)))+
                  float(lightIndex)*vec2(.7548776662,.5698402910));
    float r=extent*sqrt(xi.x),phi=6.2831853*xi.y;
    // The sampled emitter point, relative to the receiver.
    float span=distant?1e5:distance;
    vec3 target=(w+(t*cos(phi)+b*sin(phi))*r)*span;
    if(dot(N,target)<=0)return 1;
    vec3 origin=point-rayOrigin.xyz+N*areaRayBias(point);
    vec3 direction=point+target-rayOrigin.xyz-origin;
#ifdef OVR_RAY_HIT_DISTANCE
    float hit=raySegmentHit(origin,direction,uintBitsToFloat(0x3f7fffffu));
    // Clear of opaque blockers: the blended surfaces' transmittance, its penumbra sized from the nearest of them.
    float visible=hit<0?rayTransmittance:0;
    if(hit<0)hit=rayBlendedHit;
    if(hit<0)return 1;
    float segment=length(direction),blocker=hit*segment;
    // Penumbra width at the receiver: the emitter's angular diameter seen from the blocker, over its distance.
    areaRayPenumbra=distant?2*extent*blocker:2*extent*distance*blocker/max(segment-blocker,1e-3*segment);
    return visible;
#else
    return raySegmentVisibility(origin,direction,uintBitsToFloat(0x3f7fffffu));
#endif
}
float areaRayVisibility(LightRecord light,vec3 point,vec3 N,uvec2 pixel,uint lightIndex) {
    areaRayPenumbra=0;
    if(dot(light.intensityType.rgb,vec3(1))<=0)return 1;
    vec3 R=point-light.positionRange.xyz;
    float receiver=dot(R,light.directionOuter.xyz);
    if(receiver<=1e-6 || dot(R,R)>=light.positionRange.w*light.positionRange.w)return 1;
    if(dot(N,R)>=abs(dot(N,light.axisU.xyz))+abs(dot(N,light.axisV.xyz)))return 1;
#ifdef OVR_PROFILE_AREA_SHADOWS
    shadowSampleEvent(1u); // Receiver has potential illuminating source support.
#endif
    // rayOrigin.w carries the frame serial's bits: a new sample pattern each frame, so jittered or
    // accumulated frames average independent samples instead of repeating one per-pixel pattern. Interleaved
    // gradient noise, shifted along it each frame and offset per light by the R2 sequence, spreads the pattern's
    // error to high spatial frequencies that the spatial filter removes.
    uint frame=floatBitsToUint(rayOrigin.w)&63u;
    vec2 cell=vec2(pixel)+5.588238*float(frame);
    vec2 rotation=fract(vec2(areaRayGradientNoise(cell),areaRayGradientNoise(cell.yx+vec2(47,17)))+
                        float(lightIndex)*vec2(.7548776662,.5698402910));
    uint sampleCount=raySamples&0xffffu;
    float lightExtent=2*max(length(light.axisU.xyz),length(light.axisV.xyz));
    float blockedWeight=0,penumbra=0;
    // Initial numeric guard, independent of the scene's total bounds. This
    // prototype still needs triangle reconstruction error bounds at large
    // translations and extreme scales before production qualification.
    vec3 relative=point-rayOrigin.xyz;
    float bias=areaRayBias(point);
    vec3 origin=relative+N*bias;
    float weighted=0,total=0;
    EmitterProposal proposal;
    if(areaSolidAngleProposal)
        proposal=prepareEmitterProposal(light.positionRange.xyz-point,light.axisU.xyz,light.axisV.xyz,N);
    for(uint i=0u;i<sampleCount;++i) {
        vec2 uv=fract(vec2((float(i)+.5)/float(sampleCount),float(bitfieldReverse(i))*2.3283064365386963e-10)+rotation);
        vec3 source=light.positionRange.xyz+light.axisU.xyz*(2*uv.x-1)+light.axisV.xyz*(2*uv.y-1);
        vec3 incident=source-point;
        if(areaSolidAngleProposal && proposal.count>0u)
            incident=sampleEmitterPoint(proposal,uv);
        float cosine=max(dot(N,incident),0);
        if(cosine<=0) {
#ifdef OVR_PROFILE_AREA_SHADOWS
            shadowSampleEvent(2u);
#endif
            continue;
        }
        float distance2=dot(incident,incident);
        float weight=cosine*receiver/max(distance2*distance2,1e-20);
        if(areaSolidAngleProposal && proposal.count>0u && proposal.solidAngle)
            weight=cosine*inversesqrt(distance2);
        // Unnormalized direction makes t=1 the emitter. Geometry beyond the
        // source must not occlude this connection; exclude its endpoint too.
        vec3 direction=(source-rayOrigin.xyz)-origin;
        if(areaSolidAngleProposal && proposal.count>0u)
            direction=relative+incident-origin;
#ifdef OVR_PROFILE_AREA_SHADOWS
        shadowSampleEvent(3u); // Actual finite geometric connection.
#endif
#ifdef OVR_RAY_HIT_DISTANCE
        float hit=raySegmentHit(origin,direction,uintBitsToFloat(0x3f7fffffu));
        // Clear of opaque blockers: the blended surfaces' transmittance, weighing the nearest one's penumbra by
        // what it blocks.
        float visible=hit<0?rayTransmittance:0;
        if(hit<0)hit=rayBlendedHit;
        if(hit>=0 && visible<1) {
            float span=length(direction),blocker=hit*span;
            penumbra+=weight*(1-visible)*lightExtent*blocker/max(span-blocker,1e-3*span);
            blockedWeight+=weight*(1-visible);
        }
#else
        float visible=raySegmentVisibility(origin,direction,uintBitsToFloat(0x3f7fffffu));
#endif
        weighted+=weight*visible; total+=weight;
    }
#ifdef OVR_PROFILE_AREA_SHADOWS
    if(!(total>0))shadowSampleEvent(11u);
#endif
    areaRayPenumbra=blockedWeight>0?penumbra/blockedWeight:0;
    return total>0?clamp(weighted/total,0,1):1;
}
