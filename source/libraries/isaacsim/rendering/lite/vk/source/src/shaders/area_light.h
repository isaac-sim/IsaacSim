// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_AREA_LIGHT_H
#define OVR_AREA_LIGHT_H
// The visibility of a receiver's specular lobe (its reflection) that a backend may estimate, e.g.
// from the camera depth (WebGPU mesh.frag): it scales rectangle specular. 1 by default. Grazing
// reflectance from normal reflectance (pbr.h).
#ifndef PBR_F90
#define PBR_F90(f0) clamp(50.0 * (f0), 0.0 * (f0), 0.0 * (f0) + 1.0)
#endif
#ifndef AREA_SPECULAR_VISIBILITY
#define AREA_SPECULAR_VISIBILITY 1.0
#endif
// LTC model/tables and edge-integral fit: Heitz, Dupuy, Hill and Neubelt,
// "Real-Time Polygonal-Light Shading with Linearly Transformed Cosines",
// SIGGRAPH 2016. Reference license and attribution: docs/licenses/LTC.txt.
#ifdef __METAL_VERSION__
constant bool evaluateAreaLights [[function_constant(1)]];
constant uint profileAreaLobes=7u;
#define AREA_VEC2 float2
#define AREA_VEC3 float3
#define AREA_VEC4 float4
#define AREA_LUT , device const float4* lightingData
#define AREA_PASS , lightingData
#else
layout(constant_id=1) const bool evaluateAreaLights=false;
layout(constant_id=18) const uint profileAreaLobes=7u;
#define AREA_VEC2 vec2
#define AREA_VEC3 vec3
#define AREA_VEC4 vec4
#define AREA_LUT
#define AREA_PASS
#endif
float areaEdge(AREA_VEC3 a,AREA_VEC3 b) {
    float cosine=clamp(dot(a,b),-1.0,1.0),v=abs(cosine);
    AREA_VEC3 edge=cross(a,b);
    // Near antipodal vertices, 1-cosine^2 loses precision and the fit's
    // denominator clamp suppresses a finite horizon arc. Measure the sine
    // from the cross product and retain its orientation instead.
    float numerator=.8543985+(.4965155+.0145206*v)*v;
    float denominator=3.4175940+(4.1616724+v)*v;
    float fit=numerator/denominator;
    // sin(theta)=|a x b| avoids subtracting almost equal values. The original
    // small-angle fit remains; only its negative-cosine complement changes.
    float angle=cosine>0 ? fit : .5*inversesqrt(max(dot(edge,edge),1e-30))-fit;
    return edge.z*angle;
}
struct AreaEmitter {
    AREA_VEC3 center,axisU,axisV;
};
AREA_VEC3 areaProject(AREA_VEC3 point,AREA_VEC3 N,AREA_VEC3 T,AREA_VEC3 B) {
    return AREA_VEC3(dot(T,point),dot(B,point),dot(N,point));
}
AreaEmitter prepareAreaEmitter(AREA_VEC3 center,AREA_VEC3 u,AREA_VEC3 v,AREA_VEC3 N,AREA_VEC3 T) {
    AREA_VEC3 B=cross(N,T);
    AreaEmitter emitter;
    emitter.center=areaProject(center,N,T,B);
    emitter.axisU=areaProject(u,N,T,B);
    emitter.axisV=areaProject(v,N,T,B);
    return emitter;
}
AREA_VEC3 areaTransform(AREA_VEC3 point,AREA_VEC4 inverse) {
    return AREA_VEC3(inverse.x*point.x+inverse.z*point.z,point.y,
                     inverse.y*point.x+inverse.w*point.z);
}
struct AreaPolygon {
    AREA_VEC3 first,last;
    float sum;
    uint count;
};
AreaPolygon areaAppendVertex(AreaPolygon polygon,AREA_VEC3 vertex) {
    vertex*=inversesqrt(max(dot(vertex,vertex),1e-30));
    if(polygon.count>0u) polygon.sum+=areaEdge(polygon.last,vertex);
    else polygon.first=vertex;
    polygon.last=vertex;
    ++polygon.count;
    return polygon;
}
AreaPolygon areaAppendClippedEdge(AreaPolygon polygon,AREA_VEC3 a,AREA_VEC3 b) {
    bool inside=a.z>0, nextInside=b.z>0;
    if(inside) polygon=areaAppendVertex(polygon,a);
    if(inside!=nextInside)
        polygon=areaAppendVertex(polygon,mix(a,b,a.z/(a.z-b.z)));
    return polygon;
}
float areaIntegralProjected(AREA_VEC3 center,AREA_VEC3 u,AREA_VEC3 v) {
    AREA_VEC3 a=center-u-v,b=center+u-v,c=center+u+v,d=center-u+v;
    // The common unclipped rectangle has a fixed four-edge integral. Keep
    // dynamic polygon indexing and horizon intersections out of this path.
    if(a.z>0 && b.z>0 && c.z>0 && d.z>0) {
        a*=inversesqrt(max(dot(a,a),1e-30));
        b*=inversesqrt(max(dot(b,b),1e-30));
        c*=inversesqrt(max(dot(c,c),1e-30));
        d*=inversesqrt(max(dot(d,d),1e-30));
        float sum=areaEdge(a,b);
        sum+=areaEdge(b,c);
        sum+=areaEdge(c,d);
        sum+=areaEdge(d,a);
        return clamp(abs(sum),0.0,1.0);
    }
    // Emit the same hemisphere-clipped vertex sequence directly into the edge
    // integral. Retaining only first/last vertices avoids dynamic polygon
    // indexing, and imposes no fixed array bound on rounded horizon crossings.
    AreaPolygon polygon;
    polygon.first=polygon.last=AREA_VEC3(0);polygon.sum=0;polygon.count=0u;
    polygon=areaAppendClippedEdge(polygon,a,b);
    polygon=areaAppendClippedEdge(polygon,b,c);
    polygon=areaAppendClippedEdge(polygon,c,d);
    polygon=areaAppendClippedEdge(polygon,d,a);
    if(polygon.count<3u) return 0;
    polygon.sum+=areaEdge(polygon.last,polygon.first);
    return clamp(abs(polygon.sum),0.0,1.0);
}
float areaIntegral(AreaEmitter emitter,AREA_VEC4 inverse,bool contributes) {
    if(!contributes)return 0;
    // Projection is shared across material lobes; linearity also lets each
    // lobe transform three emitter vectors instead of four complete corners.
    return areaIntegralProjected(areaTransform(emitter.center,inverse),
                                 areaTransform(emitter.axisU,inverse),
                                 areaTransform(emitter.axisV,inverse));
}
// In LTC space a distant rectangle can be integrated as a small projected
// emitter. Sharp specular transforms may enlarge its footprint, so test both
// equivalent-disk area and the longest transformed half-axis. Keep the exact
// clipped polygon for broad emitters and blend across the distance boundary.
// Return the disk estimate and the weight of the exact polygon. This
// separates classification from integration for batched evaluators.
AREA_VEC2 areaEstimate(AREA_VEC3 center,AREA_VEC3 u,AREA_VEC3 v) {
    float distanceSquared=dot(center,center);
    AREA_VEC3 orientedArea=cross(u,v);
    float areaLength=length(orientedArea);
    float area=4.0*areaLength;
    if(area<=1e-12 || distanceSquared<=1e-12)
        return AREA_VEC2(0,1);
    const float inversePi=0.3183098861837907;
    float radiusSquared=area*inversePi;
    float longestAxisSquared=max(dot(u,u),dot(v,v));
    float angularExtentSquared=max(radiusSquared,0.25*longestAxisSquared)/distanceSquared;
    if(angularExtentSquared>=0.17)
        return AREA_VEC2(0,1);
    float distance=sqrt(distanceSquared);
    float cosine=center.z/distance;
    float angularRadius=sqrt(radiusSquared/(distanceSquared+radiusSquared));
    float horizon=max(cosine,0.0);
    if(cosine>-angularRadius && cosine<angularRadius)
        horizon=(cosine+angularRadius)*(cosine+angularRadius)/
                max(4.0*angularRadius,1e-10);
    float facing=abs(dot(-center,orientedArea))/(distance*max(areaLength,1e-12));
    float estimate=clamp(area*facing*horizon*inversePi/
                         (distanceSquared+radiusSquared),0.0,1.0);
    if(angularExtentSquared<=0.15)return AREA_VEC2(estimate,0);
    float blend=clamp((angularExtentSquared-0.15)/0.02,0.0,1.0);
    blend=blend*blend*(3.0-2.0*blend);
    return AREA_VEC2(estimate,blend);
}
float areaIntegralAdaptive(AreaEmitter emitter,AREA_VEC4 inverse,bool contributes) {
    if(!contributes)return 0;
    AREA_VEC3 center=areaTransform(emitter.center,inverse);
    AREA_VEC3 u=areaTransform(emitter.axisU,inverse);
    AREA_VEC3 v=areaTransform(emitter.axisV,inverse);
    AREA_VEC2 e=areaEstimate(center,u,v);
    if(e.y==0)return e.x;
    float exact=areaIntegralProjected(center,u,v);
    return e.y==1 ? exact : mix(e.x,exact,e.y);
}
// A rectangle's cone limits every emitting point, not its centre (UsdLux;
// HdEmbree and RTX agree): a receiver sees only the part of the rectangle
// within h tan(theta) of its projection onto the light's plane (luxtest rect
// frame 25, a 10 degree cone on a 2 m panel). Clip the rectangle to a square
// of equal area around that projection at the softness band's midpoint angle;
// callers then apply only the focus. state: 0 unclipped, 1 clipped, -1 empty.
// center is the light centre minus the receiver position.
struct AreaConeClip {
    AREA_VEC3 center,u,v;
    float state;
};
AreaConeClip areaConeClip(LightRecord light,AREA_VEC3 center) {
    AreaConeClip clip;
    clip.center=center;clip.u=light.axisU.xyz;clip.v=light.axisV.xyz;clip.state=0;
    if(!(light.shapingCone.x>0.0) || !(light.shapingCone.w>.5))return clip;
    float midAngle=.5*(acos(clamp(light.shapingCone.x,-1.0,1.0))+acos(clamp(light.shapingCone.y,-1.0,1.0)));
    AREA_VEC3 offset=-center;
    float h=dot(offset,light.directionOuter.xyz);
    float uu=dot(clip.u,clip.u),vv=dot(clip.v,clip.v);
    if(!(h>0.0) || !(uu>0.0) || !(vv>0.0) || midAngle>=1.5)return clip;
    float halfSide=.886227*h*tan(midAngle);
    float a=dot(offset,clip.u)/uu,b=dot(offset,clip.v)/vv;
    float ru=halfSide/sqrt(uu),rv=halfSide/sqrt(vv);
    float u0=max(-1.0,a-ru),u1=min(1.0,a+ru),v0=max(-1.0,b-rv),v1=min(1.0,b+rv);
    if(u1<=u0 || v1<=v0){clip.state=-1;return clip;}
    clip.center=center+clip.u*(.5*(u0+u1))+clip.v*(.5*(v0+v1));
    clip.u*=.5*(u1-u0);clip.v*=.5*(v1-v0);
    clip.state=1;
    return clip;
}
#ifndef OVR_AREA_DIFFUSE_ONLY
// Receiver/material terms are invariant across the clustered light list.
// In particular, the LTC tables use only N.V and roughness, not light data.
struct AreaReceiver {
    AREA_VEC3 tangent, f0, diffuseColor, specularColor;
    AREA_VEC4 matrix, coatMatrix;
    float nv, coatColor, coatTransmission;
    // The exact BRDF's inputs, for the ratio estimator (AREA_RATIO_SAMPLES).
    AREA_VEC3 base, energy;
    float roughness;
};
AreaReceiver prepareAreaReceiver(AREA_VEC3 N,AREA_VEC3 V,AREA_VEC3 base,float roughness,
                                float metallic,AREA_VEC3 material,AREA_VEC3 energy AREA_LUT) {
    AreaReceiver receiver;
    float signedNv=dot(N,V);
    receiver.nv=pbrViewCosine(signedNv);
    receiver.f0=mix(AREA_VEC3(.08*material.x),base,metallic);
    receiver.diffuseColor=base*(1-metallic);
    receiver.base = base;
    receiver.energy = energy;
    receiver.roughness = roughness;
    receiver.tangent=receiver.specularColor=AREA_VEC3(0);
    receiver.matrix=receiver.coatMatrix=AREA_VEC4(0);
    receiver.coatColor=0;receiver.coatTransmission=1;
    if(!evaluateAreaLights || profileAreaLobes==0u) return receiver;
    // The LUT uses a supported grazing cosine, but its tangent frame must
    // remain orthogonal to the authored shading normal on either side.
    receiver.tangent=V-N*signedNv;
    if(dot(receiver.tangent,receiver.tangent)<1e-8)
        receiver.tangent=cross(abs(N.z)<.9?AREA_VEC3(0,0,1):AREA_VEC3(0,1,0),N);
    receiver.tangent=normalize(receiver.tangent);
    if((profileAreaLobes&2u)!=0u) {
        receiver.matrix=areaLut(receiver.nv,roughness,0 AREA_PASS);
        AREA_VEC4 amp=areaLut(receiver.nv,roughness,1 AREA_PASS);
        AREA_VEC3 f90 = PBR_F90(receiver.f0);
        receiver.specularColor=(receiver.f0*amp.x+(f90-receiver.f0)*amp.y)*energy;
    }
    if(material.y>0) {
        if((profileAreaLobes&4u)!=0u) {
            receiver.coatMatrix=areaLut(receiver.nv,material.z,0 AREA_PASS);
            AREA_VEC4 coatAmp=areaLut(receiver.nv,material.z,1 AREA_PASS);
            receiver.coatColor=material.y*(.04*coatAmp.x+.96*coatAmp.y);
        }
        receiver.coatTransmission=1-material.y*pbrCoatFresnel(receiver.nv);
    }
    return receiver;
}
#if defined(AREA_RATIO_SAMPLES) && !defined(__METAL_VERSION__)
// Ratio estimator for a rectangle's specular (Heitz, Hill and McGuire, "Combining Analytic Direct
// Illumination and Stochastic Shadows", 2018): the analytic LTC integral times the ratio of the
// exact BRDF's integral to the LTC's, both estimated from AREA_RATIO_SAMPLES directions drawn from
// the LTC distribution and kept where they reach the rectangle. The LTC's fitted lobe misplaces
// energy where only part of the lobe meets a light: a metal floor at a grazing view under a 55 m
// panel, whose mirror direction passes under its edge, took 0.43-0.75x the exact integral. The
// estimate is unbiased up to the ratio's and is exact where the LTC is; without a hit it keeps the
// LTC.
#ifndef AREA_RATIO_SEED
#define AREA_RATIO_SEED 0u
#endif
uint areaRatioHash(uint x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}
AREA_VEC3 areaRatioSpecular(LightRecord light, AREA_VEC3 position, AREA_VEC3 N, AREA_VEC3 V,
                            float metallic, AREA_VEC3 material, AreaReceiver receiver,
                            AREA_VEC3 center, AREA_VEC3 u, AREA_VEC3 v, float analytic,
                            AREA_VEC3 fallback) {
    AREA_VEC4 m =
        receiver.matrix; // inverse LTC matrix: (x, 0, z; 0, 1, 0; y, 0, w), as areaTransform
    float det = m.x * m.w - m.z * m.y;
    if (abs(det) < 1e-12 || analytic <= 0) return fallback;
    AREA_VEC3 T = receiver.tangent, B = cross(N, T), n = light.directionOuter.xyz;
    AREA_VEC3 sum = AREA_VEC3(0);
    uint hits = 0u, seed = areaRatioHash(AREA_RATIO_SEED ^
                                         (floatBitsToUint(light.positionRange.x) * 747796405u));
    // Stratified: one jittered sample per cell of a k x k grid over the sampling square.
    uint k = uint(ceil(sqrt(float(AREA_RATIO_SAMPLES))));
    for (uint i = 0u; i < AREA_RATIO_SAMPLES; ++i) {
        float u1 =
            (float(i % k) + (float(areaRatioHash(seed + 2u * i + 1u) >> 8) + .5) / 16777216.0) /
            float(k);
        float u2 =
            (float(i / k) + (float(areaRatioHash(seed + 2u * i + 2u) >> 8) + .5) / 16777216.0) /
            float(k);
        // A clamped-cosine direction of the LTC's canonical space, carried by M = inverse(Minv).
        float radius = sqrt(u1), phi = 6.283185307179586 * u2;
        AREA_VEC3 o = AREA_VEC3(radius * cos(phi), radius * sin(phi), sqrt(max(1 - u1, 0.0)));
        AREA_VEC3 w =
            normalize(AREA_VEC3(m.w * o.x - m.z * o.z, det * o.y, m.x * o.z - m.y * o.x) / det);
        AREA_VEC3 dir = T * w.x + B * w.y + N * w.z;
        float facing = dot(dir, n);
        if (facing >= 0) continue;
        float t = dot(center - position, n) / facing;
        AREA_VEC3 q = position + dir * t - center;
        if (!(t > 0) || abs(dot(q, u)) > dot(u, u) || abs(dot(q, v)) > dot(v, v)) continue;
        // The LTC's density at w: the cosine at Minv w, times |det Minv| / |Minv w|^3.
        AREA_VEC3 mw = AREA_VEC3(m.x * w.x + m.z * w.z, w.y, m.y * w.x + m.w * w.z);
        float length3 = dot(mw, mw) * length(mw);
        float pdf =
            max(mw.z, 0.0) / (3.141592653589793 * length(mw)) * abs(det) / max(length3, 1e-30);
        if (!(pdf > 0)) continue;
        sum += pbrDirectLobes(dir, N, V, receiver.base, receiver.roughness, metallic, material,
                              receiver.energy)
                   .specular /
               pdf;
        ++hits;
    }
    return hits > 0u ? analytic * sum / float(hits) : fallback;
}
#endif
PbrDirectLobes rectangleLightLobes(LightRecord light,AREA_VEC3 position,AREA_VEC3 N,AREA_VEC3 V,
                                 float metallic,AREA_VEC3 material,AreaReceiver receiver) {
    AREA_VEC3 center=light.positionRange.xyz-position;
    float distance=length(center);
    PbrDirectLobes result; result.diffuse=result.specular=AREA_VEC3(0);
    if(profileAreaLobes==0u)return result;
    if(distance>=light.positionRange.w || dot(-center,light.directionOuter.xyz)<=0)
        return result;
    AREA_VEC3 L=center/max(distance,1e-10),H=safeNormalize(L+V,N);
    AreaConeClip clip=areaConeClip(light,center);
    if(clip.state<0)return result;
    bool coneClipped=clip.state>0;
    AREA_VEC3 emitCenter=clip.center,emitU=clip.u,emitV=clip.v;
    AreaEmitter emitter=prepareAreaEmitter(emitCenter,emitU,emitV,N,receiver.tangent);
    float diffuse=areaIntegralAdaptive(emitter,AREA_VEC4(1,0,0,1),
                               (profileAreaLobes&1u)!=0u && metallic<1 && light.params.z>0);
    float specular=areaIntegralAdaptive(emitter,receiver.matrix,
                               (profileAreaLobes&2u)!=0u && light.params.w>0 && (receiver.f0.x>0 || receiver.f0.y>0 || receiver.f0.z>0));
    // Diffuse base under the dielectric layer (layer_weight.h).
    result.diffuse=receiver.diffuseColor*layerBaseWeight(.08*material.x,PBR_LAYER_NV(receiver.nv))
        *diffuse*light.params.z;
    AREA_VEC3 specularResponse = receiver.specularColor * specular;
#if defined(AREA_RATIO_SAMPLES) && !defined(__METAL_VERSION__)
    // Only lights that subtend a large solid angle (area / distance^2 > 0.25 sr): the LTC's error
    // comes from where a broad light cuts the lobe; a small light's is negligible, and each sample
    // costs a BRDF evaluation.
    if (AREA_RATIO_SAMPLES > 0u && specular > 0 && material.y <= 0 && !coneClipped &&
        4.0 * length(cross(emitU, emitV)) > .25 * dot(emitCenter, emitCenter))
        specularResponse =
            areaRatioSpecular(light, position, N, V, metallic, material, receiver,
                              emitCenter + position, emitU, emitV, specular, specularResponse);
#endif
    result.specular = specularResponse * light.params.w * AREA_SPECULAR_VISIBILITY;
    if(material.y>0) {
        float transmission=receiver.coatTransmission
                           *(1-material.y*pbrCoatFresnel(clamp(dot(N,L),0.0,1.0)));
        float coat=areaIntegralAdaptive(emitter,receiver.coatMatrix,(profileAreaLobes&4u)!=0u && light.params.w>0);
        result.diffuse*=transmission;
        result.specular =
            result.specular * transmission +
            AREA_VEC3(receiver.coatColor * coat * light.params.w * AREA_SPECULAR_VISIBILITY);
    }
    float ratio=distance/light.positionRange.w,window=1-ratio*ratio*ratio*ratio;
    AREA_VEC3 radiance=light.intensityType.rgb*window*window*
        (coneClipped?lightFocus(light,-L):lightShaping(light,-L));
    result.diffuse*=radiance;result.specular*=radiance;
    return result;
}
AREA_VEC3 sceneLight(LightRecord light,AREA_VEC3 position,AREA_VEC3 N,AREA_VEC3 V,
                    AREA_VEC3 base,float roughness,float metallic,AREA_VEC3 material,AREA_VEC3 energy,
                    AreaReceiver receiver) {
    if(evaluateAreaLights && light.intensityType.w>2.5) {
        PbrDirectLobes result=rectangleLightLobes(light,position,N,V,metallic,material,receiver);
        return result.diffuse+result.specular;
    }
    return clusterLight(light,position,N,V,base,roughness,metallic,material,energy);
}
#endif
#undef AREA_VEC2
#undef AREA_VEC3
#undef AREA_VEC4
#undef AREA_LUT
#undef AREA_PASS
#endif
