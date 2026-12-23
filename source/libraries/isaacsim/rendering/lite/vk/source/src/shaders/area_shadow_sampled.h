// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_AREA_SHADOW_SAMPLED_H
#define OVR_AREA_SHADOW_SAMPLED_H
// Actual capture origins, not offset rays into a different origin's map.
// A matched illumination ratio modulates the existing analytic light response.
// This fixed spatial quadrature is approximate and shares diffuse visibility
// across material lobes, as does the normal area-shadow consumer.
// Mean positive receiver cosine over a rectangular emitter quarter, retaining
// a constant center distance. For c<=0, integrating max(c+a*x+b*y,0) on
// [-1,1]^2 has only two nonzero cubic terms. The expanded trapezoid branch
// avoids cancellation as the smaller projected axis tends to zero.
float areaShadowQuarterCosine(float c,vec2 projectedAxes) {
    float a=max(projectedAxes.x,projectedAxes.y);
    float b=min(projectedAxes.x,projectedAxes.y);
    if(a<=1e-20)return max(c,0);
    float width=max(a+b-abs(c),0);
    if(width<=0)return max(c,0);
    float clipped=width<=2*b
        ?width*width*width/(24*a*b)
        :(3*width*width-6*width*b+4*b*b)/(12*a);
    // The projected rectangle is symmetric: E[max(c+X,0)] equals
    // c+E[max(-c+X,0)] for c>=0.
    return clipped+max(c,0);
}
vec2 areaShadowSampled(LightRecord light,vec3 position,vec3 N,float resolution) {
    vec2 result=vec2(0);
    for(uint source=0u;source<4u;++source) {
        LightRecord part=light;
        part.positionRange.xyz+=
            light.axisU.xyz*((source&1u)!=0u?.5:-.5)+
            light.axisV.xyz*((source&2u)!=0u?.5:-.5);
        part.axisU.w+=float(source*6u);
        vec3 R=position-part.positionRange.xyz;
        float emitter=max(dot(R,light.directionOuter.xyz),0);
        float receiver=areaShadowQuarterCosine(-dot(R,N),
            .5*vec2(abs(dot(N,light.axisU.xyz)),abs(dot(N,light.axisV.xyz))));
        float distance2=dot(R,R);
        float weight=emitter*receiver/max(distance2*distance2,1e-20);
        if(weight<=0)continue;
        AreaShadowReceiver plane=areaShadowReceiver(part,R,N,resolution,false);
        AreaShadowTap tap=areaShadowTap(part,plane,N,R,resolution);
        // Include a perspective-depth arithmetic margin in addition to the
        // bilinear receiver-plane footprint.
        tap.bias+=4.7683716e-7*(abs(part.params.x)+abs(tap.ndc.z-part.params.x));
        float visible = areaShadowCompare(tap, resolution);
        // A blocked center tap stands for the whole quarter only under a small emitter. Spread 16
        // taps over the quarter at the penumbra of the blocker it found (similar triangles, as the
        // PCSS quadrature): under a 27.5 m quarter an arm 1 m above a table blocks a few of them,
        // as a path tracer shows, not the quarter.
        if (visible < 1 && tap.valid) {
            float distance = dot(R, light.directionOuter.xyz);
            // The nearest blocker around the tap: at a shadow's edge the tap's own texel can hold
            // the receiver's depth, which reads as a contact blocker (no penumbra) and drew the old
            // hard edge as a dark outline.
            float blocker = distance;
            for (uint k = 0u; k < 5u; ++k) {
                float r = .3;
                vec2 o = k == 0u ? vec2(0) : vec2((k & 1u) != 0u ? r : -r, (k & 2u) != 0u ? r : -r);
                AreaShadowTap near =
                    k == 0u ? tap
                            : areaShadowTap(part, plane, N,
                                            R + part.axisU.xyz * o.x + part.axisV.xyz * o.y,
                                            resolution);
                float d = near.valid
                              ? areaBlockerDistance(near, areaShadowRaw(near, resolution), part)
                              : 0;
                if (d > 0) blocker = min(blocker, d);
            }
            if (blocker > 0 && blocker < distance) {
                float penumbra = distance / blocker - 1, spread = 0;
                // Offset taps compare against the receiver plane extrapolated to their texels (as
                // the quadrature's corrected plane), not the receiver's own depth: that
                // self-shadowed the table in texel steps.
                AreaShadowReceiver spreadPlane = areaShadowReceiver(part, R, N, resolution, true);
                for (uint i = 0u; i < 8u; ++i) {
                    vec2 q = (vec2(float(i), float(areaShadowReverse4(i) >> 1u)) + .5) / 4.0 - 1;
                    vec3 ray = R + (part.axisU.xyz * q.x + part.axisV.xyz * q.y) * (.5 * penumbra);
                    AreaShadowTap sampleTap = areaShadowTap(part, spreadPlane, N, ray, resolution);
                    sampleTap.bias +=
                        4.7683716e-7 * (abs(part.params.x) + abs(sampleTap.ndc.z - part.params.x));
                    spread += sampleTap.valid ? areaShadowCompare(sampleTap, resolution) : 1;
                }
                visible = spread / 8;
            }
        }
        result += vec2(visible, 1) * weight;
    }
    return result;
}
#endif
