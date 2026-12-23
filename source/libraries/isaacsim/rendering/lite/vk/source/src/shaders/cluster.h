// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_CLUSTER_H
#define OVR_CLUSTER_H
#ifdef __METAL_VERSION__
#define CL_VEC2 float2
#define CL_VEC3 float3
#define CL_VEC4 float4
#define CL_UVEC3 uint3
#define CL_UVEC4 uint4
#define CL_MAT4 float4x4
#else
#define CL_VEC2 vec2
#define CL_VEC3 vec3
#define CL_VEC4 vec4
#define CL_UVEC3 uvec3
#define CL_UVEC4 uvec4
#define CL_MAT4 mat4
#endif
struct LightRecord { CL_VEC4 positionRange, intensityType, directionOuter, params, axisU, axisV,
                     shapingFocus, shapingAxis, shapingCone; };
// 32-bit words per record (include/ovr/detail/cluster.h): the light buffer's
// tail (photometry, far field) starts at lightCount * this.
#define OVR_LIGHT_RECORD_WORDS 36u
// UsdLux ShapingAPI about the light's axis for emission toward `fromLight`
// (unit, from the light to the receiver). Focus: an off-axis cosine power,
// tinted by focusTint off-axis (tint + (1 - tint) cos^focus); rectangles may
// also carry a cone (points and spots use the spot cone in the light model).
// UsdLux ShapingAPI cone: 1 - smoothstep over the off-axis ANGLE from
// coneAngle * (1 - softness) to coneAngle (HdEmbree, the UsdLux reference
// implementation, does the same). Cosines are stored; interpolating them
// instead of the angle reshaped every soft cone (luxtest disk_spot).
float coneFalloff(float cosine,float outerCos,float innerCos) {
    float outerAngle=acos(clamp(outerCos,-1.0,1.0)),innerAngle=acos(clamp(innerCos,-1.0,1.0));
    float width=outerAngle-innerAngle;
    if(!(width>1e-6))return cosine>=outerCos?1.0:0.0;
    float s = clamp((outerAngle - acos(clamp(cosine, -1.0, 1.0))) / width, 0.0, 1.0);
    return s * s * (3.0 - 2.0 * s);
}
// A spot cone seen from a receiver at `distance` from a sphere or disk emitter of radius `radius`:
// each point of the emitter sends light through the cone along its own direction, so the cutoff
// spreads over the emitter's angular radius on either side (the smoothstep stands in for the
// emitter's coverage). From the centre alone a small cone of a large emitter cut off hard (luxtest
// sphere and disk, a 60 degree cone of a 0.5 m light 1 m from the floor).
float spotConeFalloff(float cosine, float outerCos, float innerCos, float radius, float distance) {
    float outerAngle = acos(clamp(outerCos, -1.0, 1.0));
    if (!(radius > 0.0) || outerAngle >= 3.1415) return coneFalloff(cosine, outerCos, innerCos);
    float spread = radius < distance ? asin(radius / distance) : 1.5707963;
    float outer = min(outerAngle + spread, 3.14159265),
          inner = max(acos(clamp(innerCos, -1.0, 1.0)) - spread, 0.0);
    float s = clamp((outer - acos(clamp(cosine, -1.0, 1.0))) / max(outer - inner, 1e-6), 0.0, 1.0);
    return s*s*(3.0-2.0*s);
}
CL_VEC3 lightFocus(LightRecord light,CL_VEC3 fromLight) {
    if(!(light.shapingFocus.x>0.0))return CL_VEC3(1.0);
    // |emissionDirection . lightNormal|^focus (UsdLux, HdEmbree): a sphere
    // light's back side focuses toward -axis too.
    float p=pow(abs(dot(fromLight,light.directionOuter.xyz)),light.shapingFocus.x);
    return light.shapingFocus.yzw+(CL_VEC3(1.0)-light.shapingFocus.yzw)*p;
}
CL_VEC3 lightShaping(LightRecord light,CL_VEC3 fromLight) {
    CL_VEC3 factor=lightFocus(light,fromLight);
    if(light.shapingCone.x>-1.0)
        factor*=coneFalloff(dot(fromLight,light.directionOuter.xyz),light.shapingCone.x,light.shapingCone.y);
    return factor;
}
struct ClusterParams {
    CL_MAT4 viewProjection;
    CL_VEC4 depthRow, slice;
    CL_UVEC4 grid, counts;
};
uint clusterSlice(float depth, ClusterParams c) {
    float value=c.slice.w>.5 ? log(max(depth,c.slice.x)/c.slice.x)*c.slice.z
                            : (depth-c.slice.x)*c.slice.z;
    return uint(clamp(floor(value),0.0,float(c.grid.z-1)));
}
uint clusterIndex(CL_VEC3 p,CL_VEC2 pixel,ClusterParams c) {
    CL_UVEC3 cell=CL_UVEC3(CL_VEC2(pixel)/CL_VEC2(c.counts.zw)*CL_VEC2(c.grid.xy),
                         clusterSlice(dot(c.depthRow,CL_VEC4(p,1)),c));
    cell=min(cell,c.grid.xyz-CL_UVEC3(1));
    return (cell.z*c.grid.y+cell.y)*c.grid.x+cell.x;
}
struct ClusterBounds { CL_UVEC3 lo, hi; bool intersects; };
ClusterBounds clusterBounds(LightRecord light,ClusterParams c) {
    ClusterBounds b;
    b.lo=CL_UVEC3(0); b.hi=c.grid.xyz-CL_UVEC3(1); b.intersects=false;
    float radius=light.positionRange.w;
    float depth=dot(c.depthRow,CL_VEC4(light.positionRange.xyz,1));
    // depthRow.xyz has unit length. Expand to absorb projection roundoff.
    float pad=1e-4*max(max(abs(depth),radius),1.0);
    if(depth+radius+pad<c.slice.x || depth-radius-pad>c.slice.y) return b;
    b.lo.z=clusterSlice(depth-radius-pad,c); b.hi.z=clusterSlice(depth+radius+pad,c);
    CL_VEC2 low=CL_VEC2(1e30),high=CL_VEC2(-1e30);
    bool crossesEye=false;
    // Project an enclosing world AABB. Perspective ratios attain their extrema
    // at its corners when all w are positive. Eye-plane intersections must
    // conservatively cover the viewport, including camera-inside-light cases.
    for(uint i=0;i<8;++i) {
        CL_VEC3 offset=CL_VEC3(float(i&1),float((i>>1)&1),float((i>>2)&1))*2.0-1.0;
        CL_VEC4 clip=c.viewProjection*CL_VEC4(light.positionRange.xyz+offset*radius,1);
        if(clip.w<=1e-6) crossesEye=true;
        else { CL_VEC2 xy=clip.xy/clip.w; low=min(low,xy); high=max(high,xy); }
    }
    if(!crossesEye) {
        low-=CL_VEC2(1e-4); high+=CL_VEC2(1e-4);
        if(high.x< -1 || low.x>1 || high.y< -1 || low.y>1) return b;
        CL_VEC2 uvMin=clamp(CL_VEC2(low.x,-high.y)*.5+.5,CL_VEC2(0),CL_VEC2(1));
        CL_VEC2 uvMax=clamp(CL_VEC2(high.x,-low.y)*.5+.5,CL_VEC2(0),CL_VEC2(1));
        b.lo.x=min(uint(uvMin.x*float(c.grid.x)),c.grid.x-1);
        b.lo.y=min(uint(uvMin.y*float(c.grid.y)),c.grid.y-1);
        b.hi.x=min(uint(uvMax.x*float(c.grid.x)),c.grid.x-1);
        b.hi.y=min(uint(uvMax.y*float(c.grid.y)),c.grid.y-1);
    }
    b.intersects=true;
    return b;
}
#ifdef OVR_CLUSTER_SHADING
CL_VEC3 clusterLight(LightRecord light,CL_VEC3 position,CL_VEC3 N,CL_VEC3 V,
                    CL_VEC3 base,float roughness,float metallic,CL_VEC3 material,CL_VEC3 energy) {
    CL_VEC3 L=-light.directionOuter.xyz;
    float attenuation=1;
    if(light.intensityType.w>.5) {
        CL_VEC3 delta=light.positionRange.xyz-position;
        float distance=length(delta);
        if(distance>=light.positionRange.w) return CL_VEC3(0);
        L=distance>1e-10 ? delta/distance : N;
        float ratio=distance/light.positionRange.w;
        float window=1-ratio*ratio*ratio*ratio;
        float clampedDistance=max(distance,light.params.y);
        attenuation=window*window/max(clampedDistance*clampedDistance,1e-12);
        if(light.intensityType.w>1.5) {
            attenuation *=
                spotConeFalloff(dot(-L, light.directionOuter.xyz), light.directionOuter.w,
                                light.params.x, light.params.y, distance);
        }
    }
    CL_VEC3 result=pbrDirect(L,N,V,base,roughness,metallic,material,energy);
    if(light.params.z!=1 || light.params.w!=1)
        result=result*light.params.w+pbrDiffuse(L,N,V,base,metallic,material)*(light.params.z-light.params.w);
    return result*light.intensityType.rgb*attenuation
           *(light.intensityType.w>.5?lightShaping(light,-L):CL_VEC3(1.0));
}
#endif
#undef CL_VEC2
#undef CL_VEC3
#undef CL_VEC4
#undef CL_UVEC3
#undef CL_UVEC4
#undef CL_MAT4
#endif
