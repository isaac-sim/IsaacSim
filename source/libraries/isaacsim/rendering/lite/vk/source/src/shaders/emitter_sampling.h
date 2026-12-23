// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_EMITTER_SAMPLING_H
#define OVR_EMITTER_SAMPLING_H
// Solid-angle sampling of the illuminated part of a planar parallelogram.
// Uses Arvo's spherical-triangle area parametrization (SIGGRAPH 1995).
// Geometry and sampling only: no textures, scene API or traversal dependency.
#ifdef __METAL_VERSION__
#define ES_VEC2 float2
#define ES_VEC3 float3
#define ES_ATAN2(y,x) atan2(y,x)
#else
#define ES_VEC2 vec2
#define ES_VEC3 vec3
#define ES_ATAN2(y,x) atan(y,x)
#endif
struct EmitterTriangle {
    ES_VEC3 a,b,c,tangent;
    ES_VEC3 lengths;
    float area,planeArea,cosAlpha,sinAlpha,alpha,cosAB;
};
struct EmitterProposal {
    ES_VEC3 vertices[5];
    float triangleAreas[5];
    ES_VEC3 plane,centerVertex;
    float area,planeDistance;
    uint count,vertexCount;
    bool solidAngle,wide;
};
float emitterTriangleArea(ES_VEC3 a,ES_VEC3 b,ES_VEC3 c) {
    return 2*ES_ATAN2(abs(dot(a,cross(b,c))),1+dot(a,b)+dot(b,c)+dot(c,a));
}
EmitterTriangle prepareEmitterTriangle(ES_VEC3 a,ES_VEC3 b,ES_VEC3 c) {
    EmitterTriangle result;
    result.lengths=ES_VEC3(length(a),length(b),length(c));
    result.planeArea=.5*length(cross(b-a,c-a));
    result.a=a/max(result.lengths.x,1e-30);
    result.b=b/max(result.lengths.y,1e-30);
    result.c=c/max(result.lengths.z,1e-30);
    ES_VEC3 ab=cross(result.a,result.b),ac=cross(result.a,result.c);
    float ab2=dot(ab,ab),ac2=dot(ac,ac);
    result.area=0;result.tangent=ES_VEC3(0);
    result.cosAlpha=1;result.sinAlpha=0;result.alpha=0;result.cosAB=1;
    if(ab2<=1e-20 || ac2<=1e-20)return result;
    result.area=emitterTriangleArea(result.a,result.b,result.c);
    result.cosAlpha=clamp(dot(ab,ac)*inversesqrt(ab2*ac2),-1.0,1.0);
    result.sinAlpha=length(cross(ab,ac))*inversesqrt(ab2*ac2);
    result.alpha=ES_ATAN2(result.sinAlpha,result.cosAlpha);
    result.cosAB=clamp(dot(result.a,result.b),-1.0,1.0);
    result.tangent=normalize(cross(ac,result.a));
    return result;
}
EmitterProposal prepareEmitterProposal(ES_VEC3 center,ES_VEC3 u,ES_VEC3 v,ES_VEC3 N) {
    EmitterProposal result;
    result.area=0;result.count=0u;result.vertexCount=0u;
    result.solidAngle=true;result.wide=false;
    ES_VEC3 normal=cross(u,v);
    float normal2=dot(normal,normal);
    if(normal2<=1e-30) {result.plane=ES_VEC3(0);result.planeDistance=0;return result;}
    result.plane=normal*inversesqrt(normal2);
    result.planeDistance=dot(result.plane,center);
    ES_VEC3 corners[4];
    corners[0]=center-u-v;corners[1]=center+u-v;
    corners[2]=center+u+v;corners[3]=center-u+v;
    // A half-plane clips a convex quad to at most five vertices. Keep exact
    // emitter intersections, including a horizon crossing through a corner.
    uint count=0u;
    for(uint i=0u;i<4u;++i) {
        ES_VEC3 a=corners[i],b=corners[(i+1u)&3u];
        float da=dot(N,a),db=dot(N,b);
        if(da>0)result.vertices[count++]=a;
        if((da>0)!=(db>0))result.vertices[count++]=mix(a,b,da/(da-db));
    }
    if(count<3u)return result;
    // A diagonal can approach a half great circle when the receiver is very
    // close to the emitter plane. Avoid its ill-conditioned inverse by making
    // a center fan in that case; ordinary emitters retain the smaller fan.
    bool wide=false;
    ES_VEC3 centerVertex=ES_VEC3(0);
    for(uint i=0u;i<count;++i) {
        centerVertex+=result.vertices[i]/float(count);
        for(uint j=i+1u;j<count;++j)
            if(dot(result.vertices[i],result.vertices[j])<-.99*length(result.vertices[i])*length(result.vertices[j]))wide=true;
    }
    result.centerVertex=centerVertex;result.wide=wide;result.vertexCount=count;
    uint triangleCount=wide?count:count-2u;
    for(uint i=0u;i<triangleCount;++i) {
        EmitterTriangle triangle=wide?
            prepareEmitterTriangle(centerVertex,result.vertices[i],result.vertices[(i+1u)%count]):
            prepareEmitterTriangle(result.vertices[0],result.vertices[i+1u],result.vertices[i+2u]);
        result.triangleAreas[i]=triangle.area;
        result.area+=triangle.area;
        if(triangle.planeArea>0) {
            // Small/skinny spherical triangles suffer cancellation in the
            // inverse map. Fall back for the entire clipped polygon rather
            // than dropping a triangle and losing proposal support.
            if(triangle.area<1e-4 || triangle.sinAlpha<1e-4)
                result.solidAngle=false;
        }
    }
    result.count=triangleCount;
    if(!result.solidAngle) {
        result.area=0;
        for(uint i=0u;i<result.count;++i) {
            ES_VEC3 a=wide?centerVertex:result.vertices[0];
            ES_VEC3 b=result.vertices[wide?i:i+1u];
            ES_VEC3 c=result.vertices[wide?(i+1u)%count:i+2u];
            result.triangleAreas[i]=.5*length(cross(b-a,c-a));
            result.area+=result.triangleAreas[i];
        }
    }
    if(result.area<=0)result.count=0u;
    return result;
}
ES_VEC3 sampleEmitterDirection(EmitterTriangle triangle,ES_VEC2 xi) {
    // Select the area swept between a/b and c, then sample the resulting
    // great-circle arc with its area Jacobian. Both variables remain uniform.
    float phi=xi.x*triangle.area-triangle.alpha;
    float sine=sin(phi),cosine=cos(phi);
    float k1=cosine-triangle.cosAlpha;
    float k2=sine+triangle.sinAlpha*triangle.cosAB;
    float q=((k2*cosine-k1*sine)*triangle.cosAlpha-k2)/
            ((k2*sine+k1*cosine)*triangle.sinAlpha);
    q=clamp(q,-1.0,1.0);
    ES_VEC3 edge=q*triangle.a+sqrt(max(0.0,1-q*q))*triangle.tangent;
    float z=1-xi.y*(1-clamp(dot(edge,triangle.b),-1.0,1.0));
    ES_VEC3 transverse=edge-dot(edge,triangle.b)*triangle.b;
    float length2=dot(transverse,transverse);
    if(length2<=1e-20)return triangle.b;
    return z*triangle.b+sqrt(max(0.0,1-z*z)/length2)*transverse;
}
ES_VEC3 sampleEmitterPoint(EmitterProposal proposal,ES_VEC2 xi) {
    float target=xi.x*proposal.area;
    uint selected=0u;
    for(uint i=0u;i<proposal.count;++i) {
        if(proposal.triangleAreas[i]<=0)continue;
        selected=i;
        if(target<=proposal.triangleAreas[i])break;
        target-=proposal.triangleAreas[i];
    }
    ES_VEC3 a=proposal.wide?proposal.centerVertex:proposal.vertices[0];
    ES_VEC3 b=proposal.vertices[proposal.wide?selected:selected+1u];
    ES_VEC3 c=proposal.vertices[proposal.wide?(selected+1u)%proposal.vertexCount:selected+2u];
    float u=clamp(target/proposal.triangleAreas[selected],0.0,1.0);
    if(!proposal.solidAngle) {
        float root=sqrt(u);
        return (1-root)*a+root*(1-xi.y)*b+root*xi.y*c;
    }
    EmitterTriangle triangle=prepareEmitterTriangle(a,b,c);
    ES_VEC3 direction=sampleEmitterDirection(triangle,
        ES_VEC2(u,xi.y));
    return direction*(proposal.planeDistance/dot(proposal.plane,direction));
}
#undef ES_VEC2
#undef ES_VEC3
#undef ES_ATAN2
#endif
