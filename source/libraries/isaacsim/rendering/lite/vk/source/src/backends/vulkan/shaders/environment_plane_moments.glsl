// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Receiver-plane residual moments from camera-independent raster captures.
// RGB source/material response stays prepared separately. This scalar cone
// approximation is experimental, not exact source-weighted GGX visibility.
layout(constant_id=62) const bool environmentPlaneMoments=false;
#include "mip_extent.glsl"
struct EnvironmentPlaneStatistics {float mean,variance,coverage;};
vec4 environmentMomentFilter(vec2 uv,int view,uint level,int plane) {
    ivec2 extent=mipExtent(textureSize(fieldSourceDepth,0).xy,int(level));
    extent.x/=3;
    vec2 coordinate=uv*vec2(extent)-.5;
    ivec2 p=ivec2(floor(coordinate));vec2 f=fract(coordinate);
    // Hardware bilinear weights may be quantized. Apply matching FP32 weights
    // to every statistic, avoiding inconsistent receiver-plane residuals.
    vec4 result=vec4(0);
    for(int y=0;y<2;++y)for(int x=0;x<2;++x)
        result+=texelFetch(fieldSourceDepth,ivec3(clamp(p+ivec2(x,y),ivec2(0),extent-1)+ivec2(plane*extent.x,0),view),int(level))
            *(x==0?1-f.x:f.x)*(y==0?1-f.y:f.y);
    return result;
}
EnvironmentPlaneStatistics environmentMomentPlane(vec2 uv,int view,float lod,vec3 plane) {
    float maximum=float(textureQueryLevels(fieldSourceDepth)-1);
    lod=clamp(lod,0,maximum);
    uint lower=uint(floor(lod)),upper=min(lower+1u,uint(maximum));float blend=fract(lod);
    vec4 moments=environmentMomentFilter(uv,view,lower,0);
    vec4 coordinates=environmentMomentFilter(uv,view,lower,1);
    vec4 extra=environmentMomentFilter(uv,view,lower,2);
    if(blend>0) {
        moments=mix(moments,environmentMomentFilter(uv,view,upper,0),blend);
        coordinates=mix(coordinates,environmentMomentFilter(uv,view,upper,1),blend);
        extra=mix(extra,environmentMomentFilter(uv,view,upper,2),blend);
    }
    float coverage=clamp(coordinates.x,0,1);
    if(coverage<1e-8)return EnvironmentPlaneStatistics(0,0,0);
    moments/=coverage;coordinates/=coverage;extra/=coverage;
    vec2 mean=coordinates.yz,second=vec2(coordinates.w,extra.x);
    float crossMean=extra.y;
    float residual=moments.x-dot(plane.xy,mean)-plane.z;
    float secondResidual=moments.y-2*dot(plane.xy,moments.zw)+dot(plane.xy*plane.xy,second)
        +2*plane.x*plane.y*crossMean-2*plane.z*(moments.x-dot(plane.xy,mean))+plane.z*plane.z;
    return EnvironmentPlaneStatistics(residual,max(secondResidual-residual*residual,0),coverage);
}
float environmentPlaneBound(EnvironmentPlaneStatistics stats,float bias) {
    if(stats.mean>=-bias)return 1;
    float variance=max(stats.variance,1e-8),delta=stats.mean+bias;
    return 1-stats.coverage*(1-clamp(variance/(variance+delta*delta),0,1));
}
float environmentMomentVisibility(vec3 point,vec3 N,vec3 V,vec3 geometric,float roughness) {
    vec3 R=reflect(-V,N);
    if(dot(geometric,R)<=0)return roughness<=.05?0:1;
    vec3 angular=fieldCoordinates(R);int grid=int(field.clips.x);
    ivec2 cell=clamp(ivec2(angular.xy*grid),ivec2(0),ivec2(grid-1));
    int view=int(angular.z)*grid*grid+cell.y*grid+cell.x;
    mat4 matrix=field.matrices[view];
    vec3 q=(matrix*vec4(point-field.origin.xyz,1)).xyz;
    if(any(lessThan(q,vec3(-1,-1,0))) || any(greaterThan(q,vec3(1))))return 1;
    vec3 rx=vec3(matrix[0][0],matrix[1][0],matrix[2][0]);
    vec3 ry=vec3(matrix[0][1],matrix[1][1],matrix[2][1]);
    vec3 rz=vec3(matrix[0][2],matrix[1][2],matrix[2][2]);
    float nz=dot(geometric,rz);
    if(abs(nz)<1e-8)return 1;
    vec2 slope=-vec2(dot(geometric,rx)/dot(rx,rx),dot(geometric,ry)/dot(ry,ry))*dot(rz,rz)/nz*vec2(2,-2);
    vec2 uv=q.xy*vec2(.5,-.5)+.5;
    vec3 plane=vec3(slope,q.z-dot(slope,uv));
    vec3 delta=(matrix*vec4(R,0)).xyz;
    vec2 velocity=delta.xy*vec2(.5,-.5);
    float derivative=delta.z-dot(slope,velocity);
    if(derivative>=-1e-10)return 1;
    float side=float(textureSize(fieldSourceDepth,0).y);
    float alpha=max(roughness*roughness,.0025);
    float angularRadius=min(2*alpha/max(1-alpha*alpha,.05),4);
    float searchLod=log2(max(side*min(alpha,.5),1));
    EnvironmentPlaneStatistics search=environmentMomentPlane(uv,view,searchLod,plane);
    const float bias=2e-5;
    if(search.mean>=-bias)return 1;
    // Remove the known zero-residual receiver mass for a two-depth mixture.
    // Multiple caster depths remain a biased approximation; empty-map mass
    // is excluded from geometric moments and contributes unoccluded coverage.
    float residual=(search.variance+search.mean*search.mean)/search.mean;
    float distance=clamp(residual/derivative,0,-q.z/min(delta.z,-1e-10));
    vec3 tangent=normalize(cross(abs(R.y)<.9?vec3(0,1,0):vec3(1,0,0),R));
    vec3 bitangent=cross(R,tangent);
    vec2 a=(matrix*vec4(tangent,0)).xy*vec2(.5,-.5);
    vec2 b=(matrix*vec4(bitangent,0)).xy*vec2(.5,-.5);
    vec2 radius=distance*angularRadius*sqrt(a*a+b*b);
    float lod=max(log2(max(2*max(radius.x,radius.y)*side,1)),0);
    float margin=.5*exp2(ceil(lod))/side;
    vec2 center=clamp(uv+velocity*distance,vec2(min(margin,.5)),vec2(max(1-margin,.5)));
    EnvironmentPlaneStatistics result=environmentMomentPlane(center,view,lod,plane);
    return environmentPlaneBound(result,bias);
}
