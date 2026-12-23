// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_SOFTWARE_INTERSECTION_GLSL
#define OVR_SOFTWARE_INTERSECTION_GLSL
// Ray-aligned shear followed by shared-edge tests. Precise arithmetic keeps
// reversed copies of the same edge antisymmetric; there is no enlarged-triangle
// epsilon, which could hide real gaps or change texture-backed coverage.
// See Woop, Benthin, Wald, JCGT 2(1), 2013. Extreme-scale rays remain unqualified.
bool swTriangleIntersection(vec3 a,vec3 b,vec3 c,vec3 origin,
                            vec3 direction,float maximum,uint flags,
                            out vec3 hit) {
    vec3 magnitude=abs(direction);
    uint z=magnitude.x>magnitude.y?0u:1u;
    if(magnitude.z>magnitude[z])z=2u;
    if(direction[z]==0)return false;
    uint x=(z+1u)%3u,y=(x+1u)%3u;
    if(direction[z]<0){uint swap=x;x=y;y=swap;}
    vec3 shear=vec3(direction[x]/direction[z],direction[y]/direction[z],1/direction[z]);
    precise vec3 da=a-origin,db=b-origin,dc=c-origin;
    precise vec2 pa=vec2(da[x]-shear.x*da[z],da[y]-shear.y*da[z]);
    precise vec2 pb=vec2(db[x]-shear.x*db[z],db[y]-shear.y*db[z]);
    precise vec2 pc=vec2(dc[x]-shear.x*dc[z],dc[y]-shear.y*dc[z]);
    precise float wa=pc.x*pb.y-pc.y*pb.x;
    precise float wb=pa.x*pc.y-pa.y*pc.x;
    precise float wc=pb.x*pa.y-pb.y*pa.x;
    if((min(wa,min(wb,wc))<0) && (max(wa,max(wb,wc))>0))return false;
    float det=wa+wb+wc;
    if(det==0 || ((flags&1u)!=0u && ((flags&2u)!=0u?det>=0:det<=0)))return false;
    float t=(wa*da[z]+wb*db[z]+wc*dc[z])*shear.z/det;
    if(!(t>0 && t<maximum))return false;
    hit=vec3(t,wb/det,wc/det);
    return true;
}
// Ray-aligned triangle projection can choose an adjacent face just outside its
// exact bounds. Bound that translation/shear error as well as slab division.
// With u=2^-24 and dominant-axis shear <=1, the coordinate error is bounded by
// 5*u*(|x-origin.x|+|z-origin.z|). 16*u*maxDistance covers that bound and rounding
// while forming it. Work in ray-relative coordinates to avoid losing the margin
// when adding it to a large authored coordinate. No triangle edge is enlarged.
// See Woop/Benthin/Wald section 3.3; extreme-scale traversal remains unqualified.
bool swBoundsIntersection(vec3 boundsLow,vec3 boundsHigh,vec3 origin,
                          vec3 direction,float maximum) {
    vec3 lower=boundsLow-origin,upper=boundsHigh-origin;
    vec3 extent=max(abs(lower),abs(upper));
    float margin=max(extent.x,max(extent.y,extent.z))*9.53674316e-7;
    lower-=margin;upper+=margin;
    float low=0,high=maximum;
    for(uint axis=0u;axis<3u;++axis) {
        if(direction[axis]==0) {
            if(lower[axis]>0 || upper[axis]<0)return false;
        } else {
            float a=lower[axis]/direction[axis],b=upper[axis]/direction[axis];
            low=max(low,min(a,b));high=min(high,max(a,b)*1.00000036);
            if(low>high)return false;
        }
    }
    return high>0 && low<maximum;
}
#endif
