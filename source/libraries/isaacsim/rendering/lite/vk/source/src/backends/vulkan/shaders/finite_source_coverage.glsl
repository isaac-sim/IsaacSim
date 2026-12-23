// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_FINITE_SOURCE_COVERAGE_GLSL
#define OVR_FINITE_SOURCE_COVERAGE_GLSL
// Bounded opaque/double-sided finite-emitter coverage component. No shipping
// material consumer yet. Inputs are relative to the caller's receiver origin.
// Homogeneous halfplanes include both finite segment endpoints. Unrepresentable
// triangles return false; uncertain source cells request exact repair. The
// caller must repair those cells, not use the nominal bits as certificates.
// The floating-point margins are checked on bounded fixtures, not a proof for
// arbitrary extreme scales. sourceError bounds caller-side UV uncertainty.
struct CoverageProjection { vec3 dualU,dualV,depth; vec3 center; vec4 bounds; vec2 sourceError; };
bool prepareCoverageProjection(vec3 origin,vec3 center,vec3 u,vec3 v,vec4 bounds,
                               out CoverageProjection p) {
    if(any(isnan(bounds)) || any(isinf(bounds)) || any(lessThanEqual(bounds.zw,bounds.xy)))return false;
    float uu=dot(u,u),vv=dot(v,v),uv=dot(u,v);
    precise vec3 n=cross(u,v);
    float gram=dot(n,n),h=dot(n,center-origin);
    // The difference uu*vv-uv*uv can round a collinear basis to a positive
    // value. Use its cross-product form and reject ill-conditioned proposals.
    if(!(gram>64*1.192092896e-7*uu*vv) || h==0 || isinf(gram) || isinf(h))return false;
    p=CoverageProjection((u*vv-v*uv)/gram,(v*uu-u*uv)/gram,n/h,center-origin,bounds,vec2(0));
    return !any(isnan(p.dualU)) && !any(isinf(p.dualU)) &&
           !any(isnan(p.dualV)) && !any(isinf(p.dualV)) &&
           !any(isnan(p.depth)) && !any(isinf(p.depth));
}
vec3 coverageHomogeneous(CoverageProjection p,vec3 relative) {
    float w=dot(p.depth,relative);
    return vec3(dot(p.dualU,relative)-dot(p.dualU,p.center)*w,
                dot(p.dualV,relative)-dot(p.dualV,p.center)*w,w);
}
// For a finite receiver-to-source ray, the triangle's three barycentric
// numerators and its endpoint test are linear inequalities in source (u,v).
// Their common sign follows the receiver's side of the triangle plane. This
// avoids a projected polygon, vertices at infinity and per-point triangle work.
uint coverageRowMask(vec4 bounds,float step,uint size,float lo,float hi) {
    if(lo>hi)return 0u;
    lo=max(lo,bounds.x);hi=min(hi,bounds.z);
    if(lo>hi)return 0u;
    int begin=max(0,int(ceil((lo-bounds.x)/step-.5)));
    int end=min(int(size)-1,int(floor((hi-bounds.x)/step-.5)));
    if(begin>end)return 0u;
    uint width=uint(end-begin+1);
    return (width==32u?0xffffffffu:((1u<<width)-1u))<<uint(begin);
}
bool triangleSourceCoverage(CoverageProjection projection,vec3 a,vec3 b,vec3 c,
                            uint size,inout uint rows[32],inout uint repairs[32]) {
    if(size==0u || size>32u)return false;
    if(any(lessThan(projection.sourceError,vec2(0))) || any(isnan(projection.sourceError)) || any(isinf(projection.sourceError)))return false;
    if(all(equal(a,b)) || all(equal(a,c)) || all(equal(b,c)))return true;
    precise vec3 ha=coverageHomogeneous(projection,a);
    precise vec3 hb=coverageHomogeneous(projection,b);
    precise vec3 hc=coverageHomogeneous(projection,c);
    precise vec3 ca=cross(hb,hc),cb=cross(hc,ha),cc=cross(ha,hb);
    precise float k=dot(ha,ca);
    // Include cancellation inside the cross product, not only the rounded
    // cross result. Grazing Warehouse connections can have large products
    // whose difference is tiny; omitting them can even reverse k's sign.
    vec3 crossMagnitude=abs(hb.yzx*hc.zxy)+abs(hb.zxy*hc.yzx);
    float error=64*1.192092896e-7*dot(abs(ha),crossMagnitude);
    // Near-coplanar/degenerate inputs remain repair work. Never certify them
    // by enlarging a triangle or by dropping an uncertain finite connection.
    if(abs(k)<=error || isnan(k) || isinf(k))return false;
    float sign=k<0?-1:1;
    vec3 forms[4]=vec3[4](sign*ca,sign*cb,sign*cc,sign*(ca+cb+cc));
    forms[3].z-=abs(k)/uintBitsToFloat(0x3f7fffffu);
    float magnitude=max(max(abs(forms[3].x),abs(forms[3].y)),abs(forms[3].z));
    if(magnitude<=64*1.192092896e-7*abs(k))return false;
    vec2 step=(projection.bounds.zw-projection.bounds.xy)/float(size);
    for(uint y=0u;y<size;++y) {
        float scan=projection.bounds.y+(float(y)+.5)*step.y;
        float lo=projection.bounds.x,hi=projection.bounds.z;
        float possibleLo=lo,possibleHi=hi,definiteLo=lo,definiteHi=hi;
        for(uint plane=0u;plane<4u;++plane) {
            vec3 form=forms[plane];
            float base=form.y*scan+form.z;
            float error=64*1.192092896e-7*(abs(form.y*scan)+abs(form.z)+
                abs(form.x)*max(abs(projection.bounds.x),abs(projection.bounds.z)));
            error+=dot(abs(form.xy),projection.sourceError);
            if(form.x==0) {
                if(base<0 || (plane==3u && base==0))lo=projection.bounds.z+step.x;
                if(base < -error)possibleLo=projection.bounds.z+step.x;
                if(base <= error)definiteLo=projection.bounds.z+step.x;
            } else {
                float boundary=-base/form.x,margin=error/abs(form.x);
                if(form.x>0) {
                    lo=max(lo,boundary);
                    possibleLo=max(possibleLo,boundary-margin);
                    definiteLo=max(definiteLo,boundary+margin);
                } else {
                    hi=min(hi,boundary);
                    possibleHi=min(possibleHi,boundary+margin);
                    definiteHi=min(definiteHi,boundary-margin);
                }
            }
        }
        uint nominal=coverageRowMask(projection.bounds,step.x,size,lo,hi);
        uint possible=coverageRowMask(projection.bounds,step.x,size,possibleLo,possibleHi);
        uint definite=coverageRowMask(projection.bounds,step.x,size,definiteLo,definiteHi);
        // A certified opaque blocker supersedes uncertainty from another
        // triangle. Keep only uncertainty outside the union of definite coverage.
        uint alreadyDefinite=rows[y]&~repairs[y];
        rows[y]|=nominal;
        repairs[y]=(repairs[y]|(possible&~definite))&~(alreadyDefinite|definite);
    }
    return true;
}

#endif
