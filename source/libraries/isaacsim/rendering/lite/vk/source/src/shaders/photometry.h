// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_PHOTOMETRY_H
#define OVR_PHOTOMETRY_H
// Shared GLSL/MSL scalar-buffer lookup. GLSL defines PHOTOMETRY_FETCH(i);
// Metal passes its device buffer explicitly (no hidden global resources).
// and validates offsets/dimensions at publication. Angles use radians; angular
// coordinates and light-local orientation are separate from resource identity.
#ifdef __METAL_VERSION__
#define PHOTOMETRY_FETCH(i) photometricValues[i]
#endif
float photometryLookup(
#ifdef __METAL_VERSION__
    device const float* photometricValues,
#endif
    uint offset,uint width,uint height,float theta,float phi,float angleScale) {
    const float pi=3.14159265358979323846;
    if(angleScale>0.0)theta/=angleScale;
    else if(angleScale<0.0)theta=(theta-pi)/(-angleScale)+pi;
    if(theta<0.0 || theta>pi)return 0.0;
    float u=phi/(2.0*pi);u-=floor(u);
    float x=u*float(width-1u),y=(theta/pi)*float(height-1u);
    uint ix=min(uint(x),width-2u),iy=min(uint(y),height-2u);
    uint at=offset+iy*width+ix;
    return mix(mix(PHOTOMETRY_FETCH(at),PHOTOMETRY_FETCH(at+1u),x-float(ix)),
               mix(PHOTOMETRY_FETCH(at+width),PHOTOMETRY_FETCH(at+width+1u),x-float(ix)),y-float(iy));
}
#ifdef __METAL_VERSION__
#undef PHOTOMETRY_FETCH
#endif
#endif
