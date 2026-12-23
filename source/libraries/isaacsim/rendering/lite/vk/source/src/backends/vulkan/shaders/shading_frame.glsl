// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_SHADING_FRAME_GLSL
#define OVR_SHADING_FRAME_GLSL
vec3 shadingNormalize(vec3 value,vec3 fallback) {
    float magnitude=dot(value,value);
    return magnitude>1e-20?value*inversesqrt(magnitude):fallback;
}
// Imported normals and UV tangents describe the authored front side. The
// rasterizer decides which side is visible; a mapped normal's dot(N,V) does
// not. Derivative geometry is only a fallback for missing/singular normals.
vec3 shadingFrontNormal(vec3 interpolated,vec3 geometric,vec3 V,float side) {
    float magnitude=dot(interpolated,interpolated);
    if(magnitude>1e-20)return interpolated*inversesqrt(magnitude);
    vec3 fallback=shadingNormalize(geometric,vec3(0,0,1));
    if(dot(fallback,V)<0)fallback=-fallback;
    return fallback*side;
}
bool shadingTangentFrame(vec3 frontNormal,vec3 dx,vec3 dy,vec2 ux,vec2 uy,
                         uint reflections,float side,out mat3 frame) {
    // Projecting a surface's UV frame into an orthogonal authored-normal plane
    // is singular. Normalizing its floating-point residue makes tiny forward/
    // reconstruction differences choose arbitrary tangent axes. Keep the
    // authored normal when the projected area is at most 1e-4 of the source.
    vec3 geometric=cross(dx,dy);
    float planeVolume=dot(geometric,frontNormal);
    if(!(planeVolume*planeVolume>dot(geometric,geometric)*1e-8))return false;
    float determinant=ux.x*uy.y-ux.y*uy.x;
    if(!(abs(determinant)>1e-20))return false;
    vec3 T=(dx*uy.y-dy*ux.y)/determinant;
    vec3 B=(dy*ux.x-dx*uy.x)/determinant;
    // Material UV reflections are not changes to the source tangent frame.
    if((reflections&1u)!=0u)T=-T;
    if((reflections&2u)!=0u)B=-B;
    T-=frontNormal*dot(T,frontNormal);
    if(!(dot(T,T)>1e-20))return false;
    T=normalize(T);
    B=cross(frontNormal,T)*(dot(cross(frontNormal,T),B)<0?-1:1);
    // Reverse the complete frame before applying a tangent-space normal.
    frame=mat3(T*side,B*side,frontNormal*side);
    return true;
}
vec3 shadingMappedNormal(vec3 tangentNormal,vec3 frontNormal,vec3 dx,vec3 dy,
                         vec2 ux,vec2 uy,float side) {
    mat3 frame;
    vec3 fallback=frontNormal*side;
    if(!shadingTangentFrame(frontNormal,dx,dy,ux,uy,0u,side,frame))return fallback;
    return shadingNormalize(frame*shadingNormalize(tangentNormal,vec3(0,0,1)),fallback);
}
#endif
