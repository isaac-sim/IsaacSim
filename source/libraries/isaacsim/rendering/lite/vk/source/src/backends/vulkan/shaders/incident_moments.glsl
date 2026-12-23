// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_INCIDENT_MOMENTS_GLSL
#define OVR_INCIDENT_MOMENTS_GLSL

// Runtime incoming-radiance moments, before cosine convolution. Keeping all
// three second-moment diagonals avoids subtracting nearly equal SH terms at
// a concentrated source's horizon. The redundant diagonal costs one RGB
// vector: ten Cartesian moments plus nine fourth-band real harmonics.
const uint incidentTermCount=19u;
struct IncidentMoments {
    vec4 terms[19];
    vec4 rounding; // conservative relative projection/evaluation allowance
    uvec4 state;   // sample count, valid, reserved, invalid-input flags
};
struct IncidentEvaluation {
    vec3 value,raw,lower,upper;
    bool valid;
};
bool incidentFinite(vec3 v){return !any(isnan(v)) && !any(isinf(v));}
bool incidentUnit(vec3 inputDirection,out vec3 direction) {
    direction=vec3(0);
    if(!incidentFinite(inputDirection))return false;
    float scale=max(abs(inputDirection.x),max(abs(inputDirection.y),abs(inputDirection.z)));
    if(!(scale>0))return false;
    vec3 scaled=inputDirection/scale;
    direction=scaled*inversesqrt(dot(scaled,scaled));
    return incidentFinite(direction);
}
void incidentBasis(vec3 d,out float basis[19]) {
    float x=d.x,y=d.y,z=d.z,xx=x*x,yy=y*y,zz=z*z;
    basis[0]=1;
    basis[1]=x;basis[2]=y;basis[3]=z;
    basis[4]=xx;basis[5]=yy;basis[6]=zz;
    basis[7]=x*y;basis[8]=x*z;basis[9]=y*z;
    // Orthonormal real l=4 basis, m=-4..4. Identical signs in projection and
    // evaluation make the addition theorem independent of phase convention.
    basis[10]=2.503342941796705*x*y*(xx-yy);
    basis[11]=1.770130769779931*y*z*(3*xx-yy);
    basis[12]=.94617469575756*x*y*(7*zz-1);
    basis[13]=.669046543557289*y*z*(7*zz-3);
    basis[14]=.105785546915204*(35*zz*zz-30*zz+3);
    basis[15]=.669046543557289*x*z*(7*zz-3);
    basis[16]=.47308734787878*(xx-yy)*(7*zz-1);
    basis[17]=1.770130769779931*x*z*(xx-3*yy);
    basis[18]=.625835735449176*(xx*xx-6*xx*yy+yy*yy);
}
IncidentEvaluation incidentEvaluate(IncidentMoments record,vec3 inputNormal,bool fourthBand) {
    IncidentEvaluation result;
    result.value=result.raw=result.lower=result.upper=vec3(0);result.valid=false;
    vec3 normal;
    if(record.state.y==0u || !incidentUnit(inputNormal,normal))return result;
    float sigma=record.rounding.x;
    if(isnan(sigma) || isinf(sigma) || sigma<0 || sigma>=.01)return result;
    float basis[19];incidentBasis(normal,basis);
    for(uint channel=0u;channel<3u;++channel) {
        float flux=record.terms[0][channel];
        if(isnan(flux) || isinf(flux) || flux<0)return result;
        if(flux==0)continue;
        // Work in units of flux to avoid overflow in F*Q and cancellation
        // from reconstructing a diagonal through the moment trace identity.
        vec3 mean=vec3(record.terms[1][channel],record.terms[2][channel],record.terms[3][channel])/flux;
        vec3 diagonal=vec3(record.terms[4][channel],record.terms[5][channel],record.terms[6][channel])/flux;
        vec3 crossTerms=vec3(record.terms[7][channel],record.terms[8][channel],record.terms[9][channel])/flux;
        if(!incidentFinite(mean) || !incidentFinite(diagonal) || !incidentFinite(crossTerms) || any(lessThan(diagonal,vec3(0))))return result;
        float first=dot(normal,mean);
        float second=dot(normal*normal,diagonal)+2*dot(vec3(normal.x*normal.y,normal.x*normal.z,normal.y*normal.z),crossTerms);
        float raw=3.0/32+.5*first+15.0/32*second;
        if(fourthBand) {
            float fourth=0;
            for(uint i=10u;i<19u;++i)fourth+=(record.terms[i][channel]/flux)*basis[i];
            raw-=.130899693899575*fourth; // -pi/24, the l=4 cosine convolution
        }
        // |M_i| <= sqrt(F*Q_ii), |Q_ij| <= sqrt(Q_ii*Q_jj).
        // Bounds use sums of absolute contributing terms, rather than an
        // unconditional flux floor. A literal zero horizon stays zero.
        float fluxUpper=1/(1-sigma);
        vec3 diagonalUpper=diagonal/(1-sigma);
        float absoluteProjection=dot(abs(normal),sqrt(diagonalUpper));
        float firstError=sigma*sqrt(fluxUpper)*absoluteProjection;
        float secondUpper=max(0,second+sigma*absoluteProjection*absoluteProjection);
        float lower=max(0,first-firstError);
        float upper=max(lower,(first+firstError+sqrt(fluxUpper*secondUpper))*.5);
        upper*=1+8*1.1920928955078125e-7;
        result.raw[channel]=max(0,raw)*flux;
        result.lower[channel]=lower*flux;
        result.upper[channel]=upper*flux;
        result.value[channel]=clamp(max(0,raw),lower,upper)*flux;
    }
    result.valid=incidentFinite(result.value) && incidentFinite(result.raw) && incidentFinite(result.lower) && incidentFinite(result.upper);
    return result;
}
#endif
