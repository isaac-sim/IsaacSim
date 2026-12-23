// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_CONNECTIVITY_MAP_GLSL
#define OVR_DIFFUSE_CONNECTIVITY_MAP_GLSL
// Per-probe connectivity maps (P1 redesign). The mask pass used to trace
// every receiver-to-probe connection it could not share (up to eight rays per
// pixel, most of factory's GPU frame). Connectivity is geometry-only, so each
// probe instead traces a 32x32 octahedral map of the nearest blocking surface
// once per placement or local geometry change, with the connection rays' own
// rules (coverage, small objects skipped). A connection is then
//   visible  when all four map rays around its direction reach the receiver's
//            tangent plane unobstructed (the probe sees this surface);
//   blocked  when all four stop well short of the receiver (a wall between);
//   unknown  otherwise (edges, creases, grazing): traced exactly as before.
// Moments-only connectivity leaked (guide H45) because filtered depth cannot
// tell a wall from its neighbourhood; these are unfiltered nearest hits and
// every disagreement among them falls back to the exact ray.
const uint diffuseMapSide=32u;
uint diffuseMapHash(uint x) {x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;return x^(x>>16);}
// Grid placement the maps were traced for; never 0 (0 marks a stale map).
uint diffuseMapFingerprint() {
    uint h=diffuseMapHash(diffuseCounts.x|(diffuseCounts.y<<10u)|(diffuseCounts.z<<20u));
    for(uint i=0u;i<3u;++i) {
        h=diffuseMapHash(h^floatBitsToUint(diffuseOrigin[i]));
        h=diffuseMapHash(h^floatBitsToUint(diffuseSpacing[i]));
    }
    return max(h,1u);
}
vec3 diffuseMapDirection(uvec2 texel) {
    return diffuseDirection((vec2(texel)+.5)*(2./float(diffuseMapSide))-1);
}
// Map rays end beyond the farthest receiver a probe connects to (the far
// corner of an adjacent cell).
float diffuseMapLength() {return length(diffuseSpacing.xyz)*1.05;}
#ifdef OVR_DIFFUSE_CONNECTIVITY_MAP
// Returns whether this probe's map was retraced.
bool diffuseTraceConnectivityMap(uint probe,uint lane,uint lanes) {
    uint total=diffuseCounts.x*diffuseCounts.y*diffuseCounts.z;
    if(diffuseSchedule.z==0u || probe>=total)return false;
    uint fingerprint=diffuseMapFingerprint();
    // Every stale map, in the frame it went stale. Retracing only maps a mask
    // pass had asked for traced the first frame after a cut by ray and the
    // next by map: sequences trailed fresh renders (camera_cut,
    // instancer_animated temporal failures).
    if(diffuseProbes[probe].connectivityState.x==fingerprint)return false;
    vec3 origin=diffuseProbePosition(probe);
    float maximum=diffuseMapLength();
    swSkipSmallerThan=diffuseSmallObjectExtent();
    for(uint texel=lane;texel<diffuseMapSide*diffuseMapSide;texel+=lanes)
        diffuseProbes[probe].connectivity[texel]=swNearestBlockerWorld(origin,
            diffuseMapDirection(uvec2(texel%diffuseMapSide,texel/diffuseMapSide)),maximum);
    swSkipSmallerThan=0.0;
    memoryBarrierBuffer();barrier();
    if(lane==0u)diffuseProbes[probe].connectivityState.x=fingerprint;
    return true;
}
#endif
// 0: visible, 1: blocked, 2: unknown (trace the connection), with the
// undecided reasons (1 grazing, 2 partial, 4 beyond the map) from bit 2.
// direction and distance run from the probe to the receiver; geometric faces
// the probe. decisive in [0, 0.5): the bilinear weight of the four samples
// around the direction that may miss the receiver while the connection is
// still decided visible (0: unanimous). Disagreement means an occluder
// silhouette within one map texel; the weight bounds how close to it.
uint diffuseMapClassify(uint probe,uint fingerprint,vec3 geometric,vec3 direction,float distance,float bias,float decisive) {
    if(diffuseProbes[probe].connectivityState.x!=fingerprint)return 2u;
    // Distance from the probe to the receiver's tangent plane.
    float plane=-distance*dot(geometric,direction);
    vec2 coordinate=(diffuseOct(direction)*.5+.5)*float(diffuseMapSide)-.5;
    ivec2 p=ivec2(floor(coordinate));vec2 f=coordinate-vec2(p);
    float visible=0;uint reasons=0u,walls=0u;
    for(uint k=0u;k<4u;++k) {
        ivec2 q=diffuseTexel(p+ivec2(k&1u,k>>1u),int(diffuseMapSide));
        float weight=((k&1u)!=0u?f.x:1-f.x)*((k&2u)!=0u?f.y:1-f.y);
        float nearest=diffuseProbes[probe].connectivity[q.y*int(diffuseMapSide)+q.x];
        // Grazing map rays meet the plane far away or never: undecided.
        float cosine=-dot(geometric,diffuseMapDirection(uvec2(q)));
        float along=cosine>.1?plane/cosine:3.402823466e38;
        // Little slack in front of the plane: the exact ray stops at the
        // receiver, so a trim or sill within the old 2%-of-spacing margin
        // blocked it while the map admitted the probe (moore-lane frame 60
        // outliers 0.140 -> 0.149, brighter).
        bool reached=nearest>=along*(1-2e-3)-bias*.1;
        if(reached)visible+=weight;
        else reasons|=cosine<=.1?1u:along>diffuseMapLength()?4u:2u;
        // Short of the receiver and of its plane: a map ray that meets the
        // receiver's own surface early (grazing) must not count as a wall.
        if(nearest<min(along,distance)*.75-bias)++walls;
    }
    // Only visibility is decided by weight. Deciding walls by weight darkened
    // and flickered lod_dolly (rmse 0.038 -> 0.042, temporal 1.3%); visible
    // decisions up to 0.45 left the Lit suite unchanged.
    return reasons==0u || visible>=1-decisive?0u:walls==4u?1u:2u|(reasons<<2u);
}
#endif
