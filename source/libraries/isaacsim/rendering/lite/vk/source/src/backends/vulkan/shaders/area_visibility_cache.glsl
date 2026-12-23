// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_AREA_VISIBILITY_CACHE_GLSL
#define OVR_AREA_VISIBILITY_CACHE_GLSL
layout(set=0,binding=36,std430) coherent buffer AreaVisibilityArena { uint areaWords[]; };
layout(set=0,binding=37,std140) uniform AreaVisibilityParameters {
    uvec4 config; // entries, fresh connection budget, update samples, target samples
    uvec4 scene; // object count, instance count, light count, reset
    uvec4 offsets; // object snapshots, light snapshots, changes, fresh queue
    uvec4 frame; // sequence, change capacity, reserved, dispatch X limit
    vec4 control; // patch size, interval tolerance, current-demand selection
} areaParams;
const uint areaEmpty=0u,areaLocked=1u,areaResident=2u,areaSettled=3u,areaReady=4u,areaDirty=5u;
layout(constant_id=511) const bool areaProfile=false;
// Scheduling is fixed at renderer construction, as is the compute dispatch
// order. Specialize it so current consumers need no fragment allocation path.
layout(constant_id=513) const bool areaCurrentDemand=true;
uint areaMaskWords(){return (areaParams.config.w+31u)/32u;}
uint areaEntry(uint index){return 36u+index*(24u+2u*areaMaskWords());}
uint areaValid(uint p,uint sampleIndex){return p+24u+sampleIndex/32u;}
uint areaVisible(uint p,uint sampleIndex){return areaValid(p,sampleIndex)+areaMaskWords();}
// Two bits encode four states: 00 missing, 10 blocked, 11 visible, 01 blocked
// with the node's exact witness. Initialized=A|B, visible=A&B, certified=B&~A.
uint areaActiveCounter(uint parity){return 18u+parity;}
uint areaActiveList(uint parity){return areaParams.offsets.w+areaParams.config.x*(3u+parity);}
uint areaFreshQueue(){return areaParams.offsets.w+areaParams.config.x;}
void areaKeep(uint index) {
    uint parity=areaParams.frame.x&1u;
    uint at=atomicAdd(areaWords[areaActiveCounter(parity)],1u);
    if(at<areaParams.config.x)areaWords[areaActiveList(parity)+at]=index;
}
uvec4 areaLoad(uint p){return uvec4(areaWords[p],areaWords[p+1u],areaWords[p+2u],areaWords[p+3u]);}
void areaStore(uint p,uvec4 v){for(uint i=0u;i<4u;++i)areaWords[p+i]=v[i];}
uint areaHash(uint x){x^=x>>16u;x*=0x7feb352du;x^=x>>15u;x*=0x846ca68bu;return x^(x>>16u);}
uint areaAddress(uvec4 key){return areaHash(key.x^areaHash(key.y)^areaHash(key.z)^areaHash(key.w))&(areaParams.config.x-1u);}
uint areaLightEpoch(uint light){return areaWords[areaParams.offsets.y+light*32u+24u];}
void areaEvent(uint index){
#ifndef OVR_AREA_VISIBILITY_DEMAND
    if(areaProfile)atomicAdd(areaWords[index],1u);
#endif
}
bool areaWithinTolerance(uint p) {
    if(!(areaParams.control.y>0))return false;
    float lower=uintBitsToFloat(areaWords[p+11u]),upper=uintBitsToFloat(areaWords[p+14u]);
    return upper>=lower && upper-lower+2e-6<=areaParams.control.y;
}
// Metadata is current visible weight, current initialized weight, immutable
// full-proposal weight, and an outward absolute rounding guard. The interval
// covers every completion of missing bits, rather than normalizing known bits
// or treating old invalidated visibility as current. It bounds this discrete
// diffuse estimator only; spatial/integration/display errors are separate.
void areaPublish(uint p) {
    if(areaWords[p+18u]>=areaParams.config.w){areaWords[p+16u]=areaReady;return;}
    areaWords[p+16u]=areaSettled;
    areaWords[p+11u]=floatBitsToUint(0.0);areaWords[p+14u]=floatBitsToUint(1.0);
    if(!(areaParams.control.y>0))return;
    vec4 weights=uintBitsToFloat(areaLoad(p+20u));
    if(any(isnan(weights)) || any(isinf(weights)) || !(weights.z>weights.w) || weights.w<0)return;
    float lower=max(0,(weights.x-weights.w)/(weights.z+weights.w));
    float upper=min(1,(weights.x+max(0,weights.z-weights.y)+3*weights.w)/(weights.z-weights.w));
    // Cover the final subtraction/division and clamp rounding as well.
    lower=max(0,lower-1e-6);upper=min(1,upper+1e-6);
    if(upper<lower)return;
    float prior=uintBitsToFloat(areaWords[p+12u]);
    if(isnan(prior) || isinf(prior))prior=(lower+upper)*.5;
    areaWords[p+12u]=floatBitsToUint(clamp(prior,lower,upper));
    areaWords[p+11u]=floatBitsToUint(lower);areaWords[p+14u]=floatBitsToUint(upper);
}
#ifdef OVR_AREA_VISIBILITY_CONSUMER
// Quantize a triangle chart, not absolute world position. Different triangles,
// instances and back sides never merge. Reconstruction already loaded these
// positions and barycentrics; no additional scene fetch is needed here.
bool areaChartValid;
uint areaChartIdentity,areaChartCount,areaChartNodes[3],areaChartEdge;
uint areaNodeIndex;
vec3 areaChartWeights;
float areaChartRadius;
vec3 areaChartOrigin,areaChartStepU,areaChartStepV;
void prepareAreaShadowChart(vec3 normal) {
    areaChartValid=false;
    vec3 e1=surfaceAreaTriangle[1]-surfaceAreaTriangle[0],e2=surfaceAreaTriangle[2]-surfaceAreaTriangle[0];
    float lengths[3]=float[3](dot(e1,e1),dot(e2-e1,e2-e1),dot(e2,e2));
    uint edge=lengths[1]>lengths[0]?1u:0u;if(lengths[2]>lengths[edge])edge=2u;
    float longest=sqrt(lengths[edge]);vec3 geometric=cross(e1,e2);
    float area2=length(geometric);
    if(!(longest>0) || any(isnan(geometric)) || any(isinf(geometric)) || dot(geometric,geometric)<1e-20)return;
    float height=area2/longest;
    vec2 count=ceil(vec2(longest,height)/areaParams.control.x);
    if(!all(greaterThanEqual(count,vec2(1))) || !all(lessThanEqual(count,vec2(65535))))return;
    uvec2 dimensions=uvec2(count);uint back=dot(geometric,normal)<0?1u:0u;
    // Height resolution is implied by immutable geometry/patch size. Receiver
    // pose edits retire every record for that instance before current demand.
    areaChartIdentity=dimensions.x|(back<<16u);
    areaChartRadius=2*max(longest/count.x,height/count.y);
    areaChartEdge=edge;areaChartOrigin=surfaceAreaTriangle[edge];
    vec3 axisU=(surfaceAreaTriangle[(edge+1u)%3u]-areaChartOrigin)/longest;
    vec3 axisV=cross(geometric/area2,axisU);
    areaChartStepU=axisU*(longest/count.x);areaChartStepV=axisV*(height/count.y);
    uvec2 nodes[3];areaChartWeights=vec3(1,0,0);areaChartCount=1u;
    if(dimensions.x==1u)nodes[0]=uvec2(0);
    else {
        // Orthogonal receiver coordinates retain world-size spacing even for
        // thin triangles; barycentric axes can both follow the same long edge.
        vec3 offset=e1*surfaceAreaBary.y+e2*surfaceAreaBary.z-(areaChartOrigin-surfaceAreaTriangle[0]);
        vec2 scaled=clamp(vec2(dot(offset,axisU)/longest,dot(offset,axisV)/height)*count,vec2(0),count);
        uvec2 grid=min(uvec2(floor(scaled)),dimensions-uvec2(1));
        vec2 fraction=clamp(scaled-vec2(grid),vec2(0),vec2(1));
        if(fraction.x+fraction.y>1) {
            nodes[0]=grid+uvec2(1);nodes[1]=grid+uvec2(0,1);nodes[2]=grid+uvec2(1,0);
            areaChartWeights=vec3(fraction.x+fraction.y-1,1-fraction.x,1-fraction.y);
        } else {
            nodes[0]=grid;nodes[1]=grid+uvec2(1,0);nodes[2]=grid+uvec2(0,1);
            areaChartWeights=max(vec3(1-fraction.x-fraction.y,fraction.x,fraction.y),vec3(0));
            areaChartWeights/=areaChartWeights.x+areaChartWeights.y+areaChartWeights.z;
        }
        areaChartCount=3u;
    }
    for(uint i=0u;i<areaChartCount;++i)areaChartNodes[i]=nodes[i].x|(nodes[i].y<<16u);
    areaChartValid=true;
}
// A rectangular chart can extend outside its triangle. Such anchors can lie
// inside an adjacent wall or on the other side of a thin object even though
// the visible receiver is unobstructed. Extend the triangle's visibility from
// its closest boundary, rather than tracing from an unrelated piece of space.
// Work in offsets so a translated scene does not lose precision a second time.
vec3 areaAnchorOffset(uint node) {
    vec3 point=areaChartStepU*float(node&65535u)+areaChartStepV*float(node>>16u);
    vec3 b=surfaceAreaTriangle[(areaChartEdge+1u)%3u]-areaChartOrigin;
    vec3 c=surfaceAreaTriangle[(areaChartEdge+2u)%3u]-areaChartOrigin;
    vec3 n=cross(b,c);
    if(dot(cross(b,point),n)>=0 && dot(cross(c-b,point-b),n)>=0 &&
       dot(cross(-c,point-c),n)>=0)return point;
    vec3 vertices[3]=vec3[3](vec3(0),b,c);
    vec3 nearest=vec3(0);float best=dot(point,point);
    for(uint i=0u;i<3u;++i) {
        vec3 start=vertices[i],edge=vertices[(i+1u)%3u]-start;
        float length2=dot(edge,edge);
        float t=length2>0?clamp(dot(point-start,edge)/length2,0.0,1.0):0.0;
        vec3 candidate=start+t*edge,delta=candidate-point;
        float distance2=dot(delta,delta);
        if(distance2<best){best=distance2;nearest=candidate;}
    }
    return nearest;
}
// Status is reported once per complete light/receiver request, not per node.
// Strict reconstruction requires complete nodes. Approximate reconstruction
// bounds the entire barycentric stencil, including low-weight missing nodes;
// it never blends raster origins into this finite-source estimate.
uint areaNode(uint lightIndex,uvec4 key,out float value,out float uncertainty) {
    value=0;uncertainty=1;areaNodeIndex=0xffffffffu;
    uint start=areaAddress(key),empty=0xffffffffu;bool initializing=false;
    // Triangular probing avoids primary clusters. Its offsets permute a
    // power-of-two table; keep a bounded, nonspinning 32-probe fallback.
    for(uint attempt=0u;attempt<32u;++attempt) {
        areaEvent(14u);
        uint index=(start+attempt*(attempt+1u)/2u)&(areaParams.config.x-1u),p=areaEntry(index);
        uint state=areaWords[p+16u];
        if(state==areaEmpty){if(empty==0xffffffffu)empty=index;continue;}
        // Never spin while another fragment initializes a colliding record.
        // An unrelated insertion must not hide a ready matching record farther
        // in this bounded search. Never inspect unpublished keys or insert a
        // duplicate while a potentially matching key remains unpublished.
        if(state==areaLocked){initializing=true;continue;}
        // Settled records have immutable keys during this shading interval.
        // Only newly published fragment records need the atomic acquire.
        if(state==areaResident){state=atomicAdd(areaWords[p+16u],0u);memoryBarrierBuffer();}
        if(all(equal(areaLoad(p),key))) {
            areaNodeIndex=index;
#ifndef OVR_AREA_VISIBILITY_DEMAND
            // Rotate a sparse feedback pattern; every pixel participates in
            // sixteen frames. Avoid a contended use-age atomic on every hit.
            uvec2 feedback=uvec2(gl_FragCoord.xy)&3u;
            if(all(equal(feedback,uvec2(areaParams.frame.x&3u,(areaParams.frame.x>>2u)&3u))))
                atomicMax(areaWords[p+17u],areaParams.frame.x);
#endif
            // Ordered maintenance/sampling certifies the current source epoch
            // and complete finite mean before shading. Ready pixels read one
            // scalar, without fetching counts/epochs or dividing two sums.
            if(state==areaReady) {
                value=uintBitsToFloat(areaWords[p+12u]);uncertainty=0;return 0u;
            }
            if(state==areaSettled && areaParams.control.y>0) {
                value=uintBitsToFloat(areaWords[p+12u]);
                uncertainty=uintBitsToFloat(areaWords[p+14u])-uintBitsToFloat(areaWords[p+11u]);
            }
            return 1u;
        }
    }
    if(initializing)return 2u;
    if(empty==0xffffffffu)return 3u;
#ifndef OVR_AREA_VISIBILITY_DEMAND
    // Current demand owns allocation; final shading only consumes it. Legacy
    // selection remains available for matched architecture experiments.
    if(areaCurrentDemand)return 1u;
#endif
    // Canonical points/normals are needed only for new demand. Most pixels
    // read ready nodes and never reconstruct three world-space anchors.
    uint n=key.w&65535u;
    vec3 e1=surfaceAreaTriangle[1]-surfaceAreaTriangle[0],e2=surfaceAreaTriangle[2]-surfaceAreaTriangle[0];
    // Every sampling anchor belongs to the authored triangle. Chart keys stay
    // stable; only new demand performs the closest-boundary construction.
    vec3 point=n==1u?surfaceAreaTriangle[0]+(e1+e2)/3:
        areaChartOrigin+areaAnchorOffset(key.z);
    if(any(isnan(point)) || any(isinf(point)))return 2u;
    vec3 geometric=cross(e1,e2);
    vec3 normal=geometric*inversesqrt(dot(geometric,geometric))*((key.w&(1u<<16u))==0u?1:-1);
    vec4 anchor=vec4(point,areaChartRadius);
    uint p=areaEntry(empty);
    if(atomicCompSwap(areaWords[p+16u],areaEmpty,areaLocked)!=areaEmpty)return 2u;
    areaStore(p,key);areaStore(p+4u,floatBitsToUint(anchor));
    areaStore(p+8u,floatBitsToUint(vec4(normal,0)));areaStore(p+12u,uvec4(0,0,floatBitsToUint(1.0),0));
    areaWords[p+17u]=areaParams.frame.x;
#ifdef OVR_AREA_VISIBILITY_DEMAND
    areaWords[p+17u]-=1u;
    if(areaProfile)atomicAdd(areaWords[33u],1u);
#endif
    areaWords[p+18u]=0u;areaWords[p+19u]=areaLightEpoch(lightIndex);
    areaStore(p+20u,uvec4(0));
    for(uint i=0u;i<2u*areaMaskWords();++i)areaWords[p+24u+i]=0u;
    areaKeep(empty);
    memoryBarrierBuffer();atomicExchange(areaWords[p+16u],areaResident);
    areaNodeIndex=empty;
    return 1u;
}
bool areaRetainedVisibility(uint lightIndex,out float value) {
    if(!areaChartValid || lightIndex>=32768u || lightIndex>=areaParams.scene.z){areaEvent(11u);return false;}
    value=0;uint status=0u;float uncertainty=0;
    // Triangular barycentric reconstruction is continuous across chart cells.
    // Sub-patch triangles retain one centroid, avoiding three records per tiny
    // primitive. Distinct surface identities never share visibility records.
    for(uint i=0u;i<areaChartCount;++i) {
        if(areaChartWeights[i]<=0)continue;
        uvec4 key=uvec4(surfaceAreaIdentity,areaChartNodes[i],areaChartIdentity|(lightIndex<<17u));
        float nodeValue,nodeUncertainty;
        status=max(status,areaNode(lightIndex,key,nodeValue,nodeUncertainty));
        value+=areaChartWeights[i]*nodeValue;
        uncertainty+=areaChartWeights[i]*nodeUncertainty;
    }
    if(status==1u && areaParams.control.y>0 &&
        uncertainty+2e-6<=areaParams.control.y) {
        areaEvent(32u);areaEvent(9u);return true;
    }
    areaEvent(9u+status);
    return status==0u;
}
#endif
#endif
