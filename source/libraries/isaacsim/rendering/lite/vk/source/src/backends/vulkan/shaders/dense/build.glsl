// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Limit both bricks and light work. Each brick evaluates its eight corners
// and the remaining 19 points of a 3x3x3 lattice as independent checks.
shared uint job,nearCount;
shared uvec2 nearby[64];
shared vec3 samples[27];
shared uint invalid;
bool isNear(uint i,vec3 lo) {
    vec3 offset=lights[i].positionRange.xyz-lo;
    vec3 d=offset-clamp(offset,vec3(0),vec3(brickEdge));
    return dot(d,d)<4.0;
}
void main() {
    uint index=gl_WorkGroupID.x,lane=gl_LocalInvocationIndex;
    if(panelHeader.y==0u || requests[index]==0u)return;
    if(lane==0u) {
        job=atomicAdd(builds,1u);
        invalid=0u;
        nearCount=0u;
    }
    barrier();
    uint budget=min(128u,131072u/panelHeader.y);
    if(job>=budget)return;
    PanelReceiver r=receivers[requests[index]-1u];
    ivec3 cell=brickCell(r.position.xyz);
    vec3 lo=vec3(cell)*brickEdge;
    if(lane<27u) {
        uvec3 point=uvec3(lane%3u,(lane/3u)%3u,lane/9u);
        PanelReceiver corner=r;
        corner.position.xyz=lo+vec3(point)*(.5*brickEdge);
        uint g=0u;
        vec3 value=vec3(0);
        for(uint i=panelHeader.x;i<panelHeader.x+panelHeader.y;++i) {
            if(densePlan.x==densePanels && i>=panelRuns[g].profileEnd.w)++g;
            if(isNear(i,lo)) {
                if(lane==0u) {
                    if(nearCount<nearLimit)nearby[nearCount]=uvec2(i,g);
                    ++nearCount;
                }
            } else value+=singlePanel(corner,i,g);
        }
        samples[lane]=value;
    }
    barrier();
    if(lane<27u) {
        vec3 t=vec3(lane%3u,(lane/3u)%3u,lane/9u)*.5;
        vec3 prediction=mix(
            mix(mix(samples[0],samples[2],t.x),mix(samples[6],samples[8],t.x),t.y),
            mix(mix(samples[18],samples[20],t.x),mix(samples[24],samples[26],t.x),t.y),t.z);
        vec3 error=abs(prediction-samples[lane]);
        if(!all(lessThanEqual(error,vec3(1e-5)+1e-4*abs(samples[lane]))))
            atomicOr(invalid,1u);
    }
    barrier();
    bool valid=invalid==0u && nearCount<=nearLimit;
    if(lane==0u) {
        if(!valid)atomicAdd(rejected,1u);
        bricks[index].cell=ivec4(cell,valid?1:-1);
        bricks[index].receiver=r;
        bricks[index].span=uvec4(panelHeader.xy,nearCount,densePlan.x);
    }
    if(valid && lane<8u)
        bricks[index].corners[lane]=vec4(samples[2u*(lane%2u)+6u*((lane/2u)%2u)+18u*(lane/4u)],0);
    if(valid && lane<nearCount)bricks[index].nearList[lane]=nearby[lane];
    // A compute barrier publishes the near list and coefficients together.
}
