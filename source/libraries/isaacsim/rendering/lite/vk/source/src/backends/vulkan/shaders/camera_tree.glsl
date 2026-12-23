// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Shared preorder hierarchy, traversed only for unresolved surviving bounds.
// Escape links avoid a per-thread stack and do not expand instance x leaf work.
layout(binding=6,std430) readonly buffer Geometry { Record nodes[]; };
shared uint commandScan[64];
uint scanCommands(uint value) {
    uint lane=gl_LocalInvocationID.x;
    commandScan[lane]=value;barrier();
    for(uint step=1u;step<64u;step*=2u) {
        uint add=lane>=step?commandScan[lane-step]:0u;
        barrier();commandScan[lane]+=add;barrier();
    }
    return commandScan[lane];
}
uint geometryRuns(Record r, bool testFrustum, bool testOcclusion, out uvec2 runs[8], out uint limits) {
    limits=0u; // Diagnostic reason high bits: traversal budget, range capacity.
    uint count=0u,at=r.draw.w,stop=nodes[at].draw.z;
    uint end=r.draw.x+r.draw.y;
    uint insideUntil=testFrustum?0u:stop,frontUntil=testOcclusion?0u:stop;
    uint visited=0u;
    while(at<stop) {
        Record node=nodes[at];
        uint first=max(r.draw.x,node.draw.x),last=min(end,node.draw.x+node.draw.y);
        if(first>=last){at=node.draw.z;continue;}
        // Bound serial work per invocation: unresolved geometry remains visible.
        // This is a refinement budget, never a candidate/visibility capacity.
        if(++visited>64u) {
            limits|=256u;
            last=end;
            if(count!=0u && runs[count-1u].x+runs[count-1u].y==first)
                runs[count-1u].y=last-runs[count-1u].x;
            else if(count<camera.work.w) runs[count++]=uvec2(first,last-first);
            else {limits|=512u;runs[0]=r.draw.xy;count=1u;}
            return count;
        }
        uint visibility=at<insideUntil?2u:classifyBounds(node.lower,node.upper,r.draw.z);
        if(visibility==0u){at=node.draw.z;continue;}
        if(visibility==2u)insideUntil=max(insideUntil,node.draw.z);
        bool front=true;
#ifdef OVR_CAMERA_OCCLUSION
        if(at>=frontUntil) {
            Record bound=node;bound.draw.z=r.draw.z;
            // Children refine unresolved bounds instead of repeating a large
            // depth rectangle. Every queried cell still contributes.
            uint reason=occlusionReason(bound,4,front);
            if(reason==6u){at=node.draw.z;continue;}
            if(front)frontUntil=node.draw.z;
        }
#endif
        if(node.draw.w==0u && (visibility!=2u || !front)){++at;continue;}
        // Adjacent visible subtrees become a single original-order draw.
        if(count!=0u && runs[count-1u].x+runs[count-1u].y==first)
            runs[count-1u].y=last-runs[count-1u].x;
        else {
            if(count==camera.work.w) {
                limits|=512u;
                runs[0]=r.draw.xy;return 1u; // Conservative bounded overflow.
            }
            runs[count++]=uvec2(first,last-first);
        }
        at=node.draw.z;
    }
    return count;
}
