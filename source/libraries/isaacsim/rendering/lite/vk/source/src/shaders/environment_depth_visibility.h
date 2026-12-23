// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_ENVIRONMENT_DEPTH_VISIBILITY
#define OVR_ENVIRONMENT_DEPTH_VISIBILITY
// Directional captures enclose casters, not every possible receiver. A point
// behind their far plane may still be shadowed. Only the projected footprint
// and near plane can prove that a capture cannot occlude the point.
bool environmentCaptureOutside(vec3 point) {
    return any(lessThan(point,vec3(-1,-1,0))) || any(greaterThan(point.xy,vec2(1)));
}
float environmentCaptureVisible(float receiverDepth,float casterDepth) {
    // Depth one is the cleared/empty texel. Capture fitting pads actual caster
    // extents, so empty rays stay visible even behind the fitted far plane.
    return casterDepth>=1 || receiverDepth-2e-5<=casterDepth?1:0;
}
#endif
