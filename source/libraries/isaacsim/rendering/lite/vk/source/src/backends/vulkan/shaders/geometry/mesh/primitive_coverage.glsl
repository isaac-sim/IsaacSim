// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_MESH_PRIMITIVE_COVERAGE_GLSL
#define OVR_MESH_PRIMITIVE_COVERAGE_GLSL
// Bounds include raster coordinate rounding plus floating-point projection
// error. Only known standard sample patterns are eligible. No edge equations,
// top-left rule approximation, area threshold or arbitrary subpixel discard.
bool meshBoundsContainSample(vec2 lo, vec2 hi, uint samples) {
    if (samples == 1u)
        return all(lessThanEqual(ceil(lo - .5), floor(hi - .5)));
    const vec2 locations[4] = vec2[4](vec2(.375, .125), vec2(.875, .375),
                                     vec2(.125, .625), vec2(.625, .875));
    for (uint i = 0; i < 4u; ++i)
        if (all(lessThanEqual(ceil(lo - locations[i]), floor(hi - locations[i]))))
            return true;
    return false;
}
vec3 meshRasterPosition(vec4 clip, vec2 extent) {
    // Keep clipping-plane crossings and non-finite coordinates. After this
    // test, projection is monotonic on the triangle and its vertex box bounds
    // every covered sample. A negative-height viewport flips Y.
    if (any(isnan(clip)) || any(isinf(clip)) || clip.w <= 1e-6 ||
        clip.z < 0 || clip.z > clip.w)
        return vec3(0);
    vec2 p = (clip.xy / clip.w * vec2(.5, -.5) + .5) * extent;
    // Well outside the viewport, very large projections do not have useful
    // float raster precision. Leave their clipping to fixed-function hardware.
    if (any(greaterThan(abs(p), extent * 2.0)))
        return vec3(0);
    return vec3(p, 1);
}
bool meshPrimitiveMayCover(vec3 a, vec3 b, vec3 c, vec2 extent,
                          float subpixelGuard, uint samples) {
    if ((samples != 1u && samples != 4u) || a.z == 0 || b.z == 0 || c.z == 0)
        return true;
    vec2 lo = min(a.xy, min(b.xy, c.xy)), hi = max(a.xy, max(b.xy, c.xy));
    vec2 guard = vec2(subpixelGuard) +
                 16.0 * 1.1920929e-7 * extent;
    return meshBoundsContainSample(lo - guard, hi + guard, samples);
}
#endif
