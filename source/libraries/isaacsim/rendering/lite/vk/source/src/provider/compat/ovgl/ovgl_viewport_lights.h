// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVGL_VIEWPORT_LIGHTS_H
#define OVGL_VIEWPORT_LIGHTS_H

// Reserved native OVStage roots. The provider owns these prims; scene lights
// and USD population cannot replace them. Local +Z points toward each light
// in the rendered camera's basis (right, up, toward viewer).
namespace ovgl::detail {
inline constexpr const char* kViewportLightPaths[2] = {
    "/OVRuntimeViewportKey", "/OVRuntimeViewportFill"};
}

#endif
