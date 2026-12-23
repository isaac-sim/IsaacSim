// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
struct ovgl_renderer;
// Successful scene reset/detachment ends this renderer's MDL ownership. Converted
// textures and completed output snapshots own their data independently.
// Serialized with scene preparation; other live MDL users retain the SDK.
void ovr_release_material_session(ovgl_renderer*);
