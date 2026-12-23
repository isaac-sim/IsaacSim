// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include "gl/Scene.h"

#include <ovstage/ovstage.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Limits on the number of CPU-expanded point instances; each generated draw
     * deep-copies its prototype geometry. ISAACSIM_LITE_GL_MAX_CPU_POINT_INSTANCES overrides
     * the default with a decimal integer in [1, absolute limit]; any other value
     * fails the expansion when the stage has any included PointInstancer. */
    enum
    {
        ISAACSIM_LITE_GL_POINT_INSTANCER_DEFAULT_CPU_LIMIT = 20000,
        ISAACSIM_LITE_GL_POINT_INSTANCER_ABSOLUTE_CPU_LIMIT = 100000,
    };

    /* Expand portable ovstage PointInstancers into heap-owned SceneMesh draws.
     * The base scene must already contain every ordinary Gprim, including the
     * relationship targets used as prototypes.  External prototypes remain
     * ordinary draws; prototypes below their owning PointInstancer are hidden and
     * exist only through the generated placements. */
    int liteGlExpandPointInstancers(ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* scene);

    const char* liteGlPointInstancerLastError(void);

#ifdef __cplusplus
}
#endif
