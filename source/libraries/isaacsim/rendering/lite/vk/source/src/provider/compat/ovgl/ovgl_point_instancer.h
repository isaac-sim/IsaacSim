// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVGL_POINT_INSTANCER_H
#define OVGL_POINT_INSTANCER_H

#include <ovstage/ovstage.h>

#include "gl_core/scene.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Bound compact placement storage and source-array reads. The legacy
 * OVGL_MAX_CPU_POINT_INSTANCES override remains a strict lower/upper limit. */
enum {
    OVGL_POINT_INSTANCER_DEFAULT_CPU_LIMIT = 1000000,
    OVGL_POINT_INSTANCER_ABSOLUTE_CPU_LIMIT = 1000000,
};

/* Collect official OVStage PointInstancers into compact placement records.
 * The base scene must already contain every ordinary Gprim, including the
 * relationship targets used as prototypes.  External prototypes remain
 * ordinary draws; prototypes below their owning PointInstancer are hidden and
 * exist only through the generated placements. */
int ovgl_expand_point_instancers(
    ovstage_instance_t* stage, ovstage_ordinal_t ordinal, Scene* scene);

const char* ovgl_point_instancer_last_error(void);

#ifdef __cplusplus
}
#endif

#endif /* OVGL_POINT_INSTANCER_H */
