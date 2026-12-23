// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "renderer_interface.h"

namespace ovr::lighting {
// Internal adapter seam; does not modify the borrowed camera ABI.
ovgl_result_t setExposure(ovgl_renderer_t*, float linearScale);
}
