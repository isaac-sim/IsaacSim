// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "support.h"

extern "C" ovrtx_result_t provider_fetch_results(ovrtx_renderer_t* instance,
                                   ovrtx_step_result_handle_t result_handle,
                                   ovrtx_timeout_t /*timeout*/,
                                   ovrtx_render_product_set_outputs_t* out);
