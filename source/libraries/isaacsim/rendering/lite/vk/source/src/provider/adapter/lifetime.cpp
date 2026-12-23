// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

ovgl_renderer::~ovgl_renderer() {
    std::lock_guard lock(sceneMutex);
    ovgl_scene_free(&scene);
    // Serialize last-user SDK shutdown with all scene/material preparation.
    materialSession.reset();
  }
