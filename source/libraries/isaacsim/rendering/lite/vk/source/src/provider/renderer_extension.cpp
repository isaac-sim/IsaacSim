// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// The default: this renderer offers no extension tables of its own. A renderer
// that offers tables defines ovr_renderer_extension() in place of this file. It
// is a separate source so that such a build can leave it out: ovrtx_provider
// links every bridge object, so a second definition does not replace it there.
#include "renderer_interface.h"

extern "C" const void* ovr_renderer_extension(const char*) { return nullptr; }
