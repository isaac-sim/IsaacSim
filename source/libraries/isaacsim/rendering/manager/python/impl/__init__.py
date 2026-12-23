# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Renderer participant that renders an OVStage simulation with any OVRTX C ABI library, and its frames."""

import atexit
import gc
import importlib

# The OVStage adapter owns OVStage initialization, which renderers attach to.
importlib.import_module("isaacsim.usd.ovstage")

from isaacsim.rendering.manager.bindings._bindings import (  # noqa: E402  # isort: skip
    PICK_REQUEST_ATTRIBUTE,
    PICK_RESULT_ATTRIBUTE,
    FrameDevice,
    PickRequest,
    PickResult,
    Renderer,
    RendererConfig,
    StageRenderer,
    make_renderer,
    read_pick,
    register_renderer_schemas,
    release_renderer_system,
    request_pick,
)


def _release_renderer_system_at_exit() -> None:
    """Release frames and renderers that only garbage holds, then the renderer systems."""
    gc.collect()
    release_renderer_system()


# Renderer systems cannot be shut down during process exit; interpreter exit handlers run before it. Viewports and
# frames still referenced then keep a system alive until they are destroyed.
atexit.register(_release_renderer_system_at_exit)

__all__ = [
    "FrameDevice",
    "PICK_REQUEST_ATTRIBUTE",
    "PICK_RESULT_ATTRIBUTE",
    "PickRequest",
    "PickResult",
    "Renderer",
    "RendererConfig",
    "StageRenderer",
    "make_renderer",
    "read_pick",
    "register_renderer_schemas",
    "release_renderer_system",
    "request_pick",
]
