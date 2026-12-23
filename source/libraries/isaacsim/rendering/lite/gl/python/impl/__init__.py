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

"""The lite-tier OpenGL renderer library: a lightweight raster camera renderer.

It renders color and depth without CUDA, and loads no RTX runtime. For lidars, radars and path tracing, use
``isaacsim.rendering.full.rtx``.
"""

import isaacsim.rendering.manager  # noqa: F401
from isaacsim.rendering.lite.gl.impl.runtime import setup as _setup

_setup()
from isaacsim.rendering.lite.gl.bindings._bindings import RENDERER_ID, GlConfig  # noqa: E402

__all__ = ["GlConfig", "RENDERER_ID"]
