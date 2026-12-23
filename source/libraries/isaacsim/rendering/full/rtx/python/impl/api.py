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

"""The RTX renderer library of the ovrtx distribution, for the renderer participant of isaacsim.rendering.manager."""

from isaacsim.rendering.manager import register_renderer_schemas

from .runtime import setup as _setup_runtime

_setup_runtime()

from isaacsim.rendering.full.rtx.bindings._bindings import RENDERER_ID, RtxConfig  # noqa: E402  # isort: skip

# Renderer schemas must be registered before the first stage reads USD schemas, so import this module early.
register_renderer_schemas(RtxConfig())

__all__ = ["RENDERER_ID", "RtxConfig"]
