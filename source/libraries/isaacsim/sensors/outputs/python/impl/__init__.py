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

"""Reading of the runtime output attributes that sensors publish on their RenderVars."""

from __future__ import annotations

from isaacsim.sensors.outputs.bindings._bindings import (
    SIMPLE_FIELD,
    OutputField,
    OutputFieldStatus,
    OutputFrame,
    OutputFrames,
    OutputFrameStatus,
    OutputSelection,
    read_output_frames,
)

__all__ = [
    "OutputField",
    "OutputFieldStatus",
    "OutputFrame",
    "OutputFrames",
    "OutputFrameStatus",
    "OutputSelection",
    "SIMPLE_FIELD",
    "read_output_frames",
]
