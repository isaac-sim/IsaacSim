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

"""Apply configured offsets between an OpenXR aim frame and a tracked tool."""

from __future__ import annotations

from collections.abc import Sequence

from pxr import Gf


def offset_target_position(
    position: Sequence[float], orientation_xyzw: Sequence[float] | None, translation: Sequence[float]
) -> tuple[float, float, float]:
    """Rotate a controller-local translation into the incoming target's world frame.

    Args:
        position: Incoming world target position.
        orientation_xyzw: Incoming aim orientation, before tool rotation offsets.
        translation: Offset in the controller's aim frame, in stage units.

    Returns:
        Offset world position; unchanged when no orientation is available.
    """
    if orientation_xyzw is None:
        return tuple(position)
    x, y, z, w = orientation_xyzw
    rotation = Gf.Rotation(Gf.Quatd(float(w), float(x), float(y), float(z)).GetNormalized())
    delta = rotation.TransformDir(Gf.Vec3d(*translation))
    return tuple(float(value + shift) for value, shift in zip(position, delta))
