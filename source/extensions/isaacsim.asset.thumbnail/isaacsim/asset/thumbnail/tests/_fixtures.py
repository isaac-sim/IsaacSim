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

"""Synthetic assets and images shared by the thumbnail tests."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdLux


def write_asset(path: Path, *, stray_ground: bool = False, dome_light: bool = False, default_prim: bool = True) -> Path:
    """Write a small Z-up asset: a cube under `/Robot`, optionally with a stray ground plane and a dome light."""
    stage = Usd.Stage.CreateNew(path.as_posix())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    robot = UsdGeom.Xform.Define(stage, "/Robot")
    UsdGeom.Cube.Define(stage, "/Robot/Body").GetSizeAttr().Set(0.2)
    if dome_light:
        UsdLux.DomeLight.Define(stage, "/Robot/Lights/Dome")
    if stray_ground:
        UsdGeom.Mesh.Define(stage, "/World/GroundPlane")
    if default_prim:
        stage.SetDefaultPrim(robot.GetPrim())
    stage.GetRootLayer().Save()
    return path


def gradient_plate(height: int = 64, width: int = 64) -> np.ndarray:
    """Smooth vignette-like plate with no asset, as an empty render looks."""
    rows = np.linspace(20, 40, height, dtype=np.float32)[:, None]
    cols = np.linspace(0, 6, width, dtype=np.float32)[None, :]
    luma = (rows + cols).astype(np.uint8)
    return np.repeat(luma[..., None], 3, axis=2)


def plate_with_asset(height: int = 64, width: int = 64, *, size: int = 32) -> np.ndarray:
    """Plate with a textured square in the middle, as a rendered asset looks."""
    image = gradient_plate(height, width)
    top, left = (height - size) // 2, (width - size) // 2
    checker = (np.indices((size, size)).sum(axis=0) % 2 * 200 + 30).astype(np.uint8)
    image[top : top + size, left : left + size] = checker[..., None]
    return image
