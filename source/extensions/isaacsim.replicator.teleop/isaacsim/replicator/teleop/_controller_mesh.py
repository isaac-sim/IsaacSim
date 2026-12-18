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

"""Resolve installed controller assets and express their geometry in the OpenXR aim frame."""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

from pxr import Gf, Usd, UsdGeom


def create_controller_mesh(stage: Usd.Stage, path: str, side: str) -> None:
    """Reference physical-size controller geometry with its aim attachment at the parent origin.

    Args:
        stage: Destination stage and current visualization edit target.
        path: Geometry wrapper under the aim-frame prim.
        side: Left or right controller model.

    Raises:
        ValueError: If no installed controller model can be used.
    """
    model = _resolve_controller_model_path(side)
    if model is None:
        raise ValueError("Controller meshes are unavailable; install the Kit XR controller assets.")
    transform = Gf.Matrix4d(_read_controller_model_transform(model))
    transform *= Gf.Matrix4d().SetScale(1.0 / UsdGeom.GetStageMetersPerUnit(stage))
    # The authored root transform and aim attachment must remain intact.
    wrapper = UsdGeom.Xform.Define(stage, path)
    wrapper.MakeMatrixXform().Set(transform)
    asset = UsdGeom.Xform.Define(stage, f"{path}/Asset").GetPrim()
    if not asset.GetReferences().AddReference(model):
        raise ValueError(f"Cannot reference controller model '{model}'.")


_XR_EXTENSION = "omni.kit.xr.core"
_MODEL_PATHS = {
    "left": "xrassets/xrasset.quest.controllers.v3/q2_left/model.usd",
    "right": "xrassets/xrasset.quest.controllers.v3/q2_right/model.usd",
}


def _resolve_controller_model_path(side: str) -> str | None:
    """Find Kit's generic controller asset without enabling the XR extension.

    Args:
        side: Hand identifier, ``left`` or ``right``.

    Returns:
        Local model path, or ``None`` when the hand or asset is unavailable.
    """
    relative_path = _MODEL_PATHS.get(side)
    if relative_path is None:
        return None

    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    enabled_id = manager.get_enabled_extension_id(_XR_EXTENSION)
    extension_ids = [enabled_id] if enabled_id else []
    extension_ids.extend(
        item["id"] for item in manager.get_extensions() if item["name"] == _XR_EXTENSION and item["id"] != enabled_id
    )
    for extension_id in extension_ids:
        extension_path = manager.get_extension_path(extension_id)
        if extension_path:
            path = Path(extension_path) / relative_path
            if path.is_file():
                return str(path)
    return None


@lru_cache(maxsize=8)
def _read_controller_model_transform(path: str) -> Gf.Matrix4d:
    """Read the asset-to-aim transform in meters for a wrapper around the referenced root.

    Args:
        path: Local controller model with a default prim and an aim attachment.

    Returns:
        Transform from the source stage into the OpenXR aim frame in meters.

    Raises:
        ValueError: If the model has no valid root or invertible aim attachment.
        RuntimeError: If USD cannot read the model.
    """
    stage = Usd.Stage.Open(path)
    if stage is None:
        raise ValueError(f"Cannot open controller model '{path}'")
    root = stage.GetDefaultPrim()
    if not root:
        raise ValueError(f"Controller model '{path}' has no default prim")
    aim = stage.GetPrimAtPath(root.GetPath().AppendPath("Attachments/aim"))
    if not aim or not UsdGeom.Xformable(aim):
        raise ValueError(f"Controller model '{path}' has no aim attachment")
    aim_transform = UsdGeom.XformCache().GetLocalToWorldTransform(aim)
    if abs(aim_transform.GetDeterminant()) < 1e-12:
        raise ValueError(f"Controller model '{path}' has a singular aim transform")
    scale = Gf.Matrix4d().SetScale(UsdGeom.GetStageMetersPerUnit(stage))
    return aim_transform.GetInverse() * scale
