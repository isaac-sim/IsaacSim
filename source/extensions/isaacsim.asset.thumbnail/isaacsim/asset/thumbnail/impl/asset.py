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

"""Asset preflight and the capture stub that isolates an asset's default prim."""

from __future__ import annotations

from pathlib import Path

from isaacsim.asset.thumbnail.impl.models import AssetReport, ThumbnailError
from pxr import Sdf, Usd, UsdGeom, UsdLux

__all__ = ["STUB_PRIM_PATH", "inspect_asset", "refresh_loaded_layer", "write_capture_stub"]

#: Prim that references the asset's default prim inside the capture stub.
STUB_PRIM_PATH = "/Asset"


def refresh_loaded_layer(layer_path: Path) -> None:
    """Reload a layer file that was rewritten while an earlier copy is open in this process.

    USD's layer registry returns the already-loaded copy when the same path is opened again, so a rewritten stub or
    review layer would otherwise render stale content in a long-lived host such as Kit.

    Args:
        layer_path: File that was just written.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import refresh_loaded_layer

            refresh_loaded_layer(Path("/data/review.usda"))
    """
    loaded = Sdf.Layer.Find(Path(layer_path).as_posix())
    if loaded is not None:
        loaded.Reload(force=True)


def _is_light(prim: Usd.Prim) -> bool:
    return prim.HasAPI(UsdLux.LightAPI) or prim.IsA(UsdLux.BoundableLightBase) or prim.IsA(UsdLux.NonboundableLightBase)


def inspect_asset(asset_path: Path) -> AssetReport:
    """Read the facts that affect thumbnail framing and lighting.

    Args:
        asset_path: Local USD file.

    Returns:
        The asset's default prim, stage metrics, stray root prims and light prims.

    Raises:
        ThumbnailError: If the file is missing, cannot be opened as USD, or has no valid default prim.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import inspect_asset

            report = inspect_asset(Path("/data/robot.usd"))
            print(report.default_prim)
    """
    path = Path(asset_path)
    if not path.is_file():
        raise ThumbnailError(f"Asset file not found: {path}")
    try:
        stage = Usd.Stage.Open(path.as_posix())
    except Exception as exc:  # noqa: BLE001 - pxr raises Tf errors of several types
        raise ThumbnailError(f"Could not open USD asset {path}: {exc}") from exc
    if stage is None:
        raise ThumbnailError(f"Could not open USD asset {path}")
    default_prim = stage.GetDefaultPrim()
    if not default_prim or not default_prim.IsValid():
        raise ThumbnailError(f"Asset {path} has no default prim; thumbnails render the default prim only")

    stray = tuple(
        str(prim.GetPath()) for prim in stage.GetPseudoRoot().GetChildren() if prim != default_prim and prim.IsActive()
    )
    lights = tuple(
        str(prim.GetPath())
        for prim in Usd.PrimRange(default_prim, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate))
        if _is_light(prim)
    )
    return AssetReport(
        default_prim=str(default_prim.GetPath()),
        up_axis=str(UsdGeom.GetStageUpAxis(stage)),
        meters_per_unit=float(UsdGeom.GetStageMetersPerUnit(stage)),
        stray_root_prims=stray,
        light_prims=lights,
    )


def write_capture_stub(asset_path: Path, report: AssetReport, stub_path: Path, *, deactivate_lights: bool) -> Path:
    """Write a local layer that brings in only the asset's default prim.

    The renderer frames and draws whatever the stub composes. Referencing the default prim drops stray root prims,
    such as a physics ground plane authored beside a robot, that would otherwise shrink the asset to a few pixels.
    Deactivating the asset's lights here, rather than in the review stage, avoids a renderer path that returns an
    empty frame when a referenced light is deactivated from a stronger layer.

    Args:
        asset_path: Local USD file to reference.
        report: Preflight result for `asset_path`.
        stub_path: Layer to create. An existing file is replaced.
        deactivate_lights: Deactivate every light in `report.light_prims`.

    Returns:
        `stub_path`.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import inspect_asset, write_capture_stub

            asset = Path("/data/robot.usd")
            stub = write_capture_stub(asset, inspect_asset(asset), Path("/tmp/stub.usda"), deactivate_lights=True)
    """
    stub = Path(stub_path)
    stub.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.defaultPrim = STUB_PRIM_PATH.lstrip("/")
    layer.pseudoRoot.SetInfo(UsdGeom.Tokens.upAxis, report.up_axis)
    layer.pseudoRoot.SetInfo(UsdGeom.Tokens.metersPerUnit, report.meters_per_unit)

    root = Sdf.CreatePrimInLayer(layer, STUB_PRIM_PATH)
    root.specifier = Sdf.SpecifierDef
    root.referenceList.Prepend(Sdf.Reference(Path(asset_path).absolute().as_posix(), report.default_prim))

    if deactivate_lights and report.light_prims:
        stage = Usd.Stage.Open(layer)
        for light in report.light_prims:
            relative = Sdf.Path(light).MakeRelativePath(Sdf.Path(report.default_prim))
            if relative == Sdf.Path.reflexiveRelativePath:
                # The default prim itself is a light; deactivating it would remove the whole asset.
                continue
            path = Sdf.Path(STUB_PRIM_PATH).AppendPath(relative)
            # Opinions below an instance boundary are ignored. Open only this light's instance ancestors in the stub.
            for ancestor in path.GetPrefixes()[:-1]:
                prim = stage.GetPrimAtPath(ancestor)
                if prim and prim.IsInstance():
                    prim.SetInstanceable(False)
            spec = Sdf.CreatePrimInLayer(layer, path)
            spec.active = False

    layer.Export(stub.as_posix())
    refresh_loaded_layer(stub)
    return stub
