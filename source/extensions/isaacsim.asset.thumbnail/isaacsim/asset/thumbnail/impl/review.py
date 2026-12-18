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

"""Adapter over the SimReady `simready-thumbnail` review-stage builder.

The SimReady package builds the framed camera, lighting rig and ground plate. Its review-stage builder and plate
matte are not public API, so this adapter is the only place that touches them, and it accepts only the version they
were validated against.
"""

from __future__ import annotations

from dataclasses import replace
from importlib import metadata
from pathlib import Path
from types import ModuleType

import numpy as np
from isaacsim.asset.thumbnail.impl.asset import refresh_loaded_layer
from isaacsim.asset.thumbnail.impl.models import Background, ReviewStage, ThumbnailError, ThumbnailRequest
from pxr import Gf, Sdf, Usd, UsdGeom

__all__ = [
    "SUPPORTED_SIMREADY_THUMBNAIL_VERSION",
    "build_review_stage",
    "default_setup_layer",
    "matte_transparent",
    "update_review_stage",
]

#: `simready-thumbnail` version whose private review-stage builder this adapter was validated against.
SUPPORTED_SIMREADY_THUMBNAIL_VERSION = "2026.8.0"
_DISTRIBUTION = "simready-thumbnail"


def _installed_version() -> str | None:
    try:
        return metadata.version(_DISTRIBUTION)
    except metadata.PackageNotFoundError:
        pass
    # Kit loads extension pip prebundles without putting them on `sys.path`, so `importlib.metadata` cannot see them.
    # The package's `.dist-info` folder sits beside it in the prebundle; read the version from there.
    try:
        import simready.thumbnail as package
    except ImportError:
        return None
    install_root = Path(package.__file__).resolve().parents[2]
    for dist_info in sorted(install_root.glob("simready_thumbnail-*.dist-info")):
        return metadata.Distribution.at(dist_info).version
    return None


def _import_review_module() -> ModuleType:
    version = _installed_version()
    if version is not None and version != SUPPORTED_SIMREADY_THUMBNAIL_VERSION:
        raise ThumbnailError(
            f"{_DISTRIBUTION} {version} is not supported; this module requires "
            f"{SUPPORTED_SIMREADY_THUMBNAIL_VERSION} because it uses that release's review-stage builder"
        )
    try:
        from simready.thumbnail import review_stage
    except ImportError as exc:
        raise ThumbnailError(
            f"{_DISTRIBUTION}=={SUPPORTED_SIMREADY_THUMBNAIL_VERSION} is required to build thumbnail review stages"
        ) from exc
    for name in ("_prepare_review_stage", "_rgba_from_solid_plate"):
        if not hasattr(review_stage, name):
            raise ThumbnailError(f"Installed {_DISTRIBUTION} has no `{name}`; it is not the supported release")
    return review_stage


def default_setup_layer() -> Path:
    """Return the SimReady packaged setup layer used when a request names none.

    Returns:
        Path of the packaged `ThumbnailSetup` layer.

    Raises:
        ThumbnailError: If `simready-thumbnail` is missing or unsupported.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import default_setup_layer

            print(default_setup_layer())
    """
    _import_review_module()
    from simready.thumbnail.usd_setup import DEFAULT_THUMBNAIL_SETUP_PATH

    return Path(DEFAULT_THUMBNAIL_SETUP_PATH)


def build_review_stage(
    stub_path: Path, request: ThumbnailRequest, review_path: Path, *, keep_asset_lights: bool
) -> ReviewStage:
    """Write the SimReady review stage for a capture stub.

    Args:
        stub_path: Capture stub from `write_capture_stub`.
        request: Thumbnail request; supplies size, fill, background and setup layer.
        review_path: Layer to write. An existing file is replaced.
        keep_asset_lights: Keep the asset's own lights in the review stage.

    Returns:
        The written review stage.

    Raises:
        ThumbnailError: If `simready-thumbnail` is missing or unsupported, or the review stage cannot be built.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import ThumbnailRequest, build_review_stage

            # stub.usda was prepared with write_capture_stub.
            review = build_review_stage(
                Path("/tmp/stub.usda"), ThumbnailRequest(Path("/data/robot.usd")),
                Path("/tmp/review.usda"), keep_asset_lights=False,
            )
    """
    review_stage = _import_review_module()
    from simready.thumbnail import ThumbnailBackgroundPreset

    prepared = review_stage._prepare_review_stage(
        Path(stub_path),
        request.resolution.width,
        request.resolution.height,
        float(request.fill_percent),
        ThumbnailBackgroundPreset(request.background.value),
        usd_setup_path=request.setup_layer,
        keep_asset_lights=keep_asset_lights,
        include_asset_reference=True,
        log_prefix="IsaacSim",
    )
    if prepared is None:
        raise ThumbnailError(f"Could not build a thumbnail review stage for {stub_path}")
    layer_text, camera_path, ground_free, plate_srgb = prepared
    path = Path(review_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(layer_text, encoding="utf-8")
    refresh_loaded_layer(path)
    return ReviewStage(
        layer_path=path, camera_path=str(camera_path), transparent=bool(ground_free), plate_srgb=float(plate_srgb)
    )


def matte_transparent(pixels: np.ndarray, plate_srgb: float) -> np.ndarray:
    """Preserve RGBA coverage, or matte an RGB capture rendered over a solid plate.

    Args:
        pixels: `(height, width, 3|4)` `uint8` capture of a transparent-background review stage.
        plate_srgb: `ReviewStage.plate_srgb` of that stage.

    Returns:
        `(height, width, 4)` `uint8` RGBA image.

    Raises:
        ThumbnailError: If `simready-thumbnail` is missing or unsupported.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import matte_transparent

            # review is the ReviewStage used to capture pixels; RGBA coverage is preserved.
            rgba = matte_transparent(pixels, review.plate_srgb)
    """
    pixels = np.asarray(pixels)
    if pixels.ndim == 3 and pixels.shape[2] == 4:
        return np.ascontiguousarray(pixels).copy()
    review_stage = _import_review_module()
    rgb = np.ascontiguousarray(np.asarray(pixels)[..., :3])
    return review_stage._rgba_from_solid_plate(np, rgb, plate_srgb)


def _review_asset_geometry(stage: Usd.Stage, module: ModuleType) -> tuple[Gf.Range3d, list[Usd.Prim]]:
    """Match the builder's visible-mesh bounds, including proxy geometry, in the edited stage."""
    asset = stage.GetPrimAtPath("/World/Asset")
    if not asset:
        raise ThumbnailError("The thumbnail asset is missing; open Thumbnail Studio again")
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
        useExtentsHint=True,
    )
    meshes = [
        prim for prim in module._visible_mesh_prims(Usd, UsdGeom, stage) if prim.GetPath().HasPrefix(asset.GetPath())
    ]
    box = Gf.Range3d()
    for prim in meshes:
        box.UnionWith(cache.ComputeWorldBound(prim).ComputeAlignedRange())
    if box.IsEmpty():
        box = cache.ComputeWorldBound(asset).ComputeAlignedRange()
    if box.IsEmpty() or not np.isfinite([box.GetMin(), box.GetMax()]).all():
        raise ThumbnailError("The thumbnail asset has no finite visible bounds; restore its geometry before updating")
    return box, meshes


def _projected_asset_span(camera: UsdGeom.Camera, box: Gf.Range3d, meshes: list[Usd.Prim]) -> np.ndarray:
    """Measure visible mesh vertices in the current camera, falling back to the asset bounds."""
    inverse = np.asarray(UsdGeom.Xformable(camera).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse())
    projected = []
    for prim in meshes:
        points = UsdGeom.Mesh(prim).GetPointsAttr().Get()
        if points is not None and len(points):
            transform = (
                np.asarray(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())) @ inverse
            )
            projected.append(np.asarray(points) @ transform[:3, :2] + transform[3, :2])
    if not projected:
        corners = np.asarray([box.GetCorner(i) for i in range(8)])
        projected.append(corners @ inverse[:3, :2] + inverse[3, :2])
    return np.ptp(np.concatenate(projected), axis=0)


def update_review_stage(
    stage: Usd.Stage, review: ReviewStage, previous: ThumbnailRequest, request: ThumbnailRequest
) -> ReviewStage:
    """Apply image settings to an open review stage without replacing camera or lighting edits.

    Fill scales the current camera apertures; aspect changes preserve the asset's current projected fill.
    Camera pose, manual zoom and aperture offsets are preserved. Asset-light toggles belong to the host's capture stub.

    Args:
        stage: Open review stage.
        review: Metadata for that stage.
        previous: Last applied options.
        request: New options for the same asset and setup layer.

    Returns:
        Updated background metadata for capture.

    Raises:
        ThumbnailError: If the asset or setup changed, or the review camera is missing.

    Example:

        .. code-block:: python

            from dataclasses import replace
            from isaacsim.asset.thumbnail import update_review_stage

            # stage, review and request describe an existing review scene.
            updated = replace(request, fill_percent=60)
            review = update_review_stage(stage, review, request, updated)
    """
    if (request.asset_path, request.setup_layer) != (previous.asset_path, previous.setup_layer):
        raise ThumbnailError("Asset or look changed; select Open to load it before capturing")
    camera = UsdGeom.Camera(stage.GetPrimAtPath(review.camera_path))
    if not camera:
        raise ThumbnailError("The thumbnail camera is missing; open Thumbnail Studio again")
    framing_changed = request.resolution != previous.resolution or request.fill_percent != previous.fill_percent
    background_changed = request.background != previous.background
    if not framing_changed and not background_changed:
        return review

    module = _import_review_module()
    from simready.thumbnail import ThumbnailBackgroundPreset

    box, meshes = _review_asset_geometry(stage, module)
    horizontal = camera.GetHorizontalApertureAttr().Get()
    vertical = camera.GetVerticalApertureAttr().Get()
    old_aspect = previous.resolution.width / previous.resolution.height
    aspect = request.resolution.width / request.resolution.height
    if aspect != old_aspect:
        content = _projected_asset_span(camera, box, meshes)
        # Retain the actual fill (including the user's zoom), even when the limiting image axis switches.
        coverage = max(content[0] / (horizontal / 10), content[1] / (vertical / 10))
        if coverage > 0:
            vertical = 10 * max(content[0] / aspect, content[1]) / coverage
            horizontal = vertical * aspect
    if framing_changed:
        scale = previous.fill_percent / request.fill_percent
        horizontal, vertical = horizontal * scale, vertical * scale

    preset = ThumbnailBackgroundPreset(request.background.value)
    plate = module.scene_background_display_srgb(preset)
    transparent = request.background is Background.TRANSPARENT
    ground_layer = None
    if not transparent:
        # Size the plate for the current camera, including manually edited pose, and the new aperture.
        center, radius = box.GetMidpoint(), max(box.GetSize()) / 2
        up_axis = str(UsdGeom.GetStageUpAxis(stage))
        rows = np.asarray(UsdGeom.Xformable(camera).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        footprint = module._ground_footprint_half_extent(
            np, center, up_axis, rows, horizontal, vertical, module._ground_height(box.GetMin(), up_axis, radius)
        )
        ground_layer = Sdf.Layer.CreateAnonymous(".usda")
        ground_layer.ImportFromString(
            "#usda 1.0\n"
            + module._ground_plane_usda(
                center,
                box.GetMin(),
                box.GetMax(),
                up_axis,
                radius,
                plate,
                visible_span=max(horizontal, vertical) / 10,
                footprint_half_extent=footprint,
            )
        )

    with Usd.EditContext(stage, stage.GetRootLayer()):
        if framing_changed:
            camera.GetHorizontalApertureAttr().Set(horizontal)
            camera.GetVerticalApertureAttr().Set(vertical)
        stage.GetPrimAtPath("/ThumbnailSetup").GetVariantSet("background").SetVariantSelection(preset.value)
        if ground_layer is not None:
            for path in ("/SimReadyGroundMaterial", "/SimReadyGroundPlane"):
                Sdf.CopySpec(ground_layer, path, stage.GetRootLayer(), path)
        ground = stage.GetPrimAtPath("/SimReadyGroundPlane")
        if ground:
            ground.SetActive(not transparent)
    return replace(review, transparent=transparent, plate_srgb=float(plate))
