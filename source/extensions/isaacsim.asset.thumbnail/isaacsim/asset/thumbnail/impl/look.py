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

"""Save a look edited on a review stage back into a SimReady setup layer."""

from __future__ import annotations

import filecmp
import shutil
from pathlib import Path

from isaacsim.asset.thumbnail.impl.asset import refresh_loaded_layer
from isaacsim.asset.thumbnail.impl.models import ThumbnailError
from pxr import Gf, Sdf, Usd, UsdGeom, UsdUtils

__all__ = ["CAMERA_PRIM_NAME", "LIGHTING_PRIM_NAME", "SETUP_PRIM_NAME", "save_look"]

#: Root prim of a SimReady setup layer and of its reference on a review stage.
SETUP_PRIM_NAME = "ThumbnailSetup"
#: Lighting rig under the setup prim. The review stage scales and centers it on the asset.
LIGHTING_PRIM_NAME = "ThumbnailLighting"
#: Camera prim: optional under the setup prim, always at the root of a review stage.
CAMERA_PRIM_NAME = "ThumbnailCamera"
_UP_AXIS_VARIANT_SET = "upAxis"
#: Eye distance of a saved setup camera. Only the direction is used when framing.
_CAMERA_REFERENCE_DISTANCE = 4.0
_TRANSFORM_OP = "xformOp:transform"


def _localize_asset_paths(layer: Sdf.Layer, base_layer: Sdf.Layer, output_dir: Path) -> None:
    """Copy files the base layer references next to the output and point the layer at the copies."""

    def localize(asset_path: str) -> str:
        if not asset_path:
            return asset_path
        source = Path(base_layer.ComputeAbsolutePath(asset_path))
        if not source.is_file():
            return asset_path
        target = output_dir / source.name
        index = 0
        while True:
            if target.is_file() and filecmp.cmp(source, target, shallow=False):
                break
            try:
                # Exclusive creation also protects files belonging to previously saved looks.
                with target.open("xb") as destination, source.open("rb") as original:
                    shutil.copyfileobj(original, destination)
                break
            except FileExistsError:
                index += 1
                target = output_dir / f"{source.stem}_{index}{source.suffix}"
        return f"./{target.name}"

    UsdUtils.ModifyAssetPaths(layer, localize)


def _ensure_spec(layer: Sdf.Layer, path: Sdf.Path, type_name: str) -> Sdf.PrimSpec:
    spec = layer.GetPrimAtPath(path)
    if spec is None:
        spec = Sdf.CreatePrimInLayer(layer, path)
        spec.specifier = Sdf.SpecifierDef
        spec.typeName = type_name
    return spec


def _write_transform(spec: Sdf.PrimSpec, matrix: Gf.Matrix4d) -> None:
    transform_attributes = [name for name in list(spec.attributes.keys()) if name.startswith("xformOp")]
    for name in transform_attributes:
        spec.RemoveProperty(spec.attributes[name])
    op = Sdf.AttributeSpec(spec, _TRANSFORM_OP, Sdf.ValueTypeNames.Matrix4d)
    op.default = matrix
    order = Sdf.AttributeSpec(spec, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform)
    order.default = [_TRANSFORM_OP]


def _copy_prim(prim: Usd.Prim, spec: Sdf.PrimSpec, local: Gf.Matrix4d | None) -> None:
    spec.active = prim.IsActive()
    schemas = prim.GetAppliedSchemas()
    if schemas:
        spec.SetInfo("apiSchemas", Sdf.TokenListOp.CreateExplicit(list(schemas)))
    for attribute in prim.GetAuthoredAttributes():
        name = attribute.GetName()
        if name.startswith("xformOp") or not attribute.HasAuthoredValue():
            continue
        attribute_spec = spec.attributes.get(name) or Sdf.AttributeSpec(spec, name, attribute.GetTypeName())
        attribute_spec.default = attribute.Get()
    if local is not None:
        _write_transform(spec, local)


def save_look(review_stage: Usd.Stage, output_path: Path, *, base_setup_layer: Path) -> Path:
    """Write the lights and camera angle of an edited review stage as a reusable setup layer.

    The result is a copy of `base_setup_layer` whose `upAxis` variant for the review stage's up axis carries the edited
    lights under `ThumbnailLighting` (moved, retuned, added or deactivated) and a `ThumbnailCamera` aimed like the review
    camera. Descendant transforms are stored relative to their parents, so the lighting hierarchy re-centers and
    re-scales on any asset. Only the camera direction is stored; framing and fill are recomputed per asset. Files the base layer
    references, such as the environment texture, are copied next to `output_path` so the look is portable.

    Args:
        review_stage: Review stage after the user's edits, for example the stage open in Thumbnail Studio.
        output_path: Setup layer to write. An existing file is replaced.
        base_setup_layer: Setup layer the review stage was built from.

    Returns:
        `output_path`.

    Raises:
        ThumbnailError: If the stage is not a review stage or the base layer cannot be read.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import default_setup_layer, save_look

            # review_stage was built with the default setup and has edited lights.
            look = save_look(
                review_stage, Path("/data/catalog-look.usda"), base_setup_layer=default_setup_layer()
            )
    """
    setup = review_stage.GetPrimAtPath(f"/{SETUP_PRIM_NAME}")
    lighting = review_stage.GetPrimAtPath(f"/{SETUP_PRIM_NAME}/{LIGHTING_PRIM_NAME}")
    camera = review_stage.GetPrimAtPath(f"/{CAMERA_PRIM_NAME}")
    if not setup or not lighting or not camera:
        raise ThumbnailError("Stage is not a thumbnail review stage: missing setup, lighting or camera prims")
    base = Sdf.Layer.FindOrOpen(Path(base_setup_layer).as_posix())
    if base is None:
        raise ThumbnailError(f"Could not open setup layer {base_setup_layer}")

    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.TransferContent(base)
    _localize_asset_paths(layer, base, output.parent)

    up_axis = str(UsdGeom.GetStageUpAxis(review_stage))
    variant_root = Sdf.Path(f"/{SETUP_PRIM_NAME}").AppendVariantSelection(_UP_AXIS_VARIANT_SET, up_axis)
    setup_spec = layer.GetPrimAtPath(f"/{SETUP_PRIM_NAME}")
    if setup_spec is None:
        raise ThumbnailError(f"Setup layer {base_setup_layer} has no /{SETUP_PRIM_NAME} prim")
    variant_set = setup_spec.variantSets.get(_UP_AXIS_VARIANT_SET) or Sdf.VariantSetSpec(
        setup_spec, _UP_AXIS_VARIANT_SET
    )
    if up_axis not in variant_set.variants:
        Sdf.VariantSpec(variant_set, up_axis)
    if _UP_AXIS_VARIANT_SET not in setup_spec.variantSetNameList.prependedItems:
        setup_spec.variantSetNameList.prependedItems.append(_UP_AXIS_VARIANT_SET)

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    lighting_path = variant_root.AppendChild(LIGHTING_PRIM_NAME)
    _ensure_spec(layer, lighting_path, lighting.GetTypeName() or "Xform")
    for prim in Usd.PrimRange(lighting, Usd.PrimAllPrimsPredicate):
        if prim == lighting:
            continue
        spec_path = lighting_path.AppendPath(prim.GetPath().MakeRelativePath(lighting.GetPath()))
        spec = _ensure_spec(layer, spec_path, prim.GetTypeName())
        local = None
        if prim.IsActive() and prim.IsA(UsdGeom.Xformable):
            parent_inverse = cache.GetLocalToWorldTransform(prim.GetParent()).GetInverse()
            local = cache.GetLocalToWorldTransform(prim) * parent_inverse
        _copy_prim(prim, spec, local)

    camera_world = cache.GetLocalToWorldTransform(camera)
    backward = Gf.Vec3d(*camera_world.GetRow3(2)).GetNormalized()
    camera_local = Gf.Matrix4d(camera_world)
    camera_local.SetRow3(3, backward * _CAMERA_REFERENCE_DISTANCE)
    camera_spec = _ensure_spec(layer, variant_root.AppendChild(CAMERA_PRIM_NAME), "Camera")
    for name in ("projection", "horizontalAperture", "verticalAperture", "clippingRange"):
        attribute = camera.GetAttribute(name)
        if attribute and attribute.HasAuthoredValue():
            attribute_spec = camera_spec.attributes.get(name) or Sdf.AttributeSpec(
                camera_spec, name, attribute.GetTypeName()
            )
            attribute_spec.default = attribute.Get()
    _write_transform(camera_spec, camera_local)

    layer.defaultPrim = SETUP_PRIM_NAME
    layer.Export(output.as_posix())
    refresh_loaded_layer(output)
    return output
