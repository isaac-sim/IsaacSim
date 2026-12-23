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

"""A root layer that sublayers a scene and carries the scene's own stage metadata."""

from __future__ import annotations

import os
import re
from pathlib import Path
from typing import TYPE_CHECKING, Any
from urllib.parse import urlsplit
from urllib.request import url2pathname

if TYPE_CHECKING:
    import pxr

__all__ = ["make_scene_root_layer"]

# The stage metadata that the root layer takes from a scene that only OVStage's native resolver opens, with USD's
# fallback for each: the default prim, the up axis, the units and the timeline. timeCodesPerSecond falls back to
# framesPerSecond, as USD reads it.
_NATIVE_FALLBACKS: dict[str, Any] = {
    "defaultPrim": "",
    "upAxis": "Y",
    "metersPerUnit": 0.01,
    "kilogramsPerUnit": 1.0,
    "timeCodesPerSecond": 24.0,
    "framesPerSecond": 24.0,
    "startTimeCode": 0.0,
    "endTimeCode": 0.0,
}

# Root-layer fields that name the layer's own sublayers, which the root layer sets itself.
_SUBLAYER_FIELDS = ("subLayers", "subLayerOffsets")


def make_scene_root_layer(scene: str | os.PathLike[str]) -> pxr.Sdf.Layer:
    """Make a root layer that sublayers a scene and carries the scene's own root-layer stage metadata.

    USD reads stage metadata, such as the up axis, the units, the default prim and the timeline, from a stage's root
    layer only: it does not compose the metadata of sublayers. A root layer that only sublayers a scene would read as
    Y-up in centimeters, whatever the scene authors. This layer copies the scene's root-layer metadata onto itself, as
    the scene authors it, so that the composed stage reads the scene's own axis and units. It does not write the
    simulation stage convention: a scene that is not Z-up in meters and kilograms gives a stage that is not either,
    and OVStage refuses that stage when a context creates it or a simulation takes it.

    Add prims to the layer, then export it, or open it with a context, such as
    ``make_usd_context(Backend.OVSTAGE).create_from_string(layer.ExportToString())``.

    A local scene, given as a path or a ``file://`` URL, is read with OpenUSD, and every field of its root layer is
    copied except its own sublayers; a field it does not author stays unauthored. A one-letter scheme, as in
    ``C:/scene.usda``, is a Windows drive letter, not a URL. A scene at another URL, such as ``https://`` or
    ``omniverse://``, is read through OVStage's native resolver, on a private OVStage stage that holds only its
    metadata. That read does not check the simulation stage convention, since it does not make a simulation stage. It
    copies only the default prim, the up axis, the units, ``timeCodesPerSecond``, ``framesPerSecond``,
    ``startTimeCode`` and ``endTimeCode``, and only the values that differ from USD's fallback, so that the composed
    stage reads the same values as for the same scene on disk. OVStage does not report whether a field is authored,
    so one case differs: a scene that authors ``timeCodesPerSecond = 24`` beside another ``framesPerSecond``, such as
    30, reads as one without ``timeCodesPerSecond``. The stage then takes ``timeCodesPerSecond`` 30 from
    ``framesPerSecond``, and USD retimes the scene's samples to it: samples at 24 and 48 compose at 30 and 60. Only a
    context whose backend resolves the URL, such as an OVStage one, composes the scene from that sublayer; OpenUSD
    skips a sublayer that its resolver cannot open.

    Reading a URL scene populates an OVStage stage, and after the first population of a process OVStage takes no new
    USD schema. Register custom schemas, such as with ``ovstage.population.register_usd_schemas()``, before the first
    URL scene is read, as before the first OVStage stage is created. The schemas that ``isaacsim.usd.ovstage`` bundles
    are registered before the read.

    Args:
        scene: Path of a local USD file, absolute or relative to the working directory, a ``file://`` URL, or a URL
            that OVStage's native resolver opens.

    Returns:
        A new anonymous layer whose only sublayer is the scene, as an absolute path for a local scene and as given
        for another URL, with the scene's stage metadata.

    Raises:
        RuntimeError: The scene cannot be opened, or a local scene cannot be parsed.

    Example:

    .. code-block:: python

        >>> from isaacsim.context.usd import make_scene_root_layer
        >>> from pxr import Sdf
        >>> layer = make_scene_root_layer("/data/warehouse.usda")  # doctest: +SKIP
        >>> robots = Sdf.CreatePrimInLayer(layer, "/Robots")  # doctest: +SKIP
        >>> stage_text = layer.ExportToString()  # doctest: +SKIP
    """
    from pxr import Sdf

    scene = os.fspath(scene)
    scheme = urlsplit(scene).scheme
    # A one-letter scheme is a Windows drive letter, as in C:/scene.usda or C://scene.usda.
    native = "://" in scene and len(scheme) > 1 and scheme != "file"
    if native:
        target = scene
        metadata = _read_native_metadata(target)
    else:
        target = _local_path(scene).expanduser().resolve().as_posix()
        metadata = _read_layer_metadata(target)
    layer = Sdf.Layer.CreateAnonymous()
    for key, value in metadata.items():
        layer.pseudoRoot.SetInfo(key, value)
    layer.subLayerPaths = [target]
    return layer


def _local_path(scene: str) -> Path:
    """The local path of a scene given as a path or a ``file://`` URL.

    Args:
        scene: Path, or ``file://`` URL with percent-encoding and, on Windows, a drive letter.

    Returns:
        The path.
    """
    parts = urlsplit(scene)
    if parts.scheme != "file":
        return Path(scene)
    path = url2pathname(parts.path)
    # A Windows drive letter follows the URL's root slash, which url2pathname keeps outside Windows.
    if re.match(r"^[/\\][A-Za-z]:", path):
        path = path[1:]
    if parts.netloc and parts.netloc != "localhost":
        path = "//" + parts.netloc + path
    return Path(path)


def _read_layer_metadata(target: str) -> dict[str, Any]:
    """Read every root-layer field of a scene that OpenUSD opens, except its sublayers.

    Args:
        target: Absolute path of the scene.

    Returns:
        The fields that the scene's root layer authors, by name.

    Raises:
        RuntimeError: OpenUSD cannot open or parse the scene.
    """
    from pxr import Sdf, Tf

    try:
        source = Sdf.Layer.FindOrOpen(target)
    except Tf.ErrorException as error:
        raise RuntimeError(f"Unable to open the scene {target}: {error}") from error
    if source is None:
        raise RuntimeError(f"Unable to open the scene {target}")
    return {
        key: source.pseudoRoot.GetInfo(key) for key in source.pseudoRoot.ListInfoKeys() if key not in _SUBLAYER_FIELDS
    }


def _read_native_metadata(target: str) -> dict[str, Any]:
    """Read a scene's stage metadata through OVStage's native resolver, keeping the values USD does not fall back to.

    The scene is opened on a private stage that populates only the metadata, and that no context or simulation uses.
    Population holds USD's fallback for a field that the scene does not author, so a value equal to the fallback is
    left out, which composes the same; ``timeCodesPerSecond`` falls back to ``framesPerSecond``.

    Args:
        target: URL of the scene.

    Returns:
        The fields whose values differ from USD's fallback, by name.

    Raises:
        RuntimeError: OVStage cannot open the scene.
    """
    import ovstage
    from isaacsim.usd.ovstage import register_bundled_schemas
    from ovstage import population

    # OVStage takes the bundled schemas only before the first population of the process, which this may be.
    register_bundled_schemas()
    values: dict[str, Any] = {}
    try:
        with ovstage.Stage("isaacsim.context.usd.scene_metadata") as stage:
            population.open_usd_with_desc(
                stage,
                target,
                ordinal=1,
                time=population.DEFAULT_TIME,
                descs=population.Desc(stage_metadata_paths=tuple(_NATIVE_FALLBACKS)),
            )
            stage.advance_write_floor(1).wait()
            with ovstage.PathDictionary(stage) as names, names.create_path_list_from_strings(["/"]) as root:
                attributes = [names.intern_token("usd-metadata:" + field) for field in _NATIVE_FALLBACKS]
                with stage.query_from_path_list(root) as query:
                    latest = ovstage.OrdinalRange.latest(ovstage.ORDINAL_MAX)
                    with stage.read_attributes(query, attributes, latest) as read:
                        read.wait()
                        for group in read.groups():
                            with group:
                                for column in group.columns:
                                    field = names.token_to_string(column.attribute).removeprefix("usd-metadata:")
                                    value = column.array(0).reshape(-1)[0].item()
                                    if column.semantic == ovstage.AttributeSemantic.TOKEN_ID:
                                        value = names.token_to_string(ovstage.Token(value))
                                    values[field] = value
    except ovstage.OvstageError as error:
        raise RuntimeError(f"Unable to open the scene {target}: {error}") from error
    kept = {}
    for field, value in values.items():
        if field == "timeCodesPerSecond":
            # Population holds 24 for an unauthored timeCodesPerSecond, but USD reads one as framesPerSecond. An
            # authored 24 beside another framesPerSecond reads the same to OVStage, and is taken as unauthored.
            if value == 24.0:
                continue
        elif value == _NATIVE_FALLBACKS.get(field, value):
            continue
        kept[field] = value
    return kept
