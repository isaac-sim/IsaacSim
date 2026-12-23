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

"""Tests for make_scene_root_layer, a root layer over a scene that carries the scene's stage metadata."""

from __future__ import annotations

import functools
import http.server
import os
import subprocess
import sys
import textwrap
import threading
from collections.abc import Iterator
from pathlib import Path

import pytest
from isaacsim.context.usd import Backend, StatusCode, StatusError, make_scene_root_layer, make_usd_context
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

_FULL_METADATA = (
    '(defaultPrim = "Warehouse"; upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1; timeCodesPerSecond = 30; '
    "framesPerSecond = 25; startTimeCode = 10; endTimeCode = 100)"
)
_FULL_VALUES = {
    "defaultPrim": "Warehouse",
    "upAxis": "Z",
    "metersPerUnit": 1.0,
    "kilogramsPerUnit": 1.0,
    "timeCodesPerSecond": 30.0,
    "framesPerSecond": 25.0,
    "startTimeCode": 10.0,
    "endTimeCode": 100.0,
}


def _write_scene(directory: Path, name: str, metadata: str) -> Path:
    scene = directory / name
    scene.write_text("#usda 1.0\n" + metadata + '\ndef Xform "Warehouse" {}\n', encoding="utf-8")
    return scene


def _metadata(layer: Sdf.Layer) -> dict[str, object]:
    return {
        key: layer.pseudoRoot.GetInfo(key)
        for key in layer.pseudoRoot.ListInfoKeys()
        if key not in ("subLayers", "subLayerOffsets")
    }


def _composed(layer: Sdf.Layer) -> dict[str, object]:
    """Read the stage metadata that a stage composed on the layer reads, as USD takes it from the root layer only."""
    root = Sdf.Layer.CreateAnonymous()
    root.TransferContent(layer)
    del root.subLayerPaths[:]
    stage = Usd.Stage.Open(root)
    return {
        "upAxis": UsdGeom.GetStageUpAxis(stage),
        "metersPerUnit": UsdGeom.GetStageMetersPerUnit(stage),
        "kilogramsPerUnit": UsdPhysics.GetStageKilogramsPerUnit(stage),
        "defaultPrim": root.defaultPrim,
        "timeCodesPerSecond": stage.GetTimeCodesPerSecond(),
        "framesPerSecond": stage.GetFramesPerSecond(),
        "startTimeCode": stage.GetStartTimeCode(),
        "endTimeCode": stage.GetEndTimeCode(),
    }


def _create(layer: Sdf.Layer) -> None:
    """Create an OVStage context from the layer, with a prim of its own, as a simulation stage is created."""
    Sdf.CreatePrimInLayer(layer, "/Robots").specifier = Sdf.SpecifierDef
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(layer.ExportToString())
    try:
        assert context.stage_id != -1
    finally:
        context.close()


@pytest.fixture(scope="module")
def served(tmp_path_factory: pytest.TempPathFactory) -> Iterator[tuple[Path, str]]:
    """Serve a directory over HTTP on the loopback interface, for OVStage's native resolver.

    One server serves every test of the module. OVStage's resolver keeps the port of the first loopback server that a
    process reads from and sends later requests to it, so a second server would get none, and once the first server
    stops, a read waits about 25 s and fails. Its persistent cache (``~/.cache/ov/client/http``) also leaves out the
    port, and serves a file of a cached path whose size and modification time match without a GET, so each test
    writes a file of its own name. The resolver honours ``http_proxy`` for the loopback interface too, so the
    loopback names join ``no_proxy`` while the server runs, also for the processes that the tests start.

    Args:
        tmp_path_factory: Makes the directory.

    Yields:
        The served directory, and its base URL.
    """
    directory = tmp_path_factory.mktemp("served")
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=str(directory))
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with pytest.MonkeyPatch.context() as environment:
            for name in ("no_proxy", "NO_PROXY"):
                environment.setenv(name, ",".join(filter(None, (os.environ.get(name), "127.0.0.1,localhost"))))
            yield directory, f"http://127.0.0.1:{server.server_address[1]}"
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


def test_a_local_scene_gives_its_root_layer_metadata(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify every root-layer field of a local scene is carried, and a relative path becomes absolute.

    Args:
        tmp_path: Directory of the scene.
        monkeypatch: Changes the working directory.
    """
    scene = _write_scene(tmp_path, "scene.usda", _FULL_METADATA)
    monkeypatch.chdir(tmp_path)
    layer = make_scene_root_layer("scene.usda")
    assert list(layer.subLayerPaths) == [scene.resolve().as_posix()]
    assert _metadata(layer) == _FULL_VALUES
    stage = Usd.Stage.Open(layer)
    assert UsdGeom.GetStageUpAxis(stage) == "Z"
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1.0
    assert stage.GetDefaultPrim().GetPath() == "/Warehouse"
    assert (stage.GetTimeCodesPerSecond(), stage.GetStartTimeCode(), stage.GetEndTimeCode()) == (30.0, 10.0, 100.0)
    _create(layer)


def test_a_local_scene_without_metadata_gives_a_stage_the_convention_refuses(tmp_path: Path) -> None:
    """Verify unauthored metadata stays unauthored, so the composed stage reads as USD's fallbacks and is refused.

    Args:
        tmp_path: Directory of the scene.
    """
    layer = make_scene_root_layer(str(_write_scene(tmp_path, "bare.usda", "")))
    assert _metadata(layer) == {}
    with pytest.raises(StatusError) as raised:
        _create(layer)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    assert 'is not a simulation stage: it has upAxis = "Y", metersPerUnit = 0.01' in str(raised.value)


def test_a_non_compliant_local_scene_gives_a_stage_the_convention_refuses(tmp_path: Path) -> None:
    """Verify a Y-up, centimeter scene keeps its metadata, and the composed stage is refused with the convention's message.

    Args:
        tmp_path: Directory of the scene.
    """
    scene = _write_scene(tmp_path, "y-up.usda", '(upAxis = "Y"; metersPerUnit = 0.01; kilogramsPerUnit = 0.001)')
    layer = make_scene_root_layer(str(scene))
    assert _metadata(layer) == {"upAxis": "Y", "metersPerUnit": 0.01, "kilogramsPerUnit": 0.001}
    with pytest.raises(StatusError) as raised:
        _create(layer)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    assert 'it has upAxis = "Y", metersPerUnit = 0.01, kilogramsPerUnit = 0.001' in str(raised.value)


def test_a_missing_local_scene_is_reported(tmp_path: Path) -> None:
    """Verify a scene that OpenUSD cannot open or parse raises RuntimeError, with the parse detail.

    Args:
        tmp_path: Directory of the scenes.
    """
    with pytest.raises(RuntimeError, match="Unable to open the scene"):
        make_scene_root_layer(str(tmp_path / "missing.usda"))
    malformed = tmp_path / "malformed.usda"
    malformed.write_text('#usda 1.0\ndef Xform "World" {\n', encoding="utf-8")
    with pytest.raises(RuntimeError, match=r"(?s)Unable to open the scene .*malformed\.usda: .*Expected \}"):
        make_scene_root_layer(malformed)


def test_a_file_url_and_a_path_like_scene_are_local_paths(tmp_path: Path) -> None:
    """Verify a file:// URL, with percent-encoding, and an os.PathLike are read as the local path they name.

    Args:
        tmp_path: Directory of the scene.
    """
    scene = _write_scene(tmp_path, "scene with spaces.usda", _FULL_METADATA)
    for source in (scene.as_uri(), scene):
        layer = make_scene_root_layer(source)
        assert list(layer.subLayerPaths) == [scene.resolve().as_posix()]
        assert _metadata(layer) == _FULL_VALUES


@pytest.mark.skipif(sys.platform == "win32", reason="On Windows, a drive letter names a drive of the machine")
def test_a_drive_letter_is_a_path_not_a_url_scheme(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify a scene whose one-letter scheme is a Windows drive letter is read as a local path, not as a URL.

    Outside Windows, the drive is the directory ``C:`` of the working directory.

    Args:
        tmp_path: Working directory, with the drive directory.
        monkeypatch: Changes the working directory.
    """
    drive = tmp_path / "C:"
    drive.mkdir()
    scene = _write_scene(drive, "scene.usda", _FULL_METADATA)
    monkeypatch.chdir(tmp_path)
    for source in ("C:/scene.usda", "C://scene.usda"):
        layer = make_scene_root_layer(source)
        assert list(layer.subLayerPaths) == [scene.resolve().as_posix()]
        assert _metadata(layer) == _FULL_VALUES


@pytest.mark.parametrize(
    ("name", "metadata"),
    [
        ("full", _FULL_METADATA),
        ("frames-only", '(upAxis = "Z"; metersPerUnit = 1; framesPerSecond = 60)'),
        ("time-codes-only", '(upAxis = "Z"; metersPerUnit = 1; timeCodesPerSecond = 30)'),
        ("no-timing", '(upAxis = "Z"; metersPerUnit = 1)'),
        ("bare", ""),
        ("y-up", '(upAxis = "Y"; metersPerUnit = 0.01; kilogramsPerUnit = 0.001)'),
    ],
)
def test_a_url_scene_composes_as_the_same_scene_on_disk(served: tuple[Path, str], name: str, metadata: str) -> None:
    """Verify a URL scene's root layer composes the same axis, units, default prim and timing as the same file's.

    A scene that authors only ``framesPerSecond`` reads it as ``timeCodesPerSecond`` too, in both.

    Args:
        served: Directory that the server serves, and its base URL.
        name: Case name, also the scene's file name.
        metadata: The scene's metadata block.
    """
    directory, server = served
    scene = _write_scene(directory, name + ".usda", metadata)
    remote = make_scene_root_layer(server + "/" + scene.name)
    assert list(remote.subLayerPaths) == [server + "/" + scene.name]
    assert _composed(remote) == _composed(make_scene_root_layer(scene))
    if name == "frames-only":
        assert _composed(remote)["timeCodesPerSecond"] == 60.0


def test_a_url_scene_is_read_without_the_convention_check(served: tuple[Path, str]) -> None:
    """Verify a non-compliant or metadata-less URL scene is read, and the composed stage gets the convention's refusal.

    Args:
        served: Directory that the server serves, and its base URL.
    """
    directory, server = served
    _write_scene(directory, "refused-y-up.usda", '(upAxis = "Y"; metersPerUnit = 0.01; kilogramsPerUnit = 0.001)')
    _write_scene(directory, "refused-bare.usda", "")
    for name, expected in (
        ("refused-y-up.usda", 'it has upAxis = "Y", metersPerUnit = 0.01, kilogramsPerUnit = 0.001'),
        ("refused-bare.usda", 'it has upAxis = "Y", metersPerUnit = 0.01, kilogramsPerUnit = 1'),
    ):
        layer = make_scene_root_layer(server + "/" + name)
        with pytest.raises(StatusError) as raised:
            _create(layer)
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
        assert expected in str(raised.value)
    compliant = _write_scene(directory, "compliant.usda", _FULL_METADATA)
    _create(make_scene_root_layer(server + "/" + compliant.name))


def test_a_missing_url_scene_is_reported(served: tuple[Path, str]) -> None:
    """Verify a URL that OVStage cannot open raises RuntimeError.

    Args:
        served: Directory that the server serves, and its base URL.
    """
    _, server = served
    with pytest.raises(RuntimeError, match="Unable to open the scene"):
        make_scene_root_layer(server + "/missing.usda")


def test_a_url_scene_read_first_leaves_the_bundled_schemas_to_ovstage_contexts(served: tuple[Path, str]) -> None:
    """Verify, in a new process, that reading a URL scene first still lets an OVStage context use a bundled schema.

    OVStage takes USD schemas only before the first population of a process, and the read populates a native stage.

    Args:
        served: Directory that the server serves, and its base URL.
    """
    directory, server = served
    scene = _write_scene(directory, "first.usda", _FULL_METADATA)
    script = textwrap.dedent("""
        import sys
        from isaacsim.context.usd import Backend, make_scene_root_layer, make_usd_context

        make_scene_root_layer(sys.argv[1])
        context = make_usd_context(Backend.OVSTAGE)
        context.create_from_string(
            '#usda 1.0\\n(upAxis = "Z"; metersPerUnit = 1)\\n'
            'def Xform "Robot" (prepend apiSchemas = ["IsaacRobotAPI"]) {}\\n'
        )
        assert context.has_api("/Robot", "IsaacRobotAPI") == [True], context.has_api("/Robot", "IsaacRobotAPI")
        context.close()
        print("bundled schemas registered")
        """)
    result = subprocess.run(
        [sys.executable, "-c", script, server + "/" + scene.name], capture_output=True, text=True, timeout=300
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "bundled schemas registered" in result.stdout
