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

"""Check a short benchmark through its installed command-line entry point."""

from __future__ import annotations

import argparse
import contextlib
import functools
import http.server
import json
import os
import subprocess
import sys
import tempfile
import threading
from collections.abc import Iterator
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import main as o3dyn
import numpy as np
import warp as wp
from pxr import Sdf, Usd, UsdGeom


def check_asset_configuration(served: tuple[Path, str]) -> None:
    """Check shared defaults and explicit asset overrides without loading assets or running physics.

    Args:
        served: Directory that a loopback HTTP server serves, and its base URL.

    Raises:
        AssertionError: Asset selection or its recorded configuration is incorrect, or a blank explicit root is accepted.
    """
    default_root = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3"
    for environment in ({}, {"ISAACSIM_ASSET_ROOT": ""}, {"ISAACSIM_ASSET_ROOT": "  "}):
        with (
            patch.dict(os.environ, environment, clear=True),
            patch.object(sys, "argv", ["main.py"]),
            patch.object(o3dyn.benchmark, "run", return_value={"status": {"valid": True}}) as run,
        ):
            o3dyn.main()
            assert run.call_args.kwargs["parameters"]["asset_root"] == default_root
            assert o3dyn.Workload().asset_root == default_root
            assert o3dyn.Workload().scene == default_root + "/" + o3dyn.WAREHOUSE_ASSET
    expected_root = "/o3dyn-test-assets"
    with (
        patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": f"  {expected_root}/  "}),
        patch.object(sys, "argv", ["main.py"]),
        patch.object(o3dyn.benchmark, "run", return_value={"status": {"valid": True}}) as run,
    ):
        o3dyn.main()
        parameters = run.call_args.kwargs["parameters"]
        if parameters["asset_root"] != expected_root:
            raise AssertionError("Expected the normalized environment override in the recorded configuration")
        if o3dyn.Workload(**parameters).asset_root != expected_root:
            raise AssertionError("Expected the workload to use the recorded asset root")
        if o3dyn.Workload().asset_root != expected_root:
            raise AssertionError("Expected direct workload construction to honor the environment")
    for invalid_root in ("", "  "):
        try:
            o3dyn.Workload(asset_root=invalid_root)
        except ValueError:
            continue
        raise AssertionError("Expected an explicit blank asset root to be rejected")
    with (
        patch.object(sys, "argv", ["main.py", "--asset-root", "/explicit-assets"]),
        patch.object(o3dyn.benchmark, "run", return_value={"status": {"valid": True}}) as run,
    ):
        o3dyn.main()
        parameters = run.call_args.kwargs["parameters"]
        if parameters["asset_root"] != "/explicit-assets":
            raise AssertionError("Expected the command-line asset root to override the environment")
        if (parameters["physics_device"], parameters["time_step"], parameters["warmup_frames"]) != (
            "cpu",
            0.005,
            100,
        ):
            raise AssertionError("Expected the normal device, timestep, and warmup defaults")

    for device in ("cpu", "gpu"):
        for timestep in (None, 1.0 / 60.0):
            arguments = ["main.py", "--physics-device", device]
            if timestep is not None:
                arguments.extend(["--time-step", str(timestep)])
            with (
                patch.object(sys, "argv", arguments),
                patch.object(o3dyn.benchmark, "run", return_value={"status": {"valid": True}}) as run,
            ):
                o3dyn.main()
                parameters = run.call_args.kwargs["parameters"]
                expected_timestep = 0.005 if timestep is None else timestep
                assert parameters["physics_device"] == device
                assert parameters["time_step"] == expected_timestep
                assert o3dyn.Workload(**parameters).time_step == expected_timestep
                assert o3dyn.Workload(physics_device=device).time_step == 0.005

    directory, url = served
    (directory / "relative-scene.usda").write_text(
        '#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1)\ndef Xform "World" {}\n'
    )
    for scene in ("relative-scene.usda", url + "/relative-scene.usda"):
        with (
            contextlib.chdir(directory),
            patch.object(sys, "argv", ["main.py", "--asset-root", "/robot-assets", "--scene", scene]),
            patch.object(o3dyn.benchmark, "run", return_value={"status": {"valid": True}}) as run,
        ):
            o3dyn.main()
            parameters = run.call_args.kwargs["parameters"]
            workload = o3dyn.Workload(**parameters)
            assert parameters["scene"] == workload.scene == scene
            layer = Sdf.Layer.CreateAnonymous()
            assert layer.ImportFromString(o3dyn._author_stage(1, workload.asset_root, "cpu", scene=workload.scene))
            assert list(layer.subLayerPaths) == [scene if "://" in scene else Path(scene).resolve().as_posix()]
            robot = layer.GetPrimAtPath("/Robots/Robot_0")
            assert robot.referenceList.prependedItems[0].assetPath == "/robot-assets/" + o3dyn.ROBOT_ASSET


def check_scene_metadata() -> None:
    """Preserve environment units, axis, timeline settings, and fallbacks through composition."""
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        robot = root / o3dyn.ROBOT_ASSET
        robot.parent.mkdir(parents=True)
        robot.write_text('#usda 1.0\n(defaultPrim = "Robot")\ndef Xform "Robot" {}\n')
        for index, metadata in enumerate(
            (
                '(defaultPrim = "Warehouse"; metersPerUnit = 1; upAxis = "Z"; '
                "kilogramsPerUnit = 2; timeCodesPerSecond = 30; framesPerSecond = 25; "
                "startTimeCode = 10; endTimeCode = 100)",
                '(defaultPrim = "Warehouse"; metersPerUnit = 0.01; upAxis = "Y")',
                "",
            )
        ):
            scene = root / f"scene-{index}.usda"
            scene.write_text("#usda 1.0\n" + metadata + '\ndef Xform "Warehouse" {}\n')
            source = Usd.Stage.Open(str(scene))
            layer = Sdf.Layer.CreateAnonymous()
            assert layer.ImportFromString(o3dyn._author_stage(1, str(root), "cpu", scene=str(scene)))
            stage = Usd.Stage.Open(layer)
            assert UsdGeom.GetStageMetersPerUnit(stage) == UsdGeom.GetStageMetersPerUnit(source)
            assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.GetStageUpAxis(source)
            for key in (
                "defaultPrim",
                "kilogramsPerUnit",
                "timeCodesPerSecond",
                "framesPerSecond",
                "startTimeCode",
                "endTimeCode",
            ):
                assert stage.GetMetadata(key) == source.GetMetadata(key), key
            assert list(layer.subLayerPaths) == [scene.as_posix()]
            for path in ("/Warehouse", "/Robots/Robot_0", "/PhysicsScene"):
                assert stage.GetPrimAtPath(path), path


def check_remote_scene_metadata(served: tuple[Path, str]) -> None:
    """Compose a scene that only OVStage's native resolver opens, served over HTTP on the loopback interface.

    Args:
        served: Directory that a loopback HTTP server serves, and its base URL.

    Raises:
        AssertionError: The composed root lacks the scene's metadata, or a scene that cannot be opened is not reported.
    """
    directory, url = served
    (directory / "warehouse.usda").write_text(
        '#usda 1.0\n(defaultPrim = "Warehouse"; metersPerUnit = 1; upAxis = "Z"; timeCodesPerSecond = 30)\n'
        'def Xform "Warehouse" {}\n'
    )
    scene = url + "/warehouse.usda"
    layer = Sdf.Layer.CreateAnonymous()
    assert layer.ImportFromString(o3dyn._author_stage(1, "/robot-assets", "cpu", scene=scene))
    assert layer.defaultPrim == "Warehouse"
    assert layer.pseudoRoot.GetInfo("metersPerUnit") == 1
    assert layer.pseudoRoot.GetInfo("upAxis") == "Z"
    assert layer.pseudoRoot.GetInfo("timeCodesPerSecond") == 30
    assert list(layer.subLayerPaths) == [scene]
    try:
        o3dyn._author_stage(1, "/robot-assets", "cpu", scene=url + "/missing.usda")
    except RuntimeError as error:
        assert "Unable to open the scene" in str(error), error
    else:
        raise AssertionError("A scene that cannot be opened must be reported")


@contextlib.contextmanager
def _served(directory: Path) -> Iterator[str]:
    """Serve a directory over HTTP on the loopback interface, as a URL that only OVStage's native resolver opens.

    A process reads from one such server: OVStage's resolver keeps the port of the first loopback server that it reads
    from. The resolver honours ``http_proxy`` for the loopback interface too, so the loopback names join ``no_proxy``
    while the server runs.

    Args:
        directory: Directory to serve.

    Yields:
        The directory's base URL.
    """
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=str(directory))
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    bypass = {name: os.environ.get(name) for name in ("no_proxy", "NO_PROXY")}
    try:
        for name, value in bypass.items():
            os.environ[name] = ",".join(filter(None, (value, "127.0.0.1,localhost")))
        yield f"http://127.0.0.1:{server.server_address[1]}"
    finally:
        server.shutdown()
        server.server_close()
        thread.join()
        for name, value in bypass.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value


def check_command_boundary() -> None:
    """Keep drive commands outside warmup and queue them exactly once before measurement.

    Raises:
        AssertionError: Drive commands start during warmup, are missing at measurement, or are repeated.
    """
    for warmup_frames in (0, 2):
        workload = o3dyn.Workload(asset_root="/test-assets", warmup_frames=warmup_frames)
        workload.robots = Mock()
        workload.wheel_indices = np.arange(4)
        workload.velocity_targets = wp.array([[5.0, -5.0, 5.0, -5.0]], device="cpu")
        workload.commands_started = False
        workload.robots.get_dof_positions.return_value = wp.array([[0.0] * 4], device="cpu")
        for step in range(warmup_frames):
            workload.completed_steps = step
            workload.prepare_sample()
            if workload.robots.set_dof_velocity_targets.called:
                raise AssertionError("Drive commands started during warmup")
        workload.completed_steps = warmup_frames
        workload.prepare_sample()
        workload.robots.set_dof_velocity_targets.assert_called_once()
        if not workload.commands_started:
            raise AssertionError("Drive commands did not start at the measurement boundary")
        workload.completed_steps += 1
        workload.prepare_sample()
        workload.robots.set_dof_velocity_targets.assert_called_once()


def check_missing_references() -> None:
    """Reject unresolved robot references before physics initialization.

    Raises:
        AssertionError: Setup accepts empty robot references.
    """
    context = Mock()
    context.read.return_value = [[]]
    with (
        patch.object(o3dyn, "make_usd_context", return_value=context),
        patch.object(o3dyn, "_author_stage", return_value=""),
        patch.object(o3dyn, "PhysicsManager") as manager,
    ):
        workload = o3dyn.Workload(asset_root="/unavailable-assets")
        try:
            try:
                workload.setup()
            except RuntimeError as error:
                assert "O3dyn robot references did not load" in str(error), str(error)
                manager.get_instance.assert_not_called()
            else:
                raise AssertionError("Setup accepted unresolved robot references")
        finally:
            workload.teardown()


def check_drivers() -> None:
    """Check recorded modes, publication defaults, and manager steps with publication disabled.

    Raises:
        AssertionError: A mode is recorded incorrectly or publication does not follow the selected option.
    """
    for driver in ("manager", "participant", "ovphysx"):
        with (
            patch.object(sys, "argv", ["main.py", "--driver", driver, "--asset-root", "/test-assets"]),
            patch.object(o3dyn.benchmark, "run", return_value={"status": {"valid": True}}) as run,
        ):
            o3dyn.main()
            parameters = run.call_args.kwargs["parameters"]
            assert parameters["driver"] == driver
            assert parameters["publish_transforms"] == (driver != "ovphysx")
    for publish in (False, True):
        workload = o3dyn.Workload(asset_root="/test-assets", publish_transforms=publish)
        workload.manager = Mock()
        workload.manager.step.return_value = 1
        workload.run()
        workload.manager.step.assert_called_once()
        assert workload.manager.publish_transforms_to_stage.call_count == int(publish)
        assert workload.completed_steps == 1
    with (
        patch.object(sys, "argv", ["main.py", "--driver", "ovphysx", "--publish-transforms"]),
        patch.object(o3dyn.benchmark, "run") as run,
    ):
        try:
            o3dyn.main()
        except SystemExit as error:
            assert error.code == 2
        else:
            raise AssertionError("Direct native publication must be rejected")
        run.assert_not_called()


def check_native_selection() -> None:
    """Keep foreign articulations untouched and reject missing or duplicate robot roots before writing.

    Raises:
        AssertionError: An unrelated articulation is selected or an invalid robot root set is accepted.
    """
    from native import NativePhysics
    from ovphysx.types import SimObjectType

    physics = NativePhysics.__new__(NativePhysics)
    physics.stage = object()
    physics.physx = Mock()
    physics._robot_paths = ("/Robots/Robot_0",)
    physics._dictionary = Mock()
    physics._dictionary.get_path_strings.return_value = [
        "/World/Forklift",
        "/Robots/Robot_10/root",
        "/Robots/Robot_0/root",
    ]
    tensor = Mock()
    tensor.numpy.return_value = np.array([[1, 2, 3], [4, 5, 6], [0, 0, 0]], dtype=np.float32)
    group = SimpleNamespace(tensors=[tensor], prim_list=object())
    physics.physx.read_sync.return_value = contextlib.nullcontext(SimpleNamespace(groups=[group]))
    selected = physics._read(SimObjectType.ARTICULATION, "rootPosition")
    assert list(selected) == ["/Robots/Robot_0/root"]
    tensor.device = SimpleNamespace(is_cuda=False)
    tensor.shape = (1, 3)
    physics._dictionary.intern_path.return_value = 123
    physics._dictionary.get_path_strings.return_value = list(selected)
    session = Mock(groups=[group])
    physics.physx.write_sync.return_value = contextlib.nullcontext(session)
    physics._write(SimObjectType.ARTICULATION, "rootPosition", selected)
    physics.physx.write_sync.assert_called_once_with(SimObjectType.ARTICULATION, ["rootPosition"], prim_paths=[123])
    session.commit_sync.assert_called_once_with(group)
    np.testing.assert_array_equal(tensor.assign.call_args.args[0], [[0, 0, 0]])
    for roots in ({}, {"/Robots/Robot_0/a": np.zeros(3), "/Robots/Robot_0/b": np.zeros(3)}):
        with patch.object(physics, "_read", return_value=roots), patch.object(physics, "_write") as write:
            try:
                physics.initialize(np.zeros((1, 3)), [], [])
            except RuntimeError as error:
                assert "Expected one loaded articulation for /Robots/Robot_0" in str(error), str(error)
            else:
                raise AssertionError("Missing or duplicate robot roots were accepted")
            write.assert_not_called()


def main() -> None:
    """Verify validation, retained sample count, and default simulation timestep.

    Raises:
        AssertionError: The benchmark result is invalid or does not report the expected time step, sample count, or
            simulated time per frame.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--driver", choices=("manager", "participant", "ovphysx"), default="manager")
    args = parser.parse_args()
    # One server serves both checks: a second server, started after the first had stopped, would get no request, and
    # its read would fail after about 25 s (see _served).
    with tempfile.TemporaryDirectory() as directory, _served(Path(directory)) as url:
        check_asset_configuration((Path(directory), url))
        check_remote_scene_metadata((Path(directory), url))
    check_scene_metadata()
    check_drivers()
    check_command_boundary()
    check_missing_references()
    if args.driver == "ovphysx":
        check_native_selection()
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "result.json"
        subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("main.py")),
                "--driver",
                args.driver,
                "--num-robots",
                "2",
                "--physics-device",
                "cpu",
                "--time-step",
                str(1.0 / 60.0),
                "--max-in-line",
                "1",
                "--output",
                str(output),
                "--warmup-frames",
                "2",
                "--measured-frames",
                "20",
            ],
            check=True,
        )
        result = json.loads(output.read_text())
        if not result["status"]["valid"]:
            raise AssertionError(result["status"])
        parameters = result["benchmark"]["parameters"]
        assert parameters["driver"] == args.driver
        assert parameters["publish_transforms"] == (args.driver != "ovphysx")
        if parameters["num_robots"] != 2 or parameters["max_in_line"] != 1:
            raise AssertionError("Expected two independently placed robots")
        if parameters["physics_device"] != "cpu":
            raise AssertionError("Expected CPU physics")
        if parameters["time_step"] != 1.0 / 60.0:
            raise AssertionError("Expected a 1/60 s physics timestep")
        if len(result["metrics"]["duration_ms"]["samples"]) != 20:
            raise AssertionError("Unexpected measured sample count")
        if [sample["value"] for sample in result["metrics"]["simulated_time_s"]["samples"]] != [1.0 / 60.0] * 20:
            raise AssertionError("Unexpected simulated time per frame")
    print("Benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
