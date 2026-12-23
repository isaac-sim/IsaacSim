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

"""Check a short run of the camera benchmark through its own command line."""

from __future__ import annotations

import argparse
import contextlib
import functools
import http.server
import io
import json
import os
import runpy
import subprocess
import sys
import tempfile
import threading
from collections.abc import Iterator, Mapping, Sequence
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import patch

import numpy as np

sys.dont_write_bytecode = True


_SENSOR_COUNT = 2


_WARMUP_FRAMES = 1


_RESOLUTION = (640, 480)


_DELTA_TIME = 0.02


def check_benchmark(
    main: Path,
    stage_contains: Sequence[str],
    *,
    frames: int = 8,
    arguments: Sequence[str] = (),
    driver: str = "direct",
    warmup_frames: int = _WARMUP_FRAMES,
    output_count: int = 1,
) -> None:
    """Compose and run the benchmark, then validate its result."""
    arguments = (*arguments, "--driver", driver)
    with tempfile.TemporaryDirectory() as directory:
        scene = Path(directory) / "cube.usda"
        _write_scene(scene)
        arguments = (*arguments, "--scene", str(scene))
        composed = subprocess.run(
            [sys.executable, str(main), "--print-stage", "--num-cameras", str(_SENSOR_COUNT), *arguments],
            capture_output=True,
            text=True,
            check=False,
        )
        assert composed.returncode == 0, f"Composing the stage exited with {composed.returncode}\n{composed.stderr}"
        for fragment in stage_contains:
            assert fragment in composed.stdout, f"Composed stage does not contain: {fragment}"

        output = Path(directory) / "result.json"
        subprocess.run(
            [
                sys.executable,
                str(main),
                "--num-sensors",
                str(_SENSOR_COUNT),
                "--num-frames",
                str(frames),
                "--warmup-frames",
                str(warmup_frames),
                "--resolution",
                str(_RESOLUTION[0]),
                str(_RESOLUTION[1]),
                "--readback",
                "cpu",
                "--time-step",
                str(_DELTA_TIME),
                "--output",
                str(output),
                *arguments,
            ],
            check=True,
        )
        document = json.loads(output.read_text())
        audit = json.loads((output.parent / "camera_workload.json").read_text())
        step_physics = "--step-physics" in arguments
        assert document["benchmark"]["parameters"]["step_physics"] == step_physics
        assert audit["step_physics"] == step_physics
        assert audit["warmup_updates"] == warmup_frames
        assert audit["paused_readiness_requests"] == 0
        assert audit["initial_physics_steps"] == (2 if step_physics else 0)
        assert audit["physics_device"] == ("cpu" if step_physics else None)
        assert audit["measurement_start"]["physics_steps"] == (2 + warmup_frames if step_physics else 0)
        assert audit["total_physics_steps"] == (2 + warmup_frames + frames if step_physics else 0)
        np.testing.assert_allclose(
            audit["total_physics_time_s"],
            (2 + warmup_frames + frames) * _DELTA_TIME if step_physics else 0,
            rtol=1e-5,
        )
        assert audit["measured_camera_frames"] == _SENSOR_COUNT * frames
        assert audit["retained_start_intervals"] == frames - 1

    _check_document(document, frames, driver=driver, output_count=output_count)


def _check_document(document: Mapping[str, Any], frames: int, *, driver: str = "direct", output_count: int = 1) -> None:
    """Check that the result document reports a valid run of the requested configuration."""
    assert document["status"]["valid"], document["status"]["errors"]

    parameters = document["benchmark"]["parameters"]
    if driver in ("direct", "ovsensors"):
        # Record the selected stepping path even when using the default direct renderer.
        assert parameters["driver"] == driver and "renderer" not in parameters, parameters
    assert parameters["readback"] == "cpu", parameters
    assert parameters["sensor_count"] == _SENSOR_COUNT, parameters
    assert (parameters["width"], parameters["height"]) == _RESOLUTION, parameters
    assert parameters["delta_time_s"] == _DELTA_TIME, parameters
    assert parameters["cache_policy"] == "shared", parameters
    assert document["environment"]["cache_policy"] == "shared", document["environment"]

    metrics = document["metrics"]
    assert len(metrics["duration_ms"]["samples"]) == frames, "Measured frames do not match what was requested"
    assert len(metrics["update_start_interval_ms"]["samples"]) == frames - 1
    assert [sample["value"] for sample in metrics["mapped_pixels"]["samples"]] == [
        _SENSOR_COUNT * _RESOLUTION[0] * _RESOLUTION[1] * output_count
    ] * frames
    simulated = [sample["value"] for sample in metrics["simulated_time_s"]["samples"]]
    assert simulated == [_DELTA_TIME] * frames, "Recorded simulated time does not follow the delta-time parameter"


def _write_scene(path: Path) -> None:
    """Write a small falling-cube fixture in front of the warehouse camera.

    Args:
        path: Fixture USD path.
    """
    from pxr import Usd, UsdGeom, UsdLux, UsdPhysics

    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    cube = UsdGeom.Cube.Define(stage, "/Cube")
    cube.GetSizeAttr().Set(0.5)
    cube.AddTranslateOp().Set((-8, 10, 2))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)
    UsdLux.DomeLight.Define(stage, "/Light").CreateIntensityAttr(3000)
    stage.GetRootLayer().Save()


def check_participant_arguments(module: Mapping[str, Any], identifier: str) -> None:
    """Check the command-line rules of the sensor participant driver without running it.

    Args:
        module: Imported benchmark functions.
        identifier: Benchmark identifier passed to ``parse_arguments``.

    Raises:
        AssertionError: Parsing accepts an option the participant cannot honor, or resolves another default.
    """
    parse = functools.partial(module["parse_arguments"], identifier, "test", extend=module["_extend"])
    participant = ["--print-stage", "--driver", "sensor-participant"]
    parsed = parse(argv=participant)
    assert (parsed.driver, parsed.renderer, parsed.readback) == ("sensor-participant", "full.rtx", "cpu"), parsed
    parsed = parse(argv=["--print-stage"])
    assert (parsed.driver, parsed.renderer, parsed.readback) == ("direct", "full.rtx", "cuda"), parsed
    for argv in (
        [*participant, "--readback", "cuda"],
        [*participant, "--gpus", "0"],
        [*participant, "--renderer-profiling"],
        # One update every 0.0123456789 seconds has no exact rational rate.
        [*participant, "--time-step", "0.0123456789"],
        ["--print-stage", "--renderer", "lite.gl"],
    ):
        with contextlib.redirect_stderr(io.StringIO()):
            try:
                parse(argv=argv)
            except SystemExit as error:
                assert error.code == 2, (argv, error.code)
            else:
                raise AssertionError(f"Parsing accepted {argv}")


def check_participant(main: Path, renderer: str, *, frames: int = 8) -> None:
    """Run the cameras through the sensor participant after physics, then validate the result and audit.

    Args:
        main: Benchmark entry point.
        renderer: Renderer library of the participant's provider.
        frames: Measured updates.

    Raises:
        AssertionError: The composed stage does not assign the provider, or the run is invalid or misreported.
    """
    arguments = ["--driver", "sensor-participant", "--renderer", renderer, "--step-physics", "--workload", "warehouse"]
    # Every renderer produces both outputs.
    arguments += ["--render-vars", "LdrColor", "DistanceToImagePlaneSD", "--num-sensors", str(_SENSOR_COUNT)]
    with tempfile.TemporaryDirectory() as directory:
        scene = Path(directory) / "cube.usda"
        _write_scene(scene)
        arguments += ["--scene", str(scene)]
        composed = subprocess.run(
            [sys.executable, str(main), "--print-stage", *arguments], capture_output=True, text=True, check=False
        )
        assert composed.returncode == 0, f"Composing the stage exited with {composed.returncode}\n{composed.stderr}"
        assert f'token isaac:sensor:provider = "{renderer}"' in composed.stdout, "The products name no provider"
        output = Path(directory) / "result.json"
        subprocess.run(
            [
                sys.executable,
                str(main),
                *arguments,
                "--num-frames",
                str(frames),
                "--resolution",
                str(_RESOLUTION[0]),
                str(_RESOLUTION[1]),
                "--time-step",
                str(_DELTA_TIME),
                "--output",
                str(output),
            ],
            check=True,
        )
        document = json.loads(output.read_text())
        audit = json.loads((Path(directory) / "camera_workload.json").read_text())
    _check_document(document, frames, driver="sensor-participant", output_count=2)
    parameters = document["benchmark"]["parameters"]
    assert parameters["step_physics"], parameters
    assert audit["step_physics"], audit
    assert (parameters["driver"], parameters["renderer"]) == ("sensor-participant", renderer), parameters
    expected = ("sensor-participant", renderer, True)
    assert (audit["driver"], audit["renderer"], audit["frames_every_update"]) == expected, audit
    assert audit["measured_sensor_frames"] == _SENSOR_COUNT * frames, audit
    assert audit["retained_start_intervals"] == frames - 1, audit


def _check_participant_motion(module: Mapping[str, Any], folder: Path, renderer: str) -> None:
    """Verify that the physics participant moves the cube that the sensor participant renders.

    Args:
        module: Imported benchmark functions.
        folder: Temporary directory owned and cleaned up by the parent process.
        renderer: Renderer library of the participant's provider.

    Raises:
        AssertionError: The camera image does not change while the cube falls.
    """
    scene = folder / "cube.usda"
    args = module["parse_arguments"](
        "test.camera.motion",
        "test",
        extend=module["_extend"],
        argv=[
            "--driver",
            "sensor-participant",
            "--renderer",
            renderer,
            "--step-physics",
            "--scene",
            str(scene),
            "--num-frames",
            "30",
            "--resolution",
            "128",
            "128",
            "--output",
            str(folder / "result.json"),
        ],
    )
    text, products = module["_author"](
        1, (128, 128), ["LdrColor"], 24, warehouse=True, frame_rate=args.update_rate, provider=renderer
    )
    # Match the benchmark entry point: author with registered USD schemas before other USD and sensor imports.
    _write_scene(scene)
    from isaacsim.sensors.outputs import read_output_frames

    outputs = [(f"{products[0]}/LdrColor", "LdrColor", None)]
    workload = module["_define_participant_benchmark"](
        args,
        outputs=outputs,
        read_outputs=module["_read_outputs"],
        payload_counter="non_zero_samples",
        stage_text=module["compose_stage"](text, scene=str(scene)),
    )()

    def capture() -> np.ndarray:
        """Copy the camera's current image outside the measured workload.

        Returns:
            CPU image copy.
        """
        frame = read_output_frames(workload._context, [outputs[0][0]]).frames[0]
        assert frame.valid, frame.status
        return frame.field().numpy().copy()

    try:
        workload.setup()
        # The warmup update renders the first frame.
        workload.run()
        initial = capture()
        for _ in range(args.frame_count):
            workload.run()
        final = capture()
        # The physics participant publishes the cube's local transform; the fixture starts it at a height of 2.
        # The stage layout holds the matrix as one row of 16 values.
        height = workload._context.read("/Cube", "omni:xform").numpy().reshape(4, 4)[3, 2]
        assert 0.2 < height < 1.0, f"Physics did not publish the falling cube pose: {height}"
        assert np.any(initial[..., :3])
        # The bright fixture saturates most pixels, so count the pixels that changed rather than their mean change.
        changed = np.count_nonzero(np.any(final[..., :3] != initial[..., :3], axis=-1))
        assert changed > 0.01 * initial.shape[0] * initial.shape[1], f"The camera did not show the fall: {changed}"
        assert workload.validate()
    finally:
        workload.teardown()


def _check_defaults(module: Mapping[str, Any]) -> None:
    """Check warehouse selection and camera values against the workload defaults.

    Args:
        module: Imported benchmark functions.
    """
    from pxr import Sdf, Usd, UsdGeom

    normal_text, _ = module["_author"](1, (1280, 720), ["LdrColor"], 24.0)
    normal_layer = Sdf.Layer.CreateAnonymous()
    assert normal_layer.ImportFromString(module["compose_stage"](normal_text))
    normal_stage = Usd.Stage.Open(normal_layer)
    assert normal_stage.GetPrimAtPath("/World/Obstacle_00")
    normal_sensor = normal_stage.GetPrimAtPath("/Sensors/Camera_000")
    assert tuple(normal_sensor.GetAttribute("xformOp:translate").Get()) == (0.0, 0.0, 1.5)
    # Inspect the schema camera below the sensor without relying on its generated child name.
    normal_camera = next(UsdGeom.Camera(prim) for prim in normal_stage.Traverse() if prim.IsA(UsdGeom.Camera))
    assert abs(normal_camera.GetClippingRangeAttr().Get()[0] - 0.01) < 1e-6
    assert not normal_camera.GetPrim().GetAttribute("exposure:iso").HasAuthoredValueOpinion()

    args = module["parse_arguments"](
        "benchmarks.sensors.camera", "test", extend=module["_extend"], argv=["--print-stage", "--workload", "warehouse"]
    )
    assert args.scene is None
    assert not args.step_physics
    assert (args.frame_count, args.warmup_frames, args.readback) == (1000, 1, "cuda")
    text, products = module["_author"](2, (1280, 720), ["LdrColor"], 24.0, warehouse=True)
    with tempfile.TemporaryDirectory() as directory:
        scene = Path(directory) / module["WAREHOUSE_ASSET"]
        scene.parent.mkdir(parents=True)
        _write_scene(scene)
        with (
            patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": directory}),
            patch("builtins.print") as print_stage,
        ):
            assert (
                module["run_benchmark"](
                    args, sensor_layer=text, product_paths=products, read_frame=module["_read_frame"]
                )
                == 0
            )
        assert Path(args.scene).resolve() == scene.resolve()
        assert scene.resolve().as_posix() in print_stage.call_args.args[0]
    layer = Sdf.Layer.CreateAnonymous()
    assert layer.ImportFromString(text)
    stage = Usd.Stage.Open(layer)
    rotations = [((0, 0, 1), (1, 0, 0), (0, 1, 0)), ((0, 0, 1), (-1, 0, 0), (0, -1, 0))]
    for index, rotation in enumerate(rotations):
        prim = stage.GetPrimAtPath(f"/Sensors/Camera_{index:03d}")
        matrix = np.asarray(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0))
        np.testing.assert_allclose(matrix[:3, :3], rotation, atol=1e-6)
        np.testing.assert_allclose(matrix[3, :3], (-8, 13, 2))
        assert tuple(prim.GetAttribute("clippingRange").Get()) == (1, 1000000)
        assert prim.GetAttribute("focalLength").Get() == 24
        assert prim.GetAttribute("focusDistance").Get() == 400
        assert prim.GetAttribute("exposure:fStop").Get() == 5
        np.testing.assert_allclose(prim.GetAttribute("exposure:time").Get(), 0.02)
        np.testing.assert_allclose(prim.GetAttribute("verticalAperture").Get(), 15.2908)
        assert tuple(prim.GetAttribute("omni:sensor:frameRate").Get()) == (0, 1)
        assert not stage.GetPrimAtPath(products[index]).GetAttribute("omni:rtx:rt:ecoMode:enabled").Get()
        assert list(stage.GetPrimAtPath(products[index]).GetAttribute("omni:rtx:waitForEvents").Get()) == [
            "AllLoadingFinished",
            "OnlyOnFirstRequest",
        ]
    scene = stage.GetPrimAtPath("/PhysicsScene")
    assert not scene.GetAttribute("physxScene:enableGPUDynamics").Get()
    np.testing.assert_allclose(scene.GetAttribute("physxScene:frictionCorrelationDistance").Get(), 0.00025)
    np.testing.assert_allclose(scene.GetAttribute("physxScene:frictionOffsetThreshold").Get(), 0.0004)


def _check_scene_metadata(module: Mapping[str, Any]) -> None:
    """Preserve authored and fallback scene metadata while retaining the camera and physics prims.

    Args:
        module: Imported benchmark functions.
    """
    from pxr import Sdf, Usd, UsdGeom

    overlay, products = module["_author"](1, (1280, 720), ["LdrColor"], 24.0, warehouse=True)
    with tempfile.TemporaryDirectory() as directory:
        for index, metadata in enumerate(
            (
                '(defaultPrim = "Warehouse"; metersPerUnit = 1; kilogramsPerUnit = 1; upAxis = "Z"; '
                "timeCodesPerSecond = 30; framesPerSecond = 25; startTimeCode = 10; endTimeCode = 100)",
                "",
            )
        ):
            scene = Path(directory) / f"scene-{index}.usda"
            scene.write_text("#usda 1.0\n" + metadata + '\ndef Xform "Warehouse" {}\n')
            source = Usd.Stage.Open(str(scene))
            result = module["compose_stage"](overlay, scene=str(scene))
            layer = Sdf.Layer.CreateAnonymous()
            assert layer.ImportFromString(result)
            stage = Usd.Stage.Open(layer)
            assert [Path(path).resolve() for path in layer.subLayerPaths] == [scene.resolve()]
            assert UsdGeom.GetStageMetersPerUnit(stage) == UsdGeom.GetStageMetersPerUnit(source)
            assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.GetStageUpAxis(source)
            for key in ("defaultPrim", "timeCodesPerSecond", "framesPerSecond", "startTimeCode", "endTimeCode"):
                assert stage.GetMetadata(key) == source.GetMetadata(key)
            for path in ("/Warehouse", "/Sensors/Camera_000", products[0], "/PhysicsScene"):
                assert stage.GetPrimAtPath(path), path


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


def _check_remote_scene_metadata(main: Path) -> None:
    """Compose a scene that only OVStage's native resolver opens, served over HTTP on the loopback interface.

    Args:
        main: Benchmark entry point.

    Raises:
        AssertionError: The composed root lacks the scene's metadata, or a scene that cannot be opened is not reported.
    """
    from pxr import Sdf

    module = runpy.run_path(str(main))
    with tempfile.TemporaryDirectory() as directory, _served(Path(directory)) as url:
        (Path(directory) / "warehouse.usda").write_text(
            '#usda 1.0\n(defaultPrim = "Warehouse"; metersPerUnit = 1; kilogramsPerUnit = 1; upAxis = "Z"; '
            'timeCodesPerSecond = 30)\ndef Xform "Warehouse" {}\n'
        )
        scene = url + "/warehouse.usda"
        result = module["compose_stage"]('#usda 1.0\ndef Scope "Sensors" {}', scene=scene)
        layer = Sdf.Layer.CreateAnonymous()
        assert layer.ImportFromString(result)
        assert list(layer.subLayerPaths) == [scene]
        assert layer.defaultPrim == "Warehouse"
        assert layer.pseudoRoot.GetInfo("metersPerUnit") == 1
        assert layer.pseudoRoot.GetInfo("kilogramsPerUnit") == 1
        assert layer.pseudoRoot.GetInfo("upAxis") == "Z"
        assert layer.pseudoRoot.GetInfo("timeCodesPerSecond") == 30
        assert layer.GetPrimAtPath("/Sensors")
        try:
            module["compose_stage"]('#usda 1.0\ndef Scope "Sensors" {}', scene=url + "/missing.usda")
        except RuntimeError as error:
            assert "Unable to open the scene" in str(error), error
        else:
            raise AssertionError("A scene that cannot be opened must be reported")


def _check_motion(module: Mapping[str, Any], folder: Path, *, step_physics: bool) -> None:
    """Verify that only the physics-enabled workload moves the cube in the shared stage.

    Args:
        module: Imported benchmark functions.
        folder: Temporary directory owned and cleaned up by the parent process.
        step_physics: Whether physics must advance during the workload.
    """
    # Match the benchmark entry point: author with registered USD schemas before importing the renderer.
    text, products = module["_author"](1, (128, 128), ["LdrColor"], 24, warehouse=True)

    import ovrtx
    from isaacsim.client.prims import Xform

    scene = folder / "cube.usda"
    _write_scene(scene)
    args = module["parse_arguments"](
        "test.camera.motion",
        "test",
        extend=module["_extend"],
        argv=[
            *(["--step-physics"] if step_physics else []),
            "--scene",
            str(scene),
            "--num-frames",
            "30",
            "--warmup-frames",
            "1",
            "--resolution",
            "128",
            "128",
            "--output",
            str(folder / "result.json"),
        ],
    )
    workload = module["_define_benchmark"](
        args,
        product_paths=products,
        read_frame=module["_read_frame"],
        stage_text=module["compose_stage"](text, scene=str(scene)),
    )()

    def capture() -> np.ndarray:
        """Copy an image outside the measured workload.

        Returns:
            CPU image copy.
        """
        outputs = workload._renderer.step(render_products=set(products), delta_time=0.0, ordinal=1)
        frame = outputs[products[0]].frames[0]
        with frame.render_vars["LdrColor"].map(device=ovrtx.Device.CPU) as mapped:
            return np.from_dlpack(mapped).copy()

    try:
        workload.setup()
        assert (workload._manager is not None) == step_physics
        initial = capture()
        for _ in range(args.warmup_frames + args.frame_count):
            workload.run()
        height = Xform(workload._context, "/Cube").get_world_poses()[0].numpy()[0, 2]
        if step_physics:
            assert 0.2 < height < 1.0, f"Physics did not publish the falling cube pose: {height}"
        else:
            assert height == 2.0, f"Rendering-only mode moved the cube: {height}"
        final = capture()
        assert np.any(initial[..., :3])
        if step_physics:
            assert np.mean(np.abs(final[..., :3].astype(float) - initial[..., :3])) > 1.0
        assert workload.validate()
    finally:
        workload.teardown()


def check_provider_results(module: Mapping[str, Any]) -> None:
    """Check completion timing, aggregate counters, mapping errors, and resource cleanup.

    Args:
        module: Imported benchmark functions.

    Raises:
        AssertionError: A completion wait, counter, failed mapping, or cleanup does not follow the contract.
    """
    import ovsensors

    arguments = module["parse_arguments"](
        "benchmarks.sensors.camera",
        "test",
        extend=module["_extend"],
        argv=["--driver", "ovsensors", "--readback", "cpu", "--render-vars", "LdrColor", "NormalSD"],
    )
    active = []
    released = []
    fail_mapping = False

    @contextlib.contextmanager
    def measure(name: str) -> Iterator[None]:
        active.append(name)
        try:
            yield
        finally:
            active.pop()

    @contextlib.contextmanager
    def results(operation: Any) -> Iterator[list[Any]]:
        assert active == ["render"], "The completion wait must be inside the render region"
        try:
            yield [
                SimpleNamespace(
                    name="sensor_0",
                    failed=False,
                    frames=[
                        SimpleNamespace(
                            outputs=[SimpleNamespace(name=str(value), handle=value, valid=True) for value in (3, 5)]
                        )
                    ],
                )
            ]
        finally:
            released.append("results")

    @contextlib.contextmanager
    def mapped(handle: int, *, device: Any) -> Iterator[Any]:
        try:
            yield SimpleNamespace(
                status=object() if fail_mapping else ovsensors.EventStatus.COMPLETED,
                error_message="mapping failure detail",
                tensors=[handle],
            )
        finally:
            released.append(handle)

    def read_outputs(views: Sequence[Any]) -> Mapping[str, float]:
        assert released == [], "Mappings must outlive counter aggregation"
        return {"payload": sum(view.field() for view in views)}

    workload = module["_define_benchmark"](
        arguments,
        product_paths=(),
        read_frame=lambda *args: {},
        read_outputs=read_outputs,
        payload_counter="payload",
        stage_text="",
    )()
    workload._sensors = []
    workload._instance = SimpleNamespace(step=lambda *args, **kwargs: None, results=results, mapped=mapped)
    with patch.object(module["benchmark"], "measure", measure), patch.object(module["benchmark"], "record") as record:
        workload._render_provider(measured=True)
        record.assert_any_call("payload", 8, "count")
        assert sum(call.args[0] == "payload" for call in record.call_args_list) == 1
        assert released == [5, 3, "results"]
        released.clear()
        fail_mapping = True
        try:
            workload._render_provider(measured=True)
        except RuntimeError as error:
            assert "mapping failure detail" in str(error), str(error)
        else:
            raise AssertionError("Failed mapping was accepted")
        assert released == [3, "results"]


def main() -> None:
    """Run smoke checks, or one motion check inside a child process."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--driver",
        choices=("direct", "ovsensors", "sensor-participant"),
        default="direct",
        help="Check the direct renderer path (default) or the sensor participant path.",
    )
    parser.add_argument(
        "--renderer",
        choices=("full.rtx", "lite.gl", "lite.vk"),
        default="full.rtx",
        help="Renderer of the sensor participant checks (default: full.rtx).",
    )
    parser.add_argument("--motion-directory", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--step-physics", action="store_true", help=argparse.SUPPRESS)
    arguments = parser.parse_args()
    main = Path(__file__).with_name("main.py")
    if arguments.driver == "ovsensors":
        check_provider_results(runpy.run_path(str(main)))
        check_benchmark(
            main,
            (),
            frames=12,
            arguments=("--render-vars", "LdrColor", "NormalSD"),
            output_count=2,
            driver="ovsensors",
            warmup_frames=3,
        )
        print("Benchmark smoke test passed.")
        return
    module = runpy.run_path(str(main))
    participant = arguments.driver == "sensor-participant"
    if arguments.motion_directory is not None:
        if participant:
            _check_participant_motion(module, arguments.motion_directory, arguments.renderer)
        elif arguments.step_physics:
            _check_motion(module, arguments.motion_directory, step_physics=True)
        else:
            with patch.dict(sys.modules, {"isaacsim.physics_engines.physx": None, "isaacsim.physics.manager": None}):
                _check_motion(module, arguments.motion_directory, step_physics=False)
        return
    if participant:
        check_participant_arguments(module, "benchmarks.sensors.camera")
        check_participant(main, arguments.renderer)
        # Renderer logging can hold a file open until process exit on Windows, so check motion in a child process.
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).resolve()),
                    "--driver",
                    "sensor-participant",
                    "--renderer",
                    arguments.renderer,
                    "--motion-directory",
                    directory,
                ],
                check=True,
                timeout=180,
            )
        print("Benchmark smoke test passed.")
        return
    _check_defaults(module)
    _check_scene_metadata(module)
    _check_remote_scene_metadata(main)
    for step_physics in (False, True):
        check_benchmark(
            main,
            (
                "float focalLength = 24",
                'def Camera "Camera_001"',
                'def RenderProduct "CameraProduct_001"',
                'def PhysicsScene "PhysicsScene"',
                'string sourceName = "LdrColor"',
                'string sourceName = "NormalSD"',
            ),
            output_count=2,
            arguments=(
                "--workload",
                "warehouse",
                "--render-vars",
                "LdrColor",
                "NormalSD",
                *(["--step-physics"] if step_physics else []),
            ),
        )
    for step_physics in (False, True):
        # Renderer logging can hold a file open until process exit on Windows.
        # The parent removes the directory only after the child has exited.
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).resolve()),
                    "--motion-directory",
                    directory,
                    *(["--step-physics"] if step_physics else []),
                ],
                check=True,
                timeout=180,
            )
    print("Benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
