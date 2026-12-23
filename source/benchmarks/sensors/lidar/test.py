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

"""Check a short run of the lidar benchmark through its own command line."""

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

sys.dont_write_bytecode = True


_SENSOR_COUNT = 2


_WARMUP_FRAMES = 1


_RESOLUTION = (1, 1)


_DELTA_TIME = 0.02


def check_benchmark(
    main: Path,
    stage_contains: Sequence[str],
    *,
    frames: int = 8,
    arguments: Sequence[str] = (),
    driver: str = "direct",
    warmup_frames: int = _WARMUP_FRAMES,
) -> None:
    """Compose and run the benchmark, then validate its result."""
    arguments = (*arguments, "--driver", driver)
    if driver == "sensor-participant":
        stage_contains = (*stage_contains, 'token isaac:sensor:provider = "full.rtx"')
    composed = subprocess.run(
        [sys.executable, str(main), "--print-stage", "--num-sensors", str(_SENSOR_COUNT), *arguments],
        capture_output=True,
        text=True,
        check=False,
    )
    assert composed.returncode == 0, f"Composing the stage exited with {composed.returncode}\n{composed.stderr}"
    for fragment in stage_contains:
        assert fragment in composed.stdout, f"Composed stage does not contain: {fragment}"

    with tempfile.TemporaryDirectory() as directory:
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
        audit = json.loads((Path(directory) / "lidar_workload.json").read_text())
        assert audit["step_physics"] == ("--step-physics" in arguments)
        if driver == "sensor-participant":
            expected = ("sensor-participant", "full.rtx", False)
            assert (audit["driver"], audit["renderer"], audit["frames_every_update"]) == expected, audit
            # Each sensor publishes at least one scan.
            assert audit["measured_sensor_frames"] >= _SENSOR_COUNT, audit
            assert audit["measured_invalid_frames"] == 0, audit
            assert audit["measured_outputs_without_frames"] == [], audit
            assert audit["retained_start_intervals"] == frames - 1, audit
        else:
            assert audit["interval_count"] == frames - 1
            assert audit["total_updates"] == frames + warmup_frames

    _check_document(document, frames, driver=driver)
    print("Benchmark smoke test passed.")


def _check_document(document: Mapping[str, Any], frames: int, *, driver: str = "direct") -> None:
    """Check that the result document reports a valid run of the requested configuration."""
    assert document["status"]["valid"], document["status"]["errors"]

    parameters = document["benchmark"]["parameters"]
    if driver in ("direct", "ovsensors"):
        # Record the selected stepping path even when using the default direct renderer.
        assert parameters["driver"] == driver and "renderer" not in parameters, parameters
    else:
        assert (parameters["driver"], parameters["renderer"]) == ("sensor-participant", "full.rtx"), parameters
    assert parameters["lidar_model"] == "wpm", parameters
    assert parameters["readback"] == "cpu", parameters
    assert parameters["sensor_count"] == _SENSOR_COUNT, parameters
    assert (parameters["width"], parameters["height"]) == _RESOLUTION, parameters
    assert parameters["delta_time_s"] == _DELTA_TIME, parameters
    assert parameters["cache_policy"] == "shared", parameters
    assert document["environment"]["cache_policy"] == "shared", document["environment"]

    metrics = document["metrics"]
    assert len(metrics["duration_ms"]["samples"]) == frames, "Measured frames do not match what was requested"
    assert len(metrics["update_start_interval_ms"]["samples"]) == frames - 1
    simulated = [sample["value"] for sample in metrics["simulated_time_s"]["samples"]]
    assert simulated == [_DELTA_TIME] * frames, "Recorded simulated time does not follow the delta-time parameter"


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


def check_silent_output(module: Mapping[str, Any], identifier: str) -> None:
    """Check, without rendering, that validation fails when a lidar publishes no valid scan during measurement.

    A stand-in read publishes a new scan in every update on the first of three outputs. In the failing run, the second
    publishes only in the warmup update and the third never does.

    Args:
        module: Imported benchmark functions.
        identifier: Benchmark identifier passed to ``parse_arguments``.

    Raises:
        AssertionError: Validation fails when every output publishes, or passes or misreports the silent outputs.
        RuntimeError: Validation rejects a run in which every output publishes.
    """
    import isaacsim.sensors.outputs as sensor_outputs
    from isaacsim.simulation import FrameClock

    outputs = [(f"/Render/Product_{index}/PointCloud", "PointCloud", None) for index in range(3)]

    class Simulation:
        """Simulation stand-in whose steps only advance its time."""

        current_time = 0

        def step(self, interval_ns: int) -> None:
            self.current_time += interval_ns

    def run(silent: bool, folder: Path) -> tuple[Any, argparse.Namespace]:
        argv = ["--driver", "sensor-participant", "--readback", "none", "--num-frames", "3"]
        args = module["parse_arguments"](
            identifier, "test", extend=module["_extend"], argv=[*argv, "--output", str(folder / "result.json")]
        )
        workload = module["_define_participant_benchmark"](
            args, outputs=outputs, read_outputs=module["_read_outputs"], stage_text=""
        )()
        workload._simulation = Simulation()
        workload._clock = FrameClock(args.update_rate)

        def read_output_frames(context: Any, selections: Any) -> SimpleNamespace:
            new = workload._steps + 1
            # The second output loses its frameId after warmup, which publishes nothing new.
            frame_ids = (new, None if workload._steps == 1 else 1, None) if silent else (new, new, new)
            return SimpleNamespace(
                frames=[
                    SimpleNamespace(path=path, frame_id=frame_id, valid=True)
                    for (path, _, _), frame_id in zip(outputs, frame_ids, strict=True)
                ]
            )

        with patch.object(sensor_outputs, "read_output_frames", read_output_frames):
            for _ in range(args.warmup_frames + args.frame_count):
                workload.run()
        return workload, args

    with tempfile.TemporaryDirectory() as directory:
        folder = Path(directory)
        workload, _ = run(False, folder)
        assert workload.validate(), "Validation failed although every lidar published"
        workload, args = run(True, folder)
        try:
            workload.validate()
        except RuntimeError as error:
            expected = f"2 of 3 sensor outputs published no valid frame in 3 updates: {outputs[1][0]}, {outputs[2][0]}."
            assert str(error).startswith(expected), error
        else:
            raise AssertionError("Validation passed although two lidars published no scan during measurement")
        audit = json.loads((folder / f"{args.name}_workload.json").read_text())
        assert audit["measured_outputs_without_frames"] == [outputs[1][0], outputs[2][0]], audit


def _check_stage_composition(main: Path) -> None:
    """Check external scene metadata and requested render-product dimensions.

    Args:
        main: Benchmark entry point.
    """
    from pxr import Sdf, Usd, UsdGeom

    module = runpy.run_path(str(main))
    args = module["parse_arguments"](
        "test.lidar",
        "test",
        extend=module["_extend"],
        argv=[
            "--workload",
            "warehouse",
            "--resolution",
            "1",
            "1",
            "--motion-bvh",
            "disable",
            "--coords-type",
            "SPHERICAL",
        ],
    )
    assert args.resolution == (1, 1)
    assert args.frame_count == 1000 and not args.step_physics
    assert args.motion_bvh == "disable"
    assert args.coords_type == "SPHERICAL"
    assert args.scene is None and not args.synthetic_scene
    text, products = module["_author"](2, args)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "scene.usda"
        source = Usd.Stage.CreateNew(str(path))
        world = UsdGeom.Xform.Define(source, "/Warehouse").GetPrim()
        source.SetDefaultPrim(world)
        UsdGeom.SetStageMetersPerUnit(source, 1.0)
        UsdGeom.SetStageUpAxis(source, UsdGeom.Tokens.z)
        source.SetTimeCodesPerSecond(60)
        source.GetRootLayer().Save()
        root = Sdf.Layer.CreateAnonymous()
        assert root.ImportFromString(module["compose_stage"](text, scene=str(path)))
        composed = Usd.Stage.Open(root)
        assert UsdGeom.GetStageMetersPerUnit(composed) == 1.0
        assert UsdGeom.GetStageUpAxis(composed) == "Z"
        assert composed.GetTimeCodesPerSecond() == 60
        assert composed.GetDefaultPrim().GetPath() == "/Warehouse"
        assert [Path(scene).resolve() for scene in root.subLayerPaths] == [path.resolve()]
        assert tuple(composed.GetPrimAtPath(products[0]).GetAttribute("resolution").Get()) == (1, 1)
        for index in range(2):
            sensor = composed.GetPrimAtPath(f"/Sensors/Lidar_{index:03d}")
            assert tuple(sensor.GetAttribute("xformOp:translate").Get()) == (-8.0, 13.0 + index * 2.0, 2.0)
        assert composed.GetPrimAtPath("/Sensors/Lidar_000").GetAttribute("xformOp:orient").Get() == (
            composed.GetPrimAtPath("/Sensors/Lidar_001").GetAttribute("xformOp:orient").Get()
        )
        default_scene = Path(directory) / module["WAREHOUSE_ASSET"]
        default_scene.parent.mkdir(parents=True)
        source.GetRootLayer().Export(str(default_scene))
        args.print_stage = True
        with patch.dict(os.environ, {"ISAACSIM_ASSET_ROOT": directory}), patch("builtins.print") as printed:
            assert (
                module["run_benchmark"](
                    args, sensor_layer=text, product_paths=products, read_frame=module["_read_frame"]
                )
                == 0
            )
        assert Path(args.scene) == default_scene
        assert default_scene.resolve().as_posix() in printed.call_args.args[0]
        # USD layers may retain open files on Windows; release them before cleanup.
        del sensor, composed, root, source, world
    args = module["parse_arguments"](
        "test.lidar", "test", extend=module["_extend"], argv=["--resolution", "320", "240"]
    )
    text, products = module["_author"](1, args)
    root = Sdf.Layer.CreateAnonymous()
    assert root.ImportFromString(text)
    assert tuple(root.GetPrimAtPath(products[0]).attributes["resolution"].default) == (320, 240)


def _check_core_model(main: Path) -> None:
    """Check Core selection, asset parameters, and explicit cadence overrides without downloads.

    Args:
        main: Benchmark entry point.
    """
    from isaacsim.context.usd import Backend, make_usd_context
    from pxr import Sdf, Usd

    module = runpy.run_path(str(main))
    with tempfile.TemporaryDirectory() as directory:
        parameters = Path(directory) / "parameters.usda"
        parameters.write_text("""#usda 1.0
(defaultPrim = "Sensor")
def OmniLidar "Sensor" {
    float omni:sensor:Core:farRangeM = 123
    float[] omni:sensor:Core:emitterState:s001:elevationDeg = [-10, 10]
    bool omni:sensor:Core:partialOutputs = true
}
""")
        config = Path(directory) / "core.usda"
        config.write_text("""#usda 1.0
(defaultPrim = "Sensor")
def OmniLidar "Sensor" (prepend references = @parameters.usda@) {}
""")
        for kind in ("Rotary", "Solid_State"):
            for override in (False, True):
                args = module["parse_arguments"](
                    "test.lidar",
                    "test",
                    extend=module["_extend"],
                    argv=[
                        "--lidar-model",
                        "core",
                        "--lidar-type",
                        kind,
                        "--core-config",
                        str(config),
                        *(["--instant-lidar", "--partial-outputs"] if override else []),
                    ],
                )
                assert args.instant_lidar == override and args.partial_outputs == override
                text, _ = module["_author"](2, args)
                authored = Sdf.Layer.CreateAnonymous()
                assert authored.ImportFromString(text)
                stage = Usd.Stage.Open(authored)
                layer = stage.Flatten()
                for index in range(2):
                    sensor = layer.GetPrimAtPath(f"/Sensors/Lidar_{index:03d}")
                    assert sensor.attributes["omni:sensor:modelName"].default == "LidarCore"
                    assert sensor.attributes["omni:sensor:Core:farRangeM"].default == 123
                    assert list(sensor.attributes["omni:sensor:Core:emitterState:s001:elevationDeg"].default) == [
                        -10,
                        10,
                    ]
                    assert sensor.attributes["omni:sensor:Core:partialOutputs"].default == override
                    assert sensor.attributes["omni:sensor:Core:instantLidar"].default == override
                del sensor, layer, stage, authored

        context = make_usd_context(Backend.OVSTAGE)
        context.create_from_string(text)
        try:
            ranges = context.read(["/Sensors/Lidar_000", "/Sensors/Lidar_001"], "omni:sensor:Core:farRangeM")
            assert ranges.numpy().ravel().tolist() == [123.0, 123.0]
        finally:
            context.close()

        args.core_config = "https://example.com/assets/Example_Rotary.usda"
        with patch.object(
            Sdf.Layer, "FindOrOpen", side_effect=AssertionError("Remote authoring must defer resolution")
        ):
            text, _ = module["_author"](1, args)
        layer = Sdf.Layer.CreateAnonymous()
        assert layer.ImportFromString(text)
        assert layer.GetPrimAtPath("/Sensors/Lidar_000").referenceList.prependedItems[0].assetPath == args.core_config
        del layer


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
    """Verify physics advances and publishes motion only when enabled.

    Args:
        module: Imported benchmark functions.
        folder: Directory owned by the parent process for Windows-safe cleanup.
        step_physics: Whether to advance physics.
    """
    scene = folder / "cube.usda"
    scene.write_text("""#usda 1.0
(metersPerUnit = 1; upAxis = "Z")
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
    double size = 1
    double3 xformOp:translate = (0, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    float physics:mass = 1
}
""")
    args = module["parse_arguments"](
        "test.lidar.motion",
        "test",
        extend=module["_extend"],
        argv=[
            "--scene",
            str(scene),
            "--num-frames",
            "30",
            "--readback",
            "none",
            "--output",
            str(folder / "result.json"),
            *(["--step-physics"] if step_physics else []),
        ],
    )
    text, products = module["_author"](1, args)
    from isaacsim.client.prims import Xform

    workload = module["_define_benchmark"](
        args,
        product_paths=products,
        read_frame=module["_read_frame"],
        stage_text=module["compose_stage"](text, scene=str(scene)),
        renderer_config={"motion_bvh": args.motion_bvh},
    )()
    try:
        workload.setup()
        assert (workload._manager is not None) == step_physics
        for _ in range(args.warmup_frames + args.frame_count):
            workload.run()
        height = Xform(workload._context, "/Cube").get_world_poses()[0].numpy()[0, 2]
        assert (3.0 < height < 4.0) if step_physics else height == 5.0, height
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
        "benchmarks.sensors.lidar",
        "test",
        extend=module["_extend"],
        argv=["--driver", "ovsensors", "--readback", "cpu"],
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
        assert active == ["step"], "The completion wait must be inside the render region"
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
    """Run smoke checks, or a motion check in an isolated process."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--driver",
        choices=("direct", "ovsensors", "sensor-participant"),
        default="direct",
        help="Check the direct renderer path (default) or the sensor participant path.",
    )
    parser.add_argument("--motion-directory", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--step-physics", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    path = Path(__file__).with_name("main.py")
    if args.driver == "ovsensors":
        check_provider_results(runpy.run_path(str(path)))
        check_benchmark(path, (), frames=12, driver="ovsensors", warmup_frames=3)
        print("Benchmark smoke test passed.")
        return
    if args.driver == "sensor-participant":
        module = runpy.run_path(str(path))
        check_participant_arguments(module, "benchmarks.sensors.lidar")
        check_silent_output(module, "benchmarks.sensors.lidar")
        check_benchmark(
            path,
            ('def OmniLidar "Lidar_001"', 'def RenderProduct "LidarProduct_001"'),
            frames=20,
            arguments=("--synthetic-scene", "--step-physics"),
            driver=args.driver,
        )
        return
    if args.motion_directory is not None:
        module = runpy.run_path(str(path))
        if args.step_physics:
            _check_motion(module, args.motion_directory, step_physics=True)
        else:
            with patch.dict(sys.modules, {"isaacsim.physics_engines.physx": None, "isaacsim.physics.manager": None}):
                _check_motion(module, args.motion_directory, step_physics=False)
        return
    _check_stage_composition(path)
    _check_core_model(path)
    _check_remote_scene_metadata(path)
    for step_physics in (False, True):
        check_benchmark(
            path,
            (
                'def OmniLidar "Lidar_001"',
                '"OmniSensorGenericLidarWpmAPI"',
                'def RenderProduct "LidarProduct_001"',
                'uniform string sourceName = "PointCloud"',
            ),
            frames=20,
            arguments=("--synthetic-scene", *(["--step-physics"] if step_physics else [])),
        )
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


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
