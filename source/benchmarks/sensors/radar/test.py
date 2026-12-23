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

"""Check a short run of the radar benchmark through its own command line."""

from __future__ import annotations

import argparse
import contextlib
import functools
import io
import json
import runpy
import subprocess
import sys
import tempfile
from collections.abc import Mapping, Sequence
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import patch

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
) -> None:
    """Compose and run the benchmark, then validate its result."""
    if driver == "sensor-participant":
        arguments = (*arguments, "--driver", driver)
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
                str(_WARMUP_FRAMES),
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
        audit_path = Path(directory) / f"{main.parent.name}_workload.json"
        audit = json.loads(audit_path.read_text()) if driver == "sensor-participant" else None

    _check_document(document, frames, driver=driver)
    if audit is not None:
        expected = ("sensor-participant", "full.rtx", False)
        assert (audit["driver"], audit["renderer"], audit["frames_every_update"]) == expected, audit
        # Each sensor publishes at least one scan.
        assert audit["measured_sensor_frames"] >= _SENSOR_COUNT, audit
        assert audit["measured_invalid_frames"] == 0, audit
        assert audit["measured_outputs_without_frames"] == [], audit
        assert audit["retained_start_intervals"] == frames - 1, audit
    print("Benchmark smoke test passed.")


def _check_document(document: Mapping[str, Any], frames: int, *, driver: str = "direct") -> None:
    """Check that the result document reports a valid run of the requested configuration."""
    assert document["status"]["valid"], document["status"]["errors"]

    parameters = document["benchmark"]["parameters"]
    if driver == "direct":
        # Direct results keep their earlier parameters, so existing comparisons still match.
        assert "driver" not in parameters and "renderer" not in parameters, parameters
    else:
        assert (parameters["driver"], parameters["renderer"]) == ("sensor-participant", "full.rtx"), parameters
    assert parameters["readback"] == "cpu", parameters
    assert parameters["sensor_count"] == _SENSOR_COUNT, parameters
    assert (parameters["width"], parameters["height"]) == _RESOLUTION, parameters
    assert parameters["delta_time_s"] == _DELTA_TIME, parameters
    assert parameters["cache_policy"] == "shared", parameters
    assert document["environment"]["cache_policy"] == "shared", document["environment"]

    metrics = document["metrics"]
    assert len(metrics["duration_ms"]["samples"]) == frames, "Measured frames do not match what was requested"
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
    """Check, without rendering, that validation fails when a radar publishes no valid scan during measurement.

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
        assert workload.validate(), "Validation failed although every radar published"
        workload, args = run(True, folder)
        try:
            workload.validate()
        except RuntimeError as error:
            expected = f"2 of 3 sensor outputs published no valid frame in 3 updates: {outputs[1][0]}, {outputs[2][0]}."
            assert str(error).startswith(expected), error
        else:
            raise AssertionError("Validation passed although two radars published no scan during measurement")
        audit = json.loads((folder / f"{args.name}_workload.json").read_text())
        assert audit["measured_outputs_without_frames"] == [outputs[1][0], outputs[2][0]], audit


def check_scene_metadata(module: Mapping[str, Any]) -> None:
    """Check that a ``--scene`` keeps its stage metadata on the composed root, as stage metadata does not compose.

    Args:
        module: Imported benchmark functions.

    Raises:
        AssertionError: The composed root lacks the scene's metadata or the scene sublayer.
    """
    from pxr import Sdf

    with tempfile.TemporaryDirectory() as directory:
        scene = Path(directory) / "scene.usda"
        scene.write_text(
            '#usda 1.0\n(defaultPrim = "Warehouse"; upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1; '
            'timeCodesPerSecond = 30)\ndef Xform "Warehouse" {}\n'
        )
        sensors = '#usda 1.0\ndef Scope "Sensors" {}\ndef Scope "Render" {}\n'
        layer = Sdf.Layer.CreateAnonymous()
        assert layer.ImportFromString(module["compose_stage"](sensors, scene=str(scene)))
        assert [Path(path).resolve() for path in layer.subLayerPaths] == [scene.resolve()]
        for key, value in (
            ("defaultPrim", "Warehouse"),
            ("upAxis", "Z"),
            ("metersPerUnit", 1),
            ("kilogramsPerUnit", 1),
            ("timeCodesPerSecond", 30),
        ):
            assert layer.pseudoRoot.GetInfo(key) == value, (key, layer.pseudoRoot.GetInfo(key))


def main() -> None:
    """Run the smoke check of the selected driver."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--driver",
        choices=("direct", "sensor-participant"),
        default="direct",
        help="Check the direct renderer path (default) or the sensor participant path.",
    )
    driver = parser.parse_args().driver
    path = Path(__file__).with_name("main.py")
    check_scene_metadata(runpy.run_path(str(path)))
    if driver == "sensor-participant":
        module = runpy.run_path(str(path))
        check_participant_arguments(module, "benchmarks.sensors.radar")
        check_silent_output(module, "benchmarks.sensors.radar")
    check_benchmark(
        path,
        (
            'def OmniRadar "Radar_001"',
            'def RenderProduct "RadarProduct_001"',
        ),
        # At the smoke-test time step, a scan takes five steps; measure several scans.
        frames=20,
        driver=driver,
    )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
