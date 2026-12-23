# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check a short run of the camera scene update benchmark through its own command line."""

from __future__ import annotations

import argparse
import json
import os
import runpy
import subprocess
import sys
import tempfile
from collections.abc import Mapping
from pathlib import Path
from types import SimpleNamespace
from typing import Any

sys.dont_write_bytecode = True


_MEASURED_FRAMES = 3


def _check_summary(module: Mapping[str, Any]) -> None:
    """Check the scene update summary on a synthetic log with each line form the renderers print.

    Args:
        module: Imported benchmark functions.

    Raises:
        AssertionError: The summary miscounts a decision, keeps a suffix in a reason, or counts warmup.
    """
    warmup = [
        "OVRSCENECHANGE ordinal=1 mode=full effective_paths=0 resolved_worlds=0 census_unchanged=0 direct=0",
        "OVRJOURNAL ordinal=1 refused reason=history frontier",
    ]
    measured = [
        "OVRSCENECHANGE ordinal=2 mode=delta effective_paths=3 resolved_worlds=3 census_unchanged=1 direct=0",
        "OVRJOURNAL ordinal=3 entries=4 edits=4 changed=4 window=1 frontier=3 journal_ms=0.1 proof_ms=0.0",
        "OVRJOURNAL ordinal=4 refused reason=residual proof failed",
        "OVRJOURNAL ordinal=5 fold-refused reason=residual proof failed changed=1",
        "OVRJOURNAL ordinal=6 refused reason=history frontier",
        "OVRSCENECHANGE ordinal=6 mode=transform effective_paths=4 resolved_worlds=4 census_unchanged=1 direct=1",
        "an unrelated native line",
    ]
    with tempfile.TemporaryDirectory() as directory:
        log = Path(directory) / "scene_updates.log"
        log.write_text("\n".join([*warmup, module["MEASUREMENT_MARKER"], *measured]) + "\n")
        summary = module["summarize_scene_updates"](log)
        assert summary == {
            "measurement_marker_found": True,
            "modes": {"delta": 1, "transform": 1},
            "journal_applied": 1,
            "journal_refusals": {"residual proof failed": 2, "history frontier": 1},
        }, summary
        log.write_text("\n".join([*warmup, *measured]) + "\n")
        summary = module["summarize_scene_updates"](log)
        assert not summary["measurement_marker_found"], summary
        assert summary["modes"] == {"full": 1, "delta": 1, "transform": 1}, summary


def _check_motion_check(module: Mapping[str, Any]) -> None:
    """Check, without physics, that the sample and validation hooks reject a body that kept its pose.

    Args:
        module: Imported benchmark functions.

    Raises:
        AssertionError: A hook accepts a period in which a body kept its pose, or miscounts the bodies that kept it.
        RuntimeError: A hook rejects a period in which every body moved.
    """
    import numpy as np

    poses = np.zeros((2, 7), dtype=np.float32)

    class Context:
        """Context stand-in that returns the current poses published at the simulation's time."""

        def read(self, paths: list[str], attribute: str, time: int) -> SimpleNamespace:
            assert (paths, attribute, time) == (["/A", "/B"], "rigid-body:transforms", 0), (paths, attribute, time)
            published = poses.copy()
            return SimpleNamespace(numpy=lambda: published)

    for hook in ("prepare_sample", "validate"):
        workload = module["Workload"](camera_path="none", bodies=2)
        workload.context = Context()
        workload.body_paths = ["/A", "/B"]
        # A simulation at the last camera frame's time, so validation fails only through the motion check.
        workload.simulation = SimpleNamespace(current_time=0)
        workload.camera_period = SimpleNamespace(time_at=lambda frames: 0)
        # The first sample reads the initial poses; in the first period both bodies turn, in the second only one.
        workload.prepare_sample()
        workload.frames = 1
        poses[:, 3] += 0.01
        workload.prepare_sample()
        workload.frames = 2
        poses[0, 3] += 0.01
        try:
            getattr(workload, hook)()
        except RuntimeError as error:
            assert "1 of 2 bodies" in str(error), error
        else:
            raise AssertionError(f"{hook} accepted a body that kept its pose")


def _check_failed_frame(module: Mapping[str, Any]) -> None:
    """Check, without rendering, that the frame check rejects a renderer participant frame that carries an error.

    Args:
        module: Imported benchmark functions.

    Raises:
        AssertionError: The check accepts the failed frame or misreports its error.
    """
    import numpy as np

    # An error row carries the new ordinal and the expected time, which alone would pass the check.
    metadata = np.asarray([[0, 0, 1, 0]], dtype=np.uint64)
    error = np.frombuffer(b"render failed", dtype=np.uint8).reshape(1, -1)
    workload = module["Workload"](camera_path="renderer-participant")
    workload.frames = 1
    workload.camera_period = SimpleNamespace(time_at=lambda frames: 0)
    workload.context = SimpleNamespace(
        read=lambda path, attribute: (metadata, None, SimpleNamespace(numpy=lambda: error), None)
    )
    try:
        workload._check_frame()
    except RuntimeError as failure:
        assert str(failure) == "The camera frame failed: render failed", failure
    else:
        raise AssertionError("The frame check accepted a failed frame")


def check_benchmark(main: Path, camera_path: str, renderer: str) -> None:
    """Run the benchmark from an empty working directory, then validate its result and scene update summary.

    OpenGL and Vulkan runs with a camera also record their scene update decisions.

    Args:
        main: Benchmark entry point.
        camera_path: Participant that renders the camera, or ``"none"``.
        renderer: Renderer library of the camera.

    Raises:
        AssertionError: The run is invalid, writes into its working directory, or misreports its decisions.
    """
    scene_update_log = camera_path != "none" and renderer != "full.rtx"
    with tempfile.TemporaryDirectory() as results, tempfile.TemporaryDirectory() as working:
        subprocess.run(
            [
                sys.executable,
                str(main),
                "--camera-path",
                camera_path,
                "--renderer",
                renderer,
                "--bodies",
                "4",
                "--static-prims",
                "16",
                "--warmup-frames",
                "1",
                "--measured-frames",
                str(_MEASURED_FRAMES),
                *(["--scene-update-log"] if scene_update_log else []),
            ],
            check=True,
            cwd=working,
            env={**os.environ, "ISAACSIM_BENCHMARK_OUTPUT_DIR": results},
        )
        assert not any(Path(working).iterdir()), "The run wrote into its working directory"
        output = Path(results) / "camera_scene_updates.json"
        document = json.loads(output.read_text())
        summary_path = Path(results) / "camera_scene_updates_scene_updates.json"
        summary = json.loads(summary_path.read_text()) if scene_update_log else None

    assert document["status"]["valid"], document["status"]["errors"]
    parameters = document["benchmark"]["parameters"]
    expected = (camera_path, renderer, 4, 16, scene_update_log)
    actual = tuple(parameters[key] for key in ("camera_path", "renderer", "bodies", "static_prims", "scene_update_log"))
    assert actual == expected, parameters
    assert len(document["metrics"]["duration_ms"]["samples"]) == _MEASURED_FRAMES
    for region in ("between_frames", "frame_update"):
        samples = document["regions"][region]["samples"]
        assert sum(sample["phase"] == "measurement" for sample in samples) == _MEASURED_FRAMES, region
    if summary is not None:
        assert summary["measurement_marker_found"], summary
        # Each measured frame either applies the physics transform journal or reports one scene change.
        decisions = summary["journal_applied"] + sum(summary["modes"].values())
        assert decisions == _MEASURED_FRAMES, summary


def main() -> None:
    """Check the scene update summary, the motion check and the failed-frame check, then run the camera path."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--camera-path", choices=("sensor-participant", "renderer-participant", "none"), default="sensor-participant"
    )
    parser.add_argument("--renderer", choices=("lite.gl", "lite.vk", "full.rtx"), default="lite.gl")
    arguments = parser.parse_args()
    main = Path(__file__).with_name("main.py")
    module = runpy.run_path(str(main))
    _check_summary(module)
    _check_motion_check(module)
    _check_failed_frame(module)
    check_benchmark(main, arguments.camera_path, arguments.renderer)
    print("Camera scene update benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
