# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate the multiprocess viewer benchmark through its normal command line and result schema."""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from collections.abc import Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import patch


def check_pacing() -> None:
    """Exercise capped, uncapped and closed-viewer paths without wall-clock waits.

    Raises:
        AssertionError: Closing the viewer does not reject further samples.
    """
    from main import Workload

    workload = Workload()
    workload.viewer = SimpleNamespace(alive=True)
    workload.next_sample = 10.0
    with patch("main.time.perf_counter", side_effect=[9.99, 10.0]), patch("main.time.sleep") as sleep:
        workload.prepare_sample()
        assert math.isclose(sleep.call_args.args[0], 0.01)
        assert math.isclose(workload.next_sample, 10.0 + workload.time_step)
    with patch("main.time.perf_counter", return_value=11.0), patch("main.time.sleep") as sleep:
        workload.prepare_sample()
        sleep.assert_called_once_with(0.0)
        assert math.isclose(workload.next_sample, 11.0 + workload.time_step)
    workload.uncapped = True
    with patch("main.time.sleep") as sleep:
        workload.prepare_sample()
        sleep.assert_not_called()
    workload.viewer.alive = False
    try:
        workload.prepare_sample()
    except RuntimeError as error:
        assert "Viewer closed" in str(error)
    else:
        raise AssertionError("Closing the viewer must reject further samples")


def check_sample_cadence() -> None:
    """Use real scheduling to require one activation per phase after varying desktop startup waits."""
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import PythonParticipant, make_simulation
    from main import Workload
    from scene import POSITIONS

    for readiness_steps in range(6):
        workload = Workload(headless=True)
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(
            '#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1)\ndef Xform "World" {}\n'
        )
        counts = dict.fromkeys(("viewer_control", "physics", "renderer"), 0)

        def participant(name: str) -> PythonParticipant:
            def run(view: Any) -> Iterator[None]:
                while True:
                    counts[name] += 1
                    yield

            return PythonParticipant(run, rate=workload.rate)

        try:
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                workload.simulation = simulation
                for name in counts:
                    simulation.attach_participant(name, participant(name), position=POSITIONS[name])
                simulation.suspend_participant("physics")
                simulation.step(1)
                for _ in range(readiness_steps):
                    simulation.step(workload.period.time_at(1))
                workload._resume_physics()
                assert counts["physics"] == 1, counts
                previous = counts.copy()
                for _ in range(12):
                    workload.run()
                    assert all(counts[name] - previous[name] == 1 for name in counts), (
                        readiness_steps,
                        counts,
                        previous,
                    )
                    previous = counts.copy()
        finally:
            stage.close()


def check_scene_options() -> None:
    """Check that both processes' layers override the scene file only where the options differ from it.

    Raises:
        AssertionError: An override is missing, changes the file, or is authored when the option matches the file, or
            a layer count other than the file's is accepted.
    """
    from main import Workload
    from pxr import Gf, Usd
    from scene import (
        ANIMATED_PATH,
        CHASE_CAMERA_PATH,
        COLOR_PATH,
        HEIGHT,
        LAYERS,
        PRODUCT_PATH,
        RENDER_VAR_PATHS,
        WIDTH,
        scene_path,
        scene_root_layer,
    )

    scene = scene_path()
    authored = scene.read_bytes()
    optional = (ANIMATED_PATH, CHASE_CAMERA_PATH, PRODUCT_PATH)
    # Keep each layer referenced while its prims are read.
    # By default the layer only deactivates the camera on the projectile, the file's product and the sphere, at any
    # resolution.
    for layer in (scene_root_layer("gpu"), scene_root_layer("gpu", 160, 120)):
        assert [prim.path for prim in layer.rootPrims] == ["/World", "/Render"], [prim.path for prim in layer.rootPrims]
        assert all(layer.GetPrimAtPath(path).active is False for path in optional)
        assert not any(layer.GetPrimAtPath(path).properties for path in optional)
        layer_stage = Usd.Stage.Open(layer)
        assert not any(layer_stage.GetPrimAtPath(path).IsActive() for path in optional)
        assert layer_stage.GetPrimAtPath("/World/Projectile").IsActive()
    # With the chase camera and the sphere, the layer overrides only the product's ordered RenderVars, to LdrColor
    # alone.
    for layer in (
        scene_root_layer("gpu", chase_camera=True, kinematic_sphere=True),
        scene_root_layer("gpu", WIDTH, HEIGHT, chase_camera=True, kinematic_sphere=True),
    ):
        assert [prim.path for prim in layer.rootPrims] == ["/Render"], [prim.path for prim in layer.rootPrims]
        assert list(layer.GetPrimAtPath(PRODUCT_PATH).properties.keys()) == ["orderedVars"]
        layer_stage = Usd.Stage.Open(layer)
        assert layer_stage.GetPrimAtPath(PRODUCT_PATH).GetRelationship("orderedVars").GetTargets() == [COLOR_PATH]
        assert all(layer_stage.GetPrimAtPath(path).IsActive() for path in optional)
    # Each option keeps only its own prims.
    layer_stage = Usd.Stage.Open(scene_root_layer("gpu", kinematic_sphere=True))
    assert layer_stage.GetPrimAtPath(ANIMATED_PATH).IsActive()
    assert not layer_stage.GetPrimAtPath(CHASE_CAMERA_PATH).IsActive()
    layer_stage = Usd.Stage.Open(scene_root_layer("gpu", chase_camera=True))
    assert layer_stage.GetPrimAtPath(CHASE_CAMERA_PATH).IsActive()
    assert not layer_stage.GetPrimAtPath(ANIMATED_PATH).IsActive()
    # Keep each stage referenced while its prims are read.
    file_stage = Usd.Stage.Open(str(scene))
    assert file_stage.GetPrimAtPath(PRODUCT_PATH).GetRelationship("orderedVars").GetTargets() == RENDER_VAR_PATHS
    stage = Usd.Stage.Open(scene_root_layer("cpu", chase_camera=True))
    physics_scene = stage.GetPrimAtPath("/World/PhysicsScene")
    assert physics_scene.GetAttribute("physxScene:enableGPUDynamics").Get() is False
    assert physics_scene.GetAttribute("physxScene:broadphaseType").Get() == "MBP"
    assert stage.GetPrimAtPath(PRODUCT_PATH).GetAttribute("resolution").Get() == Gf.Vec2i(WIDTH, HEIGHT)
    stage = Usd.Stage.Open(scene_root_layer("gpu", 160, 120, chase_camera=True))
    assert stage.GetPrimAtPath("/World/PhysicsScene").GetAttribute("physxScene:enableGPUDynamics").Get() is True
    assert stage.GetPrimAtPath(PRODUCT_PATH).GetAttribute("resolution").Get() == Gf.Vec2i(160, 120)
    assert stage.GetPrimAtPath(PRODUCT_PATH).GetRelationship("orderedVars").GetTargets() == [COLOR_PATH]
    assert scene.read_bytes() == authored, "Overrides must not change the scene file"
    try:
        Workload(layers=LAYERS - 1)
    except ValueError as error:
        assert str(LAYERS) in str(error)
    else:
        raise AssertionError("A layer count other than the file's must be refused")
    refused = subprocess.run(
        [sys.executable, str(Path(__file__).with_name("main.py")), "--layers", "2"],
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert refused.returncode == 2 and "--layers" in refused.stderr, (refused.returncode, refused.stderr)
    # The physics process opens the scene with the same camera and sphere options as the benchmark process.
    for chase_camera in (False, True):
        for kinematic_sphere in (False, True):
            arguments = Workload(chase_camera=chase_camera, kinematic_sphere=kinematic_sphere)._physics_arguments()
            forwarded = ("--chase-camera" in arguments, "--kinematic-sphere" in arguments)
            assert forwarded == (chase_camera, kinematic_sphere), arguments
    # The physics process would not receive the animated sphere's pose, so this benchmark offers no animation.
    refused = subprocess.run(
        [sys.executable, str(Path(__file__).with_name("main.py")), "--usd-animation"],
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert refused.returncode == 2 and "--usd-animation" in refused.stderr, (refused.returncode, refused.stderr)


def check_validation_requires_hit() -> None:
    """Run physics alone until just before the projectile can reach the pyramid, and require an invalid result.

    Raises:
        AssertionError: The benchmark accepts a run in which no block was hit.
    """
    completed = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).with_name("main.py")),
            "--renderer",
            "none",
            "--physics-device",
            "cpu",
            "--uncapped",
            "--warmup-frames",
            "0",
            "--num-frames",
            "1",
        ],
        capture_output=True,
        text=True,
        timeout=200,
    )
    assert completed.returncode != 0 and "validate() returned False" in completed.stderr, (
        completed.returncode,
        completed.stderr[-2000:],
    )


def main() -> None:
    """Run a small headless scene and check the completed benchmark's samples.

    Raises:
        subprocess.TimeoutExpired: If the benchmark runs longer than its limit.
        subprocess.CalledProcessError: If the benchmark exits with an error.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--renderer", choices=("lite.gl", "full.rtx", "none"), required=True)
    parser.add_argument("--timeout", type=float, default=200.0, help="Limit of the benchmark run, in seconds.")
    parser.add_argument(
        "--chase-camera", action="store_true", help="Run the benchmark with the scene's camera on the projectile."
    )
    parser.add_argument(
        "--kinematic-sphere", action="store_true", help="Run the benchmark with the scene's kinematic sphere."
    )
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "result.json"
        try:
            completed = subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).with_name("main.py")),
                    "--renderer",
                    args.renderer,
                    "--physics-device",
                    "cpu",
                    "--width",
                    "160",
                    "--height",
                    "120",
                    "--headless",
                    "--uncapped",
                    # The projectile reaches the pyramid after about 11 steps; validation requires a knocked block.
                    "--warmup-frames",
                    "30",
                    "--num-frames",
                    "3",
                    "--output",
                    str(output),
                    "--capture-collector",
                    *(["--chase-camera"] if args.chase_camera else []),
                    *(["--kinematic-sphere"] if args.kinematic_sphere else []),
                ],
                check=False,
                # The provider core reports each frame's scene update. Journal verification would reread whole scenes.
                env={
                    **{name: value for name, value in os.environ.items() if name != "OVR_VERIFY_JOURNAL"},
                    "OVR_PROFILE_NATIVE_PHASES": "1",
                },
                stderr=subprocess.PIPE,
                text=True,
                timeout=args.timeout,
            )
        except subprocess.TimeoutExpired as timeout:
            # Keep what the benchmark logged before it was stopped.
            partial = timeout.stderr or b""
            sys.stderr.write(partial.decode(errors="replace") if isinstance(partial, bytes) else partial)
            raise
        # Keep the benchmark's log in the test output, as when it wrote to this process's standard error.
        sys.stderr.write(completed.stderr)
        completed.check_returncode()
        result = json.loads(output.read_text())
        (capture,) = Path(directory).glob("result.*.collector.json")
        seen = {series["name"]: series["seen"] for series in json.loads(capture.read_text())["run"]["series"]}
    if args.renderer == "none":
        # No renderer ran.
        assert not any(name.startswith("scope.Renderer.") and count for name, count in seen.items()), seen
    else:
        # The collector observed the renderer's steps.
        assert seen.get("scope.Renderer.executeNative.duration_ms", 0) > 0, seen

    assert result["schema"] == "isaacsim.performance.benchmarking.result.v3"
    assert result["status"]["valid"], result["status"]["errors"]
    suffix = ".no_renderer" if args.renderer == "none" else ""
    assert result["benchmark"]["id"] == f"benchmarks.viewer.pyramid_multiprocess{suffix}", result["benchmark"]["id"]
    parameters = result["benchmark"]["parameters"]
    for name, expected in {
        "renderer": args.renderer,
        "physics_device": "cpu",
        "layers": 14,
        "width": 160,
        "height": 120,
        "headless": True,
        "uncapped": True,
        "chase_camera": args.chase_camera,
        "kinematic_sphere": args.kinematic_sphere,
        "time_step": 1.0 / 60.0,
    }.items():
        assert parameters[name] == expected, (name, parameters[name])
    metrics = result["metrics"]
    assert len(metrics["duration_ms"]["samples"]) == 3
    assert [sample["value"] for sample in metrics["simulated_time_s"]["samples"]] == [1.0 / 60.0] * 3
    assert len(metrics["process_cpu_time_s"]["samples"]) == 3
    if args.renderer == "lite.gl":
        # The first frame reads the whole scene; later frames report no full update.
        updates = [
            (int(match.group(1) or match.group(2)), match.group(3) or "journal")
            for match in re.finditer(
                r"^OVRJOURNAL ordinal=(\d+) entries=|^OVRSCENECHANGE ordinal=(\d+) mode=(\S+)",
                completed.stderr,
                re.MULTILINE,
            )
        ]
        kinds = [kind for _, kind in updates]
        assert kinds and kinds[0] == "full" and "full" not in kinds[1:], kinds
        # Each measured frame shows the moving scene through an update: group the updates by frame ordinal.
        by_ordinal: dict[int, set[str]] = {}
        for ordinal, kind in updates:
            by_ordinal.setdefault(ordinal, set()).add(kind)
        measured = sorted(by_ordinal)[-3:]
        if args.chase_camera or args.kinematic_sphere:
            # With the camera on the projectile or the kinematic sphere, the renderer reads the complete stage every
            # frame, on develop too, and renders its difference: the camera rides on the moving projectile, and the
            # AnimatedProjectile has no reset transform stack, so the transform journal step refuses each window.
            # Either kind of update is accepted.
            assert len(by_ordinal) > 3 and all(
                by_ordinal[ordinal] & {"journal", "delta", "transform"} for ordinal in measured
            ), by_ordinal
        else:
            # The default scene takes the transform journal: once a journal step is accepted, no later frame reads the
            # complete stage (OVRSCENEACQUIRE), and every measured frame is a journal step. Counts, not timing.
            journal = [ordinal for ordinal, kind in updates if kind == "journal"]
            acquired = [
                int(ordinal) for ordinal in re.findall(r"^OVRSCENEACQUIRE ordinal=(\d+)$", completed.stderr, re.M)
            ]
            assert journal and not [ordinal for ordinal in acquired if ordinal > journal[0]], (journal, acquired)
            assert len(by_ordinal) > 3 and all("journal" in by_ordinal[ordinal] for ordinal in measured), by_ordinal
    if args.renderer == "none":
        check_validation_requires_hit()
    check_scene_options()
    check_sample_cadence()
    check_pacing()
    print("Multiprocess viewer benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
