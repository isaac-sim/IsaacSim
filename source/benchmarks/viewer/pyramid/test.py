# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate the viewer benchmark through its normal command line and result schema."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import tempfile
from collections.abc import Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import patch

WARMUP_FRAMES = 30


def check_scene_options() -> None:
    """Check that options override the scene file on the root layer only, and only where they differ from it.

    Raises:
        AssertionError: An override is missing, changes the file, or is authored when the option matches the file, or
            an option combination the benchmark refuses is accepted.
    """
    from main import (
        ANIMATED_PATH,
        CHASE_CAMERA_PATH,
        COLOR_PATH,
        HEIGHT,
        LAYERS,
        PRODUCT_PATH,
        RENDER_VAR_PATHS,
        WIDTH,
        Workload,
        scene_path,
        scene_root_layer,
    )
    from pxr import Gf, Usd

    scene = scene_path()
    authored = scene.read_bytes()
    # By default the layer only deactivates the camera on the projectile, the file's product and the sphere.
    default = scene_root_layer("gpu", WIDTH, HEIGHT)
    assert [prim.path for prim in default.rootPrims] == ["/World", "/Render"], [prim.path for prim in default.rootPrims]
    for path in (ANIMATED_PATH, CHASE_CAMERA_PATH, PRODUCT_PATH):
        assert default.GetPrimAtPath(path).active is False, path
        assert not default.GetPrimAtPath(path).properties, path
    stage = Usd.Stage.Open(default)
    inactive = {
        path for path in (ANIMATED_PATH, CHASE_CAMERA_PATH, PRODUCT_PATH) if not stage.GetPrimAtPath(path).IsActive()
    }
    assert inactive == {ANIMATED_PATH, CHASE_CAMERA_PATH, PRODUCT_PATH}, inactive
    assert stage.GetPrimAtPath("/World/Projectile").IsActive() and stage.GetPrimAtPath("/Render").IsActive()
    resized = scene_root_layer("gpu", 160, 120)
    assert not resized.GetPrimAtPath(PRODUCT_PATH).properties, "The deactivated product needs no resolution override"
    # With the chase camera and the sphere, the layer overrides only the product's ordered RenderVars, to LdrColor
    # alone.
    authored_scene = scene_root_layer("gpu", WIDTH, HEIGHT, chase_camera=True, kinematic_sphere=True)
    assert [prim.path for prim in authored_scene.rootPrims] == ["/Render"], authored_scene.rootPrims
    assert list(authored_scene.GetPrimAtPath(PRODUCT_PATH).properties.keys()) == ["orderedVars"]
    stage = Usd.Stage.Open(authored_scene)
    assert stage.GetPrimAtPath(PRODUCT_PATH).GetRelationship("orderedVars").GetTargets() == [COLOR_PATH]
    assert all(stage.GetPrimAtPath(path).IsActive() for path in (ANIMATED_PATH, CHASE_CAMERA_PATH, PRODUCT_PATH))
    # Each option keeps only its own prims.
    stage = Usd.Stage.Open(scene_root_layer("gpu", WIDTH, HEIGHT, kinematic_sphere=True))
    assert stage.GetPrimAtPath(ANIMATED_PATH).IsActive() and not stage.GetPrimAtPath(CHASE_CAMERA_PATH).IsActive()
    stage = Usd.Stage.Open(scene_root_layer("gpu", WIDTH, HEIGHT, chase_camera=True))
    assert stage.GetPrimAtPath(CHASE_CAMERA_PATH).IsActive() and not stage.GetPrimAtPath(ANIMATED_PATH).IsActive()
    # Keep each stage referenced while its prims are read.
    file_stage = Usd.Stage.Open(str(scene))
    assert file_stage.GetPrimAtPath(PRODUCT_PATH).GetRelationship("orderedVars").GetTargets() == RENDER_VAR_PATHS
    physics_scene = stage.GetPrimAtPath("/World/PhysicsScene")
    assert physics_scene.GetAttribute("physxScene:enableGPUDynamics").Get() is True
    assert physics_scene.GetAttribute("physxScene:broadphaseType").Get() == "GPU"
    assert stage.GetPrimAtPath(PRODUCT_PATH).GetAttribute("resolution").Get() == Gf.Vec2i(WIDTH, HEIGHT)
    assert stage.GetTimeCodesPerSecond() == 60.0 and stage.GetStartTimeCode() == 0.0
    stage = Usd.Stage.Open(scene_root_layer("cpu", 160, 120, chase_camera=True))
    physics_scene = stage.GetPrimAtPath("/World/PhysicsScene")
    assert physics_scene.GetAttribute("physxScene:enableGPUDynamics").Get() is False
    assert physics_scene.GetAttribute("physxScene:broadphaseType").Get() == "MBP"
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
    # The animation moves the sphere, so it is refused while the sphere is off.
    try:
        Workload(usd_animation=True)
    except ValueError as error:
        assert "kinematic sphere" in str(error)
    else:
        raise AssertionError("The USD animation without the kinematic sphere must be refused")
    Workload(usd_animation=True, kinematic_sphere=True)
    refused = subprocess.run(
        [sys.executable, str(Path(__file__).with_name("main.py")), "--usd-animation"],
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert refused.returncode == 2 and "--kinematic-sphere" in refused.stderr, (refused.returncode, refused.stderr)


def check_validation_requires_hit(launcher: list[str], engine: str) -> None:
    """Run physics alone until just before the projectile can reach the pyramid, and require an invalid result.

    Args:
        launcher: Interpreter command that runs the benchmark script.
        engine: Physics engine to select.

    Raises:
        AssertionError: The benchmark accepts a run in which no block was hit.
    """
    completed = subprocess.run(
        [
            *launcher,
            str(Path(__file__).with_name("main.py")),
            "--renderer",
            "none",
            "--engine",
            engine,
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
        timeout=180,
    )
    assert completed.returncode != 0 and "validate() returned False" in completed.stderr, (
        completed.returncode,
        completed.stderr[-2000:],
    )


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
    """Use real scheduling to require one activation per phase after varying desktop startup waits.

    Runs with and without the USD animation participant, which is suspended and resumed with physics when selected.
    """
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.simulation import PythonParticipant, make_simulation
    from main import POSITIONS, Workload

    # Animation writes the sphere's pose that physics consumes in the same step, so it runs first.
    assert POSITIONS["usd_animation"] < POSITIONS["physics"], POSITIONS
    for usd_animation, readiness_steps in ((animated, steps) for animated in (False, True) for steps in range(6)):
        workload = Workload(headless=True, kinematic_sphere=usd_animation, usd_animation=usd_animation)
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(
            '#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1)\ndef Xform "World" {}\n'
        )
        # The participants that advance the scene, which setup suspends until sampling starts.
        simulated = ("usd_animation", "physics") if usd_animation else ("physics",)
        counts = dict.fromkeys(("viewer_control", *simulated, "renderer"), 0)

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
                for name in simulated:
                    simulation.suspend_participant(name)
                simulation.step(1)
                for _ in range(readiness_steps):
                    simulation.step(workload.period.time_at(1))
                workload._resume_physics()
                assert all(counts[name] == 1 for name in simulated), (usd_animation, counts)
                previous = counts.copy()
                for _ in range(12):
                    workload.run()
                    assert all(counts[name] - previous[name] == 1 for name in counts), (
                        usd_animation,
                        readiness_steps,
                        counts,
                        previous,
                    )
                    previous = counts.copy()
        finally:
            stage.close()


def main() -> None:
    """Run a small headless scene and check the completed benchmark's samples."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--renderer", choices=("lite.gl", "full.rtx", "lite.vk", "none"), required=True)
    parser.add_argument("--engine", choices=("physx", "newton"), default="physx")
    parser.add_argument(
        "--after-physx",
        action="store_true",
        help="Load OvPhysX in the benchmark process before it selects an engine.",
    )
    parser.add_argument(
        "--chase-camera", action="store_true", help="Run the benchmark with the scene's camera on the projectile."
    )
    parser.add_argument(
        "--kinematic-sphere", action="store_true", help="Run the benchmark with the scene's kinematic sphere."
    )
    parser.add_argument(
        "--usd-animation", action="store_true", help="Run the benchmark with the scene's USD animation playing."
    )
    args = parser.parse_args()
    # With Newton selected, preloading OvPhysX leaves both engines registered when the benchmark selects its own.
    preload = (
        "import runpy, sys; import isaacsim.physics_engines.physx; "
        "sys.argv = sys.argv[1:]; runpy.run_path(sys.argv[0], run_name='__main__')"
    )
    launcher = [sys.executable, "-c", preload] if args.after_physx else [sys.executable]
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "result.json"
        subprocess.run(
            [
                *launcher,
                str(Path(__file__).with_name("main.py")),
                "--renderer",
                args.renderer,
                "--engine",
                args.engine,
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
                str(WARMUP_FRAMES),
                "--num-frames",
                "3",
                "--output",
                str(output),
                # The collector shows which participants ran.
                *(["--capture-collector"] if args.renderer == "none" else []),
                *(["--chase-camera"] if args.chase_camera else []),
                *(["--kinematic-sphere"] if args.kinematic_sphere else []),
                *(["--usd-animation"] if args.usd_animation else []),
            ],
            check=True,
        )
        result = json.loads(output.read_text())
        if args.renderer == "none":
            (capture,) = Path(directory).glob("result.*.collector.json")
            seen = {series["name"]: series["seen"] for series in json.loads(capture.read_text())["run"]["series"]}
            # No renderer ran. With PhysX, the collector also shows that physics stepped; Newton's Python scopes do
            # not reach this collector, and the result's projectile validation shows that physics moved the scene.
            if args.engine == "physx":
                assert seen.get("scope.OvPhysxAdapter._doSimulate.duration_ms", 0) > 0, seen
            assert not any(name.startswith("scope.Renderer.") and count for name, count in seen.items()), seen

    assert result["schema"] == "isaacsim.performance.benchmarking.result.v3"
    assert result["status"]["valid"], result["status"]["errors"]
    suffix = ".no_renderer" if args.renderer == "none" else ""
    assert result["benchmark"]["id"] == f"benchmarks.viewer.pyramid{suffix}", result["benchmark"]["id"]
    parameters = result["benchmark"]["parameters"]
    for name, expected in {
        "renderer": args.renderer,
        "engine": args.engine,
        "physics_device": "cpu",
        "layers": 14,
        "width": 160,
        "height": 120,
        "headless": True,
        "uncapped": True,
        "chase_camera": args.chase_camera,
        "kinematic_sphere": args.kinematic_sphere,
        "usd_animation": args.usd_animation,
        "time_step": 1.0 / 60.0,
    }.items():
        assert parameters[name] == expected, (name, parameters[name])
    metrics = result["metrics"]
    assert len(metrics["duration_ms"]["samples"]) == 3
    assert [sample["value"] for sample in metrics["simulated_time_s"]["samples"]] == [1.0 / 60.0] * 3
    assert len(metrics["process_cpu_time_s"]["samples"]) == 3
    if args.renderer == "none":
        check_validation_requires_hit(launcher, args.engine)
    check_scene_options()
    check_sample_cadence()
    check_pacing()
    print("Viewer benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
