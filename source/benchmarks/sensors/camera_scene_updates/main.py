# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Measure what one camera costs while physics moves bodies, through the sensor or the renderer participant."""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import tempfile
from collections import Counter
from collections.abc import Iterator
from contextlib import ExitStack, closing, contextmanager
from pathlib import Path
from typing import Any

from isaacsim.performance.benchmarking import benchmark

BENCHMARK_ID = "benchmarks.sensors.camera_scene_updates"
CAMERA_PATH = "/World/Camera"
PRODUCT_PATH = "/Render/CameraProduct"
VAR_PATH = f"{PRODUCT_PATH}/LdrColor"
# Renderer startup and the first render compile shaders, which takes minutes against a cold cache.
TIMEOUT_NS = 420_000_000_000
# Written to standard error when measurement starts, so the scene update log can drop warmup decisions.
MEASUREMENT_MARKER = "CAMERA_SCENE_UPDATES measurement-start"
BODY_SPACING = 0.6


class Workload:
    """Step physics at its rate and render one camera at a lower rate, through the selected camera path.

    One sample advances the simulation by one camera period: ``camera_divisor`` physics activations, the last of
    which shares its time with the camera activation. The ``frame_update`` region measures only that shared time,
    physics first, then the camera; ``between_frames`` measures the physics activations before it. With
    ``camera_path="none"``, ``frame_update`` is one physics activation, the reference to subtract.

    Args:
        camera_path: ``"sensor-participant"``, ``"renderer-participant"`` or ``"none"``.
        renderer: Renderer library of the camera: ``"lite.gl"``, ``"lite.vk"`` or ``"full.rtx"``.
        bodies: Number of rigid bodies that spin in place, so physics writes each one's pose at every step.
        static_prims: Number of static cubes that no physics touches, which sets the size of a full scene read.
        body_visuals: ``"child"`` gives each body a child cube, as robot links carry their meshes; ``"self"`` makes
            each body a cube.
        physics_rate_hz: Physics activations per second.
        camera_divisor: Physics activations per camera frame.
        width: Render width in pixels.
        height: Render height in pixels.
        scene_update_log: Whether the run records the renderer's scene update decisions, which slows it down.
    """

    #: Camera frames before measurement starts, where the scene update log begins.
    warmup_frames = 0

    def __init__(
        self,
        camera_path: str = "sensor-participant",
        renderer: str = "lite.gl",
        bodies: int = 64,
        static_prims: int = 2000,
        body_visuals: str = "child",
        physics_rate_hz: int = 60,
        camera_divisor: int = 2,
        width: int = 640,
        height: int = 480,
        scene_update_log: bool = False,
    ) -> None:
        self.camera_path = camera_path
        self.renderer_name = renderer
        self.bodies = bodies
        self.static_prims = static_prims
        self.body_visuals = body_visuals
        self.physics_rate_hz = physics_rate_hz
        self.camera_divisor = camera_divisor
        self.width, self.height = width, height
        self.resources = ExitStack()
        # The renderer's ID, which keys the sensor participant's provider and which the camera's product names.
        self.provider_token: str | None = None
        self.context: Any = None
        self.simulation: Any = None
        self.camera_period: Any = None
        self.frames = 0
        self.last_frame: int | None = None
        self.body_paths: list[str] = []
        self.body_poses: Any = None

    def setup(self) -> None:
        """Author the scene, attach physics and the camera, and complete the activation at time zero.

        Raises:
            RuntimeError: The physics engine is unavailable.
        """
        from isaacsim.common.interfaces import Period, RationalRate
        from isaacsim.context.local import make_local_context
        from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
        from isaacsim.simulation import make_simulation

        import isaacsim.physics_engines.physx  # noqa: F401  # isort: skip

        # Import the camera's renderer library before the stage exists, so its schemas are registered.
        provider_config: Any = None
        if self.camera_path != "none":
            if self.renderer_name == "lite.gl":
                from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig

                provider_config = GlConfig()
            elif self.renderer_name == "lite.vk":
                from isaacsim.rendering.lite.vk import RENDERER_ID, VkConfig

                provider_config = VkConfig()
            else:
                from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig

                provider_config = RtxConfig()
            self.provider_token = RENDERER_ID
        camera_rate = RationalRate(self.physics_rate_hz, self.camera_divisor)
        self.camera_period = Period(camera_rate)

        physics_config = PhysicsConfig()
        physics_config.rate = RationalRate(self.physics_rate_hz, 1)
        physics = self.resources.enter_context(closing(make_physics(physics_config)))
        if not PhysicsManager.get_instance().switch_physics_engine("physx"):
            raise RuntimeError("OvPhysX is unavailable")
        context = self.context = self.resources.enter_context(closing(make_local_context()))
        body_paths = _author_scene(self, context, camera_rate)
        context.finalize()

        camera = None
        if self.camera_path == "sensor-participant":
            from isaacsim.sensors.participant import make_participant
            from isaacsim.sensors.rendered import make_render_provider

            camera = make_participant(
                context=context,
                rate=camera_rate,
                name=f"{BENCHMARK_ID}.camera",
                providers={self.provider_token: make_render_provider(provider_config)},
            )
        elif self.camera_path == "renderer-participant":
            from isaacsim.rendering.manager import RendererConfig, make_renderer

            config = RendererConfig()
            config.rate = camera_rate
            config.render_products = [PRODUCT_PATH]
            config.provider_config = provider_config
            # Publish host pixels, as the sensor participant does.
            config.cpu_readback = True
            camera = self.resources.enter_context(closing(make_renderer(config)))
        self.simulation = self.resources.enter_context(
            make_simulation(context.stage_id, startup_timeout_ns=TIMEOUT_NS, activation_timeout_ns=TIMEOUT_NS)
        )
        self.simulation.create()
        self.simulation.attach_participant("physics", physics, position=1)
        if camera is not None:
            self.simulation.attach_participant("camera", camera, position=2)
        # The activation at time zero renders nothing: no simulation time has elapsed.
        self.simulation.step(1)
        self.body_paths = body_paths

    def prepare_sample(self) -> None:
        """Check the previous camera period outside the sample stopwatch, and mark the start of measurement.

        Raises:
            RuntimeError: The period's camera frame is invalid, is not new, or was rendered at another time, or a body
                kept its pose through the period.
            StatusError: The camera frame or the body poses cannot be read.
        """
        self._check_frame()
        self._check_motion()
        if self.frames == self.warmup_frames and os.environ.get("OVR_PROFILE_NATIVE_PHASES") == "1":
            os.write(2, f"{MEASUREMENT_MARKER}\n".encode())

    def run(self) -> None:
        """Advance the simulation by one camera period."""
        target = self.camera_period.time_at(self.frames + 1)
        with benchmark.measure("between_frames"):
            self.simulation.step_to(target - 1)
        with benchmark.measure("frame_update"):
            self.simulation.step_to(target)
        self.frames += 1

    def _check_frame(self) -> None:
        """Check that the camera's newest frame is a new one, rendered at the last camera period's time.

        Raises:
            RuntimeError: The frame is invalid or failed, is not new, or was rendered at another time.
        """
        # The activation at time zero rendered nothing.
        if self.camera_path == "none" or self.frames == 0:
            return
        expected_ns = self.camera_period.time_at(self.frames)
        if self.camera_path == "sensor-participant":
            from isaacsim.sensors.outputs import read_output_frames

            frame = read_output_frames(self.context, [VAR_PATH], []).frames[0]
            if not frame.valid:
                raise RuntimeError(f"The camera frame is {frame.status.name.lower()}")
            identity, rendered_ns = frame.frame_id, frame.end_time
            if self.last_frame is not None and identity != self.last_frame + 1:
                raise RuntimeError(f"The camera published {identity - self.last_frame} frames in one camera period")
        else:
            from isaacsim.common.frames import decode_frame_metadata, frame_attribute

            # A failed render publishes its ordinal and time too, with a nonempty error.
            metadata, _, error, _ = self.context.read(VAR_PATH, frame_attribute(PRODUCT_PATH))
            message = error.numpy().tobytes().decode(errors="replace")
            if message:
                raise RuntimeError(f"The camera frame failed: {message}")
            decoded = decode_frame_metadata(metadata)
            identity, rendered_ns = decoded.output_ordinal, decoded.time
            if self.last_frame is not None and identity == self.last_frame:
                raise RuntimeError(f"The camera published no frame at camera frame {self.frames}")
        if rendered_ns != expected_ns:
            raise RuntimeError(f"The camera's newest frame is from {rendered_ns} ns, not {expected_ns} ns")
        self.last_frame = identity

    def _check_motion(self) -> None:
        """Check that physics moved every body in the last camera period; the first call reads the initial poses.

        Raises:
            RuntimeError: A body kept its world pose through the last camera period.
        """
        import numpy as np

        # The poses physics published at the completed time; an untimed context read would ask the engine instead.
        poses = self.context.read(self.body_paths, "rigid-body:transforms", time=self.simulation.current_time).numpy()
        if self.body_poses is not None:
            still = int(np.all(poses == self.body_poses, axis=1).sum())
            if still:
                raise RuntimeError(
                    f"{still} of {self.bodies} bodies kept their pose through camera frame {self.frames}"
                )
        self.body_poses = poses

    def validate(self) -> bool:
        """Check the last camera period and that the simulation advanced by whole camera periods.

        Returns:
            Whether the run advanced at least one camera period and the simulation is at the last camera frame's time.

        Raises:
            RuntimeError: The last camera frame is invalid, is not new, or was rendered at another time, or a body kept
                its pose through the last camera period.
            StatusError: The camera frame or the body poses cannot be read.
        """
        self._check_frame()
        self._check_motion()
        return bool(self.frames > 0 and self.simulation.current_time == self.camera_period.time_at(self.frames))

    def teardown(self) -> None:
        """Stop the simulation, then release the camera, the stage and physics."""
        self.resources.close()


def _author_scene(workload: Workload, context: Any, camera_rate: Any) -> list[str]:
    """Author spinning bodies, static cubes, lights and the camera.

    Gravity, angular damping and sleeping are off and the bodies are spaced apart, so they spin in place at a constant
    rate and never come to rest: physics writes every body's pose at every step for the whole run.

    Args:
        workload: The workload whose scene options apply.
        context: Local context in its authoring phase.
        camera_rate: The camera's frame rate.

    Returns:
        The prim paths of the rigid bodies.
    """
    import numpy as np
    from isaacsim.client.prims import Xform
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.lights import DistantLight, DomeLight
    from isaacsim.client.prims.physics import ColliderBody, RigidBody
    from isaacsim.client.prims.physics_scenes import PhysxScene
    from isaacsim.client.prims.sensors.rendered import CameraSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage

    context.create()
    stage = Stage(context)
    stage.define_prim("/World")
    stage.define_prim("/World/Bodies")
    GroundPlane.define(context, "/World/Ground", sizes=40.0)
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_gravities([0.0, 0.0, 0.0])
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")

    side = int(np.ceil(np.sqrt(workload.bodies)))
    offset = (side - 1) * BODY_SPACING / 2.0
    body_paths = [f"/World/Bodies/Body_{index:04d}" for index in range(workload.bodies)]
    positions = [
        ((index % side) * BODY_SPACING - offset, (index // side) * BODY_SPACING - offset, 1.0)
        for index in range(workload.bodies)
    ]
    if workload.body_visuals == "child":
        Xform.define(context, body_paths)
        visual_paths = [f"{path}/Visual" for path in body_paths]
        Cube.define(context, visual_paths, sizes=0.3, colors=[[0.3, 0.6, 0.9]])
        bodies = RigidBody.apply(context, body_paths)
        ColliderBody.apply(context, visual_paths)
    else:
        Cube.define(context, body_paths, sizes=0.3, colors=[[0.3, 0.6, 0.9]])
        bodies = RigidBody.apply(context, body_paths)
        ColliderBody.apply(context, body_paths)
    bodies.set_local_poses(translations=positions)
    # Degrees per second about a tilted axis, so every component of each orientation changes at every step.
    bodies.set_attribute_values(
        "physics:angularVelocity", np.tile(np.asarray([[90.0, 60.0, 30.0]], dtype=np.float32), (workload.bodies, 1))
    )
    # Without damping and sleeping, the spin neither slows nor stops; by default the bodies sleep after about a minute.
    zeros = np.zeros((workload.bodies, 1), dtype=np.float32)
    bodies.set_attribute_values("physxRigidBody:angularDamping", zeros)
    bodies.set_sleep_thresholds(zeros)

    if workload.static_prims:
        stage.define_prim("/World/Static")
        ring = np.arange(workload.static_prims)
        angles = ring * 2.399963  # Golden angle, for an even spread on a disc.
        radii = 6.0 + 6.0 * np.sqrt(ring / workload.static_prims)
        Cube.define(
            context,
            [f"/World/Static/Cube_{index:05d}" for index in range(workload.static_prims)],
            sizes=0.2,
            colors=[[0.6, 0.6, 0.6]],
        ).set_local_poses(
            translations=np.stack([radii * np.cos(angles), radii * np.sin(angles), np.full_like(radii, 0.1)], axis=1)
        )

    DomeLight.define(context, "/World/Dome").set_intensities([350.0])
    DistantLight.define(context, "/World/Key").set_intensities([3200.0])

    sensor = CameraSensor.define(
        context,
        CAMERA_PATH,
        product_paths=[PRODUCT_PATH],
        outputs=["LdrColor"],
        provider=workload.provider_token if workload.camera_path == "sensor-participant" else None,
    )
    sensor.set_frame_rates(camera_rate)
    camera = sensor.get_cameras()
    camera.set_focal_lengths([1.8])
    camera.set_local_poses(translations=[7.0, -7.0, 5.0], orientations=[0.5166, 0.2140, 0.3171, 0.7658])
    products = sensor.get_render_products()
    products.set_resolutions([workload.width, workload.height])
    return body_paths


def summarize_scene_updates(log: Path) -> dict[str, Any]:
    """Count the scene update decisions that OpenGL and Vulkan logged during measurement.

    Args:
        log: Standard error of the run, with ``OVR_PROFILE_NATIVE_PHASES=1``.

    Returns:
        Whether the measurement-start marker was found, and counts of each ``OVRSCENECHANGE`` mode, of applied and
        refused physics transform journals, and of each refusal reason. Without the marker, the counts include
        warmup. Empty counts mean that the renderer printed no decisions, as OVRTX does not.
    """
    text = log.read_text(errors="replace")
    marker_found = MEASUREMENT_MARKER in text
    text = text.split(MEASUREMENT_MARKER, 1)[-1]
    modes = Counter(re.findall(r"^OVRSCENECHANGE ordinal=\d+ mode=(\S+)", text, re.MULTILINE))
    journals = len(re.findall(r"^OVRJOURNAL ordinal=\d+ entries=", text, re.MULTILINE))
    refusal = r"^OVRJOURNAL ordinal=\d+ (?:fold-)?refused reason=(.*?)(?: changed=\d+)?$"
    refusals = Counter(reason.strip() for reason in re.findall(refusal, text, re.MULTILINE))
    return {
        "measurement_marker_found": marker_found,
        "modes": dict(modes),
        "journal_applied": journals,
        "journal_refusals": dict(refusals),
    }


def main() -> None:
    """Run the benchmark and reject an invalid result.

    Raises:
        RuntimeError: The result reports an invalid status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=None, help="Result JSON path.")
    parser.add_argument(
        "--camera-path",
        choices=("sensor-participant", "renderer-participant", "none"),
        default="sensor-participant",
        help="Participant that renders the camera; 'none' measures physics alone (default: sensor-participant).",
    )
    parser.add_argument("--renderer", choices=("lite.gl", "lite.vk", "full.rtx"), default="lite.gl")
    parser.add_argument("--bodies", type=int, default=64, help="Rigid bodies that spin in place (default: 64).")
    parser.add_argument(
        "--static-prims", type=int, default=2000, help="Static cubes that physics does not move (default: 2000)."
    )
    parser.add_argument(
        "--body-visuals",
        choices=("child", "self"),
        default="child",
        help="'child' gives each body a child cube, as robot links carry meshes; 'self' makes each body a cube.",
    )
    parser.add_argument("--physics-rate", type=int, default=60, help="Physics activations per second (default: 60).")
    parser.add_argument(
        "--camera-divisor", type=int, default=2, help="Physics activations per camera frame (default: 2)."
    )
    parser.add_argument("--resolution", nargs=2, type=int, default=[640, 480], metavar=("WIDTH", "HEIGHT"))
    parser.add_argument("--warmup-frames", type=int, default=10, help="Camera frames before measurement.")
    parser.add_argument("--measured-frames", type=int, default=120, help="Measured camera frames.")
    parser.add_argument(
        "--scene-update-log",
        action="store_true",
        help="Record OpenGL's and Vulkan's scene update decisions beside the result. Their diagnostics slow every "
        "frame, so do not compare the timings of such a run.",
    )
    parser.add_argument("--capture-collector", action="store_true")
    args = parser.parse_args()
    if min(args.bodies, args.physics_rate, args.camera_divisor, args.measured_frames, *args.resolution) <= 0:
        parser.error("bodies, rates, divisor, resolution and measured frames must be positive")
    if args.static_prims < 0 or args.warmup_frames < 0:
        parser.error("static prims and warmup frames must be nonnegative")

    output_dir = os.environ.get("ISAACSIM_BENCHMARK_OUTPUT_DIR") or Path(tempfile.gettempdir()) / "isaacsim-benchmarks"
    output = (args.output or Path(output_dir) / "camera_scene_updates.json").expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    parameters = {
        "camera_path": args.camera_path,
        "renderer": args.renderer,
        "bodies": args.bodies,
        "static_prims": args.static_prims,
        "body_visuals": args.body_visuals,
        "physics_rate_hz": args.physics_rate,
        "camera_divisor": args.camera_divisor,
        "width": args.resolution[0],
        "height": args.resolution[1],
        "scene_update_log": args.scene_update_log,
    }
    workload = benchmark.workflow(
        BENCHMARK_ID,
        component="sensors",
        metrics=("simulation", "process", "gpu"),
        resources=("cpu", "gpu"),
        simulated_time=args.camera_divisor / args.physics_rate,
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="synchronous",
    )(Workload)

    log = output.with_name(output.stem + "_scene_updates.log")
    Workload.warmup_frames = args.warmup_frames
    with ExitStack() as redirect:
        if args.scene_update_log:
            # The renderers read these once, at library load or first step; setup loads them after this.
            os.environ["OVR_PROFILE_NATIVE_PHASES"] = "1"
            os.environ["ISAACSIM_LITE_GL_PROFILE"] = "1"
            redirect.enter_context(_redirect_stderr(log))
        result = benchmark.run(workload, parameters=parameters, output=output, capture_collector=args.capture_collector)
    if args.scene_update_log:
        summary = summarize_scene_updates(log)
        # The result schema admits no other keys, so the summary has its own file beside the result.
        summary_path = output.with_name(output.stem + "_scene_updates.json")
        summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        print(f"Scene updates during measurement: {json.dumps(summary, sort_keys=True)}")
        if not summary["measurement_marker_found"]:
            print("The log has no measurement-start marker, so the counts include warmup.", file=sys.stderr)
        if not result["status"]["valid"]:
            # The run's native errors went to the log, not to the terminal.
            print("\n".join(log.read_text(errors="replace").splitlines()[-40:]), file=sys.stderr)
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


@contextmanager
def _redirect_stderr(path: Path) -> Iterator[None]:
    """Send the process's standard error, including native writes, to a file for the duration of a ``with`` block.

    If the block raises, the last lines of the file are printed to the restored standard error.

    Args:
        path: File that receives standard error; an existing file is replaced.

    Yields:
        Control while standard error goes to the file.
    """
    sys.stderr.flush()
    saved = os.dup(2)
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
    os.dup2(descriptor, 2)
    os.close(descriptor)
    failed = True
    try:
        yield
        failed = False
    finally:
        sys.stderr.flush()
        os.dup2(saved, 2)
        os.close(saved)
        if failed:
            print("\n".join(path.read_text(errors="replace").splitlines()[-40:]), file=sys.stderr)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
