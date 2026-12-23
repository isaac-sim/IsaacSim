# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark sim_viewer's pyramid scene with PhysX in a second process, physics.py, that joins this simulation."""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import threading
import time
from contextlib import ExitStack, closing
from pathlib import Path

import numpy as np
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.common.exceptions import StatusError
from isaacsim.common.frames import frame_attribute
from isaacsim.context.local import make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.simulation import Period, RationalRate, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports.adapters import CameraNavigation, RenderProductSource, Viewport
from scene import (
    ANIMATED_PATH,
    ANIMATED_START_X,
    BLOCK_PATHS,
    HEIGHT,
    LAYERS,
    POSITIONS,
    PRODUCT_PATH,
    PROJECTILE_PATH,
    RENDER_VAR_PATHS,
    SIMULATION_ID,
    VIEWER_CAMERA_PATH,
    VIEWER_COLOR_PATH,
    VIEWER_PRODUCT_PATH,
    WIDTH,
    scene_root_layer,
)

#: A block hit by the projectile moves farther than settling does.
HIT_DISTANCE = 0.25


class Workload:
    """Complete one scheduled step of sim_viewer's pyramid scene with physics in its own process.

    A step runs viewer control, the physics process's activation and a rendered frame. The scene's USD animation does
    not play: the physics process would not receive the animated sphere's pose, so the sphere, when kept, stays at
    its authored start.

    Both processes open ``pyramid.usda`` from the sim_viewer host unmodified; the options override it on a root
    layer. By default the camera on the projectile, its product and the kinematic animated sphere are deactivated,
    and a fixed camera like develop's code-built scene had renders the frame. Without a renderer, a step runs physics
    alone: no camera, renderer, viewport or viewer is made.

    Args:
        renderer: OpenGL or OVRTX backend, or ``"none"`` for physics alone.
        physics_device: GPU dynamics, as the file authors, or CPU dynamics with the CPU broadphase.
        hierarchy_computation_model: How the physics participant derives world transforms: ``"auto"``, ``"cpu"`` or
            ``"gpu"``.
        layers: Number of square layers in the pyramid; only the file's 14 is accepted.
        width: Render width in pixels; the file authors 1280.
        height: Render height in pixels; the file authors 720.
        headless: Omit the Electron window and publish CPU pixels for validation.
        uncapped: Skip wall pacing while retaining the simulated timestep.
        chase_camera: Render the file's product from the camera on the projectile instead of the fixed camera.
        kinematic_sphere: Keep the file's kinematic animated sphere, at its authored start.
        view_timeout: Desktop readiness deadline, in seconds.
        time_step: Simulated seconds per completed step.
    """

    def __init__(
        self,
        renderer: str = "lite.gl",
        physics_device: str = "gpu",
        hierarchy_computation_model: str = "auto",
        layers: int = LAYERS,
        width: int = WIDTH,
        height: int = HEIGHT,
        headless: bool = False,
        uncapped: bool = False,
        chase_camera: bool = False,
        kinematic_sphere: bool = False,
        view_timeout: float = 180.0,
        time_step: float = 1.0 / 60.0,
    ) -> None:
        if layers != LAYERS:
            raise ValueError(f"The pyramid scene has {LAYERS} layers; {layers} cannot apply to it")
        self.renderer_name = renderer
        self.physics_device = physics_device
        self.hierarchy_computation_model = hierarchy_computation_model
        self.width, self.height = width, height
        self.headless, self.uncapped = headless, uncapped
        self.chase_camera, self.kinematic_sphere = chase_camera, kinematic_sphere
        # The rendered product and the RenderVars it could hold; only LdrColor may receive frames.
        if chase_camera:
            self.product_path, self.render_var_paths = PRODUCT_PATH, RENDER_VAR_PATHS
        else:
            self.product_path, self.render_var_paths = VIEWER_PRODUCT_PATH, [VIEWER_COLOR_PATH]
        self.view_timeout, self.time_step = view_timeout, time_step
        self.rate = RationalRate.from_hz(1.0 / time_step)
        self.period = Period(self.rate)
        self.resources = ExitStack()
        self.frames = 0
        self.viewer: Viewer | None = None

    def setup(self) -> None:
        """Open the scene, attach participants, and wait for the initial visible frame.

        Raises:
            FileNotFoundError: The sim_viewer host dependency, or its pyramid scene, is missing.
            RuntimeError: The viewer closes before becoming ready.
        """
        rendering = self.renderer_name != "none"
        # Import before stage creation so the selected renderer's schemas are registered.
        if rendering:
            from isaacsim.rendering.manager import RendererConfig, make_renderer

        if self.renderer_name == "lite.gl":
            from isaacsim.rendering.lite.gl import RENDERER_ID
            from isaacsim.rendering.lite.gl import GlConfig as ProviderConfig
        elif self.renderer_name == "full.rtx":
            from isaacsim.rendering.full.rtx import RENDERER_ID
            from isaacsim.rendering.full.rtx import RtxConfig as ProviderConfig

        context = self.resources.enter_context(closing(make_local_context()))
        self.context = context
        layer = scene_root_layer(self.physics_device, self.width, self.height, self.chase_camera, self.kinematic_sphere)
        context.create_from_string(layer.ExportToString())
        if rendering and not self.chase_camera:
            camera = CameraSensor.define(context, VIEWER_CAMERA_PATH, provider=RENDERER_ID)
            camera.get_render_products().set_resolutions([self.width, self.height])
            # A wide lens, about 60 degrees across, so the scene fits in view from the navigation eye.
            camera.get_cameras().set_focal_lengths([1.8147562])
        context.finalize()

        if rendering:
            config = RendererConfig()
            config.rate = self.rate
            config.render_products = [self.product_path]
            config.provider_config = ProviderConfig()
            if self.renderer_name == "lite.gl":
                config.gpu_presentation = not self.headless
                config.cpu_readback = self.headless
            renderer = self.resources.enter_context(closing(make_renderer(config)))
        # Renderer startup can compile shaders for minutes, so every run allows a long startup.
        self.simulation = self.resources.enter_context(
            make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        )
        self.simulation.create()
        if rendering:
            # The fixed camera looks at the pyramid from develop's navigation eye. The chase camera has no
            # navigation: the viewer shows the product's camera, which rides on the projectile, as authored.
            navigation = (
                None
                if self.chase_camera
                else CameraNavigation(path=VIEWER_CAMERA_PATH, eye=(12, -18, 10), target=(0, 0, LAYERS * 0.15))
            )
            self.viewport = self.resources.enter_context(
                Viewport(RenderProductSource(context, self.product_path), navigation=navigation)
            )
            self.viewer = self.resources.enter_context(
                Viewer(
                    self.viewport,
                    ViewerConfig(title="Pyramid viewer benchmark", desktop=not self.headless, rate=self.rate),
                )
            )
            self.simulation.attach_participant(
                "viewer_control", self.viewer.control, position=POSITIONS["viewer_control"]
            )
        # Physics joins from its own process; its initialization activation publishes its initial state.
        self.simulation.attach_participant("physics", position=POSITIONS["physics"], initialization=True)
        if rendering:
            self.simulation.attach_participant("renderer", renderer, position=POSITIONS["renderer"])
        self._serve_physics()
        self.simulation.suspend_participant("physics")
        self.simulation.step(1)
        if (
            rendering
            and not self.headless
            and not self.viewer.wait_until_ready(self.simulation, timeout=self.view_timeout)
        ):
            raise RuntimeError("Viewer closed before becoming ready")
        self._resume_physics()
        self.initial_capture = self.viewport.read_capture_id() if rendering else 0
        self.initial_time = self.simulation.current_time
        self.initial_projectile = self._positions([PROJECTILE_PATH])
        self.initial_blocks = self._positions(BLOCK_PATHS)
        self.next_sample = time.perf_counter()

    def _physics_arguments(self) -> list[str]:
        """List the physics process's options, which make it open the same scene as this process.

        Returns:
            The command-line options of ``physics.py`` after its address.
        """
        return [
            "--physics-device",
            self.physics_device,
            "--hierarchy-computation-model",
            self.hierarchy_computation_model,
            *(["--chase-camera"] if self.chase_camera else []),
            *(["--kinematic-sphere"] if self.kinematic_sphere else []),
            "--time-step",
            repr(self.time_step),
        ]

    def _serve_physics(self) -> None:
        """Serve the physics participant, start its process, and fail the run if that process exits early."""
        from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
        from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(
            SIMULATION_ID,
            [listener],
            bind_participant=self.simulation.endpoint_binder(self.rate),
        )
        self.resources.enter_context(SimulationServer.start(self.simulation, self.context, config))
        command = [
            sys.executable,
            str(Path(__file__).with_name("physics.py")),
            f"127.0.0.1:{listener.port}",
            *self._physics_arguments(),
        ]
        process = subprocess.Popen(command)

        def watch() -> None:
            if process.wait() != 0:
                self.simulation.fail("The physics process failed")

        watcher = threading.Thread(target=watch, name="watch-physics")
        watcher.start()

        def finish() -> None:
            # Stopping the run ends the physics process's part; it then exits.
            self.simulation.stop()
            watcher.join(timeout=60.0)
            if watcher.is_alive():
                process.kill()
                watcher.join()
            if process.returncode != 0:
                raise RuntimeError(f"The physics process exited with code {process.returncode}")

        self.resources.callback(finish)

    def _positions(self, paths: list[str]) -> np.ndarray:
        """Read world positions through the context, from the poses the physics process publishes.

        Args:
            paths: Prim paths to read.

        Returns:
            One row of X, Y and Z per path.
        """
        matrices = self.context.read(paths, "omni:fabric:worldMatrix").numpy().reshape(len(paths), 16)
        return matrices[:, 12:15].copy()

    def _resume_physics(self) -> None:
        """Align physics time zero with the existing render cadence, if any, before sampling."""
        # A complete rational cycle has an integer duration: three frames / 50 ms at 60 Hz.
        # Step targets are inclusive; resume one nanosecond before the shared activation.
        numerator_ns = 1_000_000_000 * self.rate.denominator
        cycle_ns = numerator_ns // math.gcd(self.rate.numerator, numerator_ns)
        anchor = (self.simulation.current_time // cycle_ns + 1) * cycle_ns
        padding = anchor - 1 - self.simulation.current_time
        if padding:
            self.simulation.step(padding)
        self.simulation.resume_participant("physics")
        self.simulation.step(1)

    def prepare_sample(self) -> None:
        """Apply wall pacing outside the framework's sample stopwatch.

        Raises:
            RuntimeError: The viewer has closed.
        """
        if self.viewer is not None and not self.viewer.alive:
            raise RuntimeError("Viewer closed before the benchmark completed")
        if not self.uncapped:
            time.sleep(max(0.0, self.next_sample - time.perf_counter()))
            self.next_sample = time.perf_counter() + self.time_step

    def run(self) -> None:
        """Wait for physics and renderer publication, including scheduled viewer control, or for physics alone."""
        interval = self.period.time_at(self.frames + 1) - self.period.time_at(self.frames)
        self.simulation.step(interval)
        self.frames += 1

    def _produced_outputs(self) -> list[str]:
        """List the product's RenderVars that hold a published frame.

        Returns:
            The paths of the RenderVars a renderer published a frame to, in the product's order.
        """
        produced = []
        for path in self.render_var_paths:
            try:
                self.context.read(path, frame_attribute(self.product_path))
            except StatusError:
                # A RenderVar the renderer never published to has no frame attribute.
                continue
            produced.append(path)
        return produced

    def validate(self) -> bool:
        """Verify advancing render output, a projectile that moved and hit the pyramid, and a still kept sphere.

        Does not render again.

        Returns:
            Whether rendering, when selected, advanced and produced only LdrColor, physics advanced through the
            expected interval, the projectile knocked a block farther than settling moves one, and the kept animated
            sphere stayed at its authored start.
        """
        projectile = self._positions([PROJECTILE_PATH])
        blocks = self._positions(BLOCK_PATHS)
        # A deactivated sphere has no pose to check.
        sphere_still = True
        if self.kinematic_sphere:
            # Without the animation the sphere keeps its authored translation and the pose physics gives it.
            animated = (
                self.context.read([ANIMATED_PATH], "xformOp:translate").numpy().reshape(3)[0],
                self._positions([ANIMATED_PATH])[0, 0],
            )
            sphere_still = all(abs(x - ANIMATED_START_X) < 1e-6 for x in animated)
        # Rendering advanced, and only RGB (LdrColor) was produced.
        rendered = self.viewer is None or (
            self.viewport.read_capture_id() > self.initial_capture > 0
            and self.viewer.alive
            and self._produced_outputs() == [self.render_var_paths[0]]
        )
        return bool(
            self.frames > 0
            and self.simulation.current_time - self.initial_time == self.period.time_at(self.frames)
            and rendered
            and np.isfinite(projectile).all()
            and np.isfinite(blocks).all()
            and not np.array_equal(projectile, self.initial_projectile)
            and np.linalg.norm(blocks - self.initial_blocks, axis=1).max() > HIT_DISTANCE
            and sphere_still
        )

    def teardown(self) -> None:
        """Close viewer connections before simulation participants and their stage."""
        self.resources.close()


def main() -> None:
    """Run one standard workflow benchmark and reject incomplete results.

    Raises:
        RuntimeError: The benchmark result reports an invalid status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output")
    parser.add_argument(
        "--renderer",
        choices=("lite.gl", "full.rtx", "none"),
        default="lite.gl",
        help="Renderer backend, or none for physics alone, without a renderer or viewer.",
    )
    parser.add_argument(
        "--physics-device",
        choices=("cpu", "gpu"),
        default="gpu",
        help="GPU dynamics and broadphase, as the scene authors, or CPU dynamics with the MBP broadphase.",
    )
    parser.add_argument("--hierarchy-computation-model", choices=("auto", "cpu", "gpu"), default="auto")
    parser.add_argument(
        "--layers", type=int, default=LAYERS, help=f"Pyramid layers; the scene file has {LAYERS}, the only value."
    )
    parser.add_argument("--width", type=int, default=WIDTH, help=f"Render width; the scene authors {WIDTH}.")
    parser.add_argument("--height", type=int, default=HEIGHT, help=f"Render height; the scene authors {HEIGHT}.")
    parser.add_argument("--headless", action="store_true", help="Render CPU images without opening Electron.")
    parser.add_argument(
        "--uncapped", action="store_true", help="Disable wall pacing; keep the 60 Hz simulated timestep."
    )
    parser.add_argument("--chase-camera", action="store_true", help="Render from the camera on the projectile.")
    parser.add_argument(
        "--kinematic-sphere",
        action="store_true",
        help="Keep the scene's kinematic animated sphere, which stays at its start; off by default.",
    )
    parser.add_argument("--view-timeout", type=float, default=180.0)
    parser.add_argument("--warmup-frames", type=int, default=60)
    parser.add_argument("--num-frames", type=int, default=480)
    parser.add_argument("--capture-collector", action="store_true")
    args = parser.parse_args()
    if args.layers != LAYERS:
        parser.error(f"--layers: the pyramid scene file has {LAYERS} layers, which cannot change")
    if min(args.width, args.height, args.num_frames) <= 0 or args.warmup_frames < 0:
        parser.error("--width, --height and --num-frames must be positive; --warmup-frames must be nonnegative")
    if not math.isfinite(args.view_timeout) or args.view_timeout <= 0:
        parser.error("--view-timeout must be finite and positive")
    parameters = vars(args).copy()
    for name in ("output", "warmup_frames", "num_frames", "capture_collector"):
        del parameters[name]
    # Physics alone is not comparable with a rendered run, so it has its own result ID.
    identifier = "benchmarks.viewer.pyramid_multiprocess"
    if args.renderer == "none":
        identifier += ".no_renderer"
    workload = benchmark.workflow(
        identifier,
        metrics=("simulation", "process", "gpu"),
        resources=("cpu", "gpu"),
        simulated_time="time_step",
        warmup_frames=args.warmup_frames,
        measured_frames=args.num_frames,
        completion="synchronous",
    )(Workload)
    result = benchmark.run(
        workload, parameters=parameters, output=args.output, capture_collector=args.capture_collector
    )
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
