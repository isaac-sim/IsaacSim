# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark scheduled physics and rendering of sim_viewer's pyramid scene with Electron presentation."""

from __future__ import annotations

import argparse
import importlib.util
import math
import time
from contextlib import ExitStack, closing
from pathlib import Path

import numpy as np
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.common.exceptions import StatusError
from isaacsim.common.frames import frame_attribute
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import make_scene_root_layer
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.simulation import Period, RationalRate, make_simulation
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports.adapters import CameraNavigation, RenderProductSource, Viewport
from pxr import Gf, Sdf

#: The render product the scene authors; its camera rides on the projectile. Only --chase-camera renders it.
PRODUCT_PATH = "/Render/Product"
#: The product's RenderVars, as the file orders them; the benchmarks render only the first, LdrColor.
RENDER_VAR_PATHS = [f"{PRODUCT_PATH}/{name}" for name in ("LdrColor", "DistanceToCameraSD", "DepthSD", "NormalSD")]
COLOR_PATH = RENDER_VAR_PATHS[0]
PROJECTILE_PATH = "/World/Projectile"
CHASE_CAMERA_PATH = f"{PROJECTILE_PATH}/Camera"
ANIMATED_PATH = "/World/AnimatedProjectile"
#: The fixed camera the benchmark defines by default, as develop's code-built scene did, and its LdrColor product.
VIEWER_CAMERA_PATH = "/Viewer/Camera"
VIEWER_PRODUCT_PATH = f"{VIEWER_CAMERA_PATH}/RenderProduct"
VIEWER_COLOR_PATH = f"{VIEWER_PRODUCT_PATH}/LdrColor"
#: The scene's square layers, its render resolution and the starting X of its animated sphere, as authored.
LAYERS = 14
WIDTH, HEIGHT = 1280, 720
ANIMATED_START_X = 10.0
#: Blocks are named by layer, row and column, from 1, with the widest layer first.
BLOCK_PATHS = [
    f"/World/Block_{layer}_{row}_{column}"
    for layer in range(1, LAYERS + 1)
    for row in range(1, LAYERS + 2 - layer)
    for column in range(1, LAYERS + 2 - layer)
]
#: A block hit by the projectile moves farther than settling does.
HIT_DISTANCE = 0.25
#: Participant positions in a step: viewer control first, then the animation, whose writes physics consumes in the
#: same step, then physics, then the frame.
POSITIONS = {"viewer_control": 1, "usd_animation": 2, "physics": 3, "renderer": 4}


def scene_path() -> Path:
    """Locate sim_viewer's pyramid scene in the declared ``applications.sim_viewer.host`` dependency.

    Returns:
        The scene file, which this benchmark opens without copying.

    Raises:
        FileNotFoundError: The host dependency is not importable or holds no pyramid scene.
    """
    # find_spec locates the host package without running it.
    spec = importlib.util.find_spec("sim_viewer")
    if spec is None or spec.origin is None:
        raise FileNotFoundError(
            "Missing applications.sim_viewer.host target dependency; prepare this benchmark with isaacsim-cli "
            "or follow the manual setup in README.md"
        )
    scene = Path(spec.origin).resolve().parent.parent / "scenes" / "pyramid.usda"
    if not scene.is_file():
        raise FileNotFoundError(f"The sim_viewer host has no pyramid scene: {scene}")
    return scene


def scene_root_layer(
    physics_device: str, width: int, height: int, chase_camera: bool = False, kinematic_sphere: bool = False
) -> Sdf.Layer:
    """Make a root layer over the scene file, with overrides for the options that differ from the file.

    Args:
        physics_device: ``"cpu"`` overrides the file's GPU dynamics and broadphase.
        width: Render width in pixels, overriding the chase product's resolution when it differs.
        height: Render height in pixels, overriding the chase product's resolution when it differs.
        chase_camera: Keep the file's product and the camera on the projectile; otherwise both are deactivated.
        kinematic_sphere: Keep the file's kinematic animated sphere; otherwise it is deactivated.

    Returns:
        An anonymous layer that sublayers the unmodified scene and holds only the overrides. With the chase camera,
        the product's ordered RenderVars always list LdrColor alone.
    """
    layer = make_scene_root_layer(scene_path())
    if not kinematic_sphere:
        Sdf.CreatePrimInLayer(layer, ANIMATED_PATH).active = False
    if not chase_camera:
        # The benchmark renders from its fixed camera instead.
        Sdf.CreatePrimInLayer(layer, CHASE_CAMERA_PATH).active = False
        Sdf.CreatePrimInLayer(layer, PRODUCT_PATH).active = False
    if physics_device == "cpu":
        physics_scene = Sdf.CreatePrimInLayer(layer, "/World/PhysicsScene")
        Sdf.AttributeSpec(physics_scene, "physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).default = False
        broadphase = Sdf.AttributeSpec(
            physics_scene, "physxScene:broadphaseType", Sdf.ValueTypeNames.Token, Sdf.VariabilityUniform
        )
        broadphase.default = "MBP"
    if not chase_camera:
        return layer
    # The benchmarks render RGB only: the product orders LdrColor alone, so no renderer makes the other outputs.
    product = Sdf.CreatePrimInLayer(layer, PRODUCT_PATH)
    ordered_vars = Sdf.RelationshipSpec(product, "orderedVars", custom=True)
    ordered_vars.targetPathList.explicitItems = [Sdf.Path(COLOR_PATH)]
    if (width, height) != (WIDTH, HEIGHT):
        resolution = Sdf.AttributeSpec(product, "resolution", Sdf.ValueTypeNames.Int2)
        resolution.custom = True
        resolution.default = Gf.Vec2i(width, height)
    return layer


class Workload:
    """Complete one scheduled step of sim_viewer's pyramid scene with viewer control, physics and a frame.

    The scene is ``pyramid.usda`` from the sim_viewer host, opened unmodified; the options override it on a root
    layer. By default the camera on the projectile, its product and the kinematic animated sphere are deactivated,
    and a fixed camera like develop's code-built scene had renders the frame. Without a renderer, a step runs physics,
    and the animation when selected, alone: no camera, renderer, viewport or viewer is made.

    Args:
        renderer: OpenGL, OVRTX or Vulkan backend, or ``"none"`` for physics alone.
        engine: Physics engine, either ``"physx"`` or ``"newton"``.
        physics_device: GPU dynamics, as the file authors, or CPU dynamics with the CPU broadphase.
        hierarchy_computation_model: How the physics participant derives world transforms: ``"auto"``, ``"cpu"`` or
            ``"gpu"``.
        layers: Number of square layers in the pyramid; only the file's 14 is accepted.
        width: Render width in pixels; the file authors 1280.
        height: Render height in pixels; the file authors 720.
        headless: Omit the Electron window and publish CPU pixels for validation.
        uncapped: Skip wall pacing while retaining the simulated timestep.
        chase_camera: Render the file's product from the camera on the projectile instead of the fixed camera.
        kinematic_sphere: Keep the file's kinematic animated sphere.
        usd_animation: Play the file's USD animation, as sim_viewer does, which moves the animated sphere; requires
            ``kinematic_sphere``. Otherwise the sphere, when kept, stays at its authored start pose.
        view_timeout: Desktop readiness deadline, in seconds.
        time_step: Simulated seconds per completed step.
    """

    def __init__(
        self,
        renderer: str = "lite.gl",
        engine: str = "physx",
        physics_device: str = "gpu",
        hierarchy_computation_model: str = "auto",
        layers: int = LAYERS,
        width: int = WIDTH,
        height: int = HEIGHT,
        headless: bool = False,
        uncapped: bool = False,
        chase_camera: bool = False,
        kinematic_sphere: bool = False,
        usd_animation: bool = False,
        view_timeout: float = 180.0,
        time_step: float = 1.0 / 60.0,
    ) -> None:
        if layers != LAYERS:
            raise ValueError(f"The pyramid scene has {LAYERS} layers; {layers} cannot apply to it")
        if usd_animation and not kinematic_sphere:
            raise ValueError("The USD animation moves the kinematic sphere, which is off; select both")
        self.renderer_name = renderer
        self.engine = engine
        self.physics_device = physics_device
        self.hierarchy_computation_model = hierarchy_computation_model
        self.width, self.height = width, height
        self.headless, self.uncapped = headless, uncapped
        self.chase_camera, self.kinematic_sphere = chase_camera, kinematic_sphere
        self.usd_animation = usd_animation
        # The rendered product and the RenderVars it could hold; only LdrColor may receive frames.
        if chase_camera:
            self.product_path, self.render_var_paths = PRODUCT_PATH, RENDER_VAR_PATHS
        else:
            self.product_path, self.render_var_paths = VIEWER_PRODUCT_PATH, [VIEWER_COLOR_PATH]
        # Participants that advance the scene; they are suspended together until sampling starts.
        self.simulated = ("usd_animation", "physics") if usd_animation else ("physics",)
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
            RuntimeError: The physics engine is unavailable or the viewer closes before becoming ready.
            ValueError: The physics engine is unknown.
        """
        rendering = self.renderer_name != "none"
        # Import before stage creation so the selected renderer's schemas are registered.
        if rendering:
            from isaacsim.rendering.manager import RendererConfig, make_renderer

        if self.renderer_name == "lite.gl":
            from isaacsim.rendering.lite.gl import RENDERER_ID
            from isaacsim.rendering.lite.gl import GlConfig as ProviderConfig
        elif self.renderer_name == "lite.vk":
            from isaacsim.rendering.lite.vk import RENDERER_ID
            from isaacsim.rendering.lite.vk import VkConfig as ProviderConfig
        elif self.renderer_name == "full.rtx":
            from isaacsim.rendering.full.rtx import RENDERER_ID
            from isaacsim.rendering.full.rtx import RtxConfig as ProviderConfig
        from isaacsim.usd.ovstage import UsdAnimationConfig, make_usd_animation

        physics_config = PhysicsConfig()
        physics_config.rate = self.rate
        physics_config.engine = self.engine
        physics_config.hierarchy_computation_model = self.hierarchy_computation_model
        if self.engine == "physx":
            import isaacsim.physics_engines.physx  # noqa: F401
        elif self.engine == "newton":
            from isaacsim.physics_engines.newton import NewtonConfig

            physics_config.engine_config = NewtonConfig(device="cuda:0" if self.physics_device == "gpu" else "cpu")
        else:
            raise ValueError(f"Unknown physics engine: {self.engine}")
        physics = self.resources.enter_context(closing(make_physics(physics_config)))
        # Another engine may already be loaded in this process, so select the one client queries use.
        if not PhysicsManager.get_instance().switch_physics_engine(self.engine):
            raise RuntimeError(f"The {self.engine} physics engine is unavailable.")
        context = self.resources.enter_context(closing(make_local_context()))
        layer = scene_root_layer(self.physics_device, self.width, self.height, self.chase_camera, self.kinematic_sphere)
        context.create_from_string(layer.ExportToString())
        if rendering and not self.chase_camera:
            camera = CameraSensor.define(context, VIEWER_CAMERA_PATH, provider=RENDERER_ID)
            camera.get_render_products().set_resolutions([self.width, self.height])
            # A wide lens, about 60 degrees across, so the scene fits in view from the navigation eye.
            camera.get_cameras().set_focal_lengths([1.8147562])
        context.finalize()
        self.context = context

        if rendering:
            config = RendererConfig()
            config.rate = self.rate
            config.render_products = [self.product_path]
            config.provider_config = ProviderConfig()
            if self.renderer_name == "lite.gl":
                config.gpu_presentation = not self.headless
                config.cpu_readback = self.headless
            renderer = self.resources.enter_context(closing(make_renderer(config)))
        # Renderer startup can compile shaders for minutes, so every run allows a long startup. Newton also compiles
        # its solver kernels during the first physics step, so only Newton runs need a longer activation limit.
        timeouts = {"activation_timeout_ns": 420_000_000_000} if self.engine == "newton" else {}
        self.simulation = self.resources.enter_context(
            make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000, **timeouts)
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
        if self.usd_animation:
            # As in sim_viewer, the scene's USD animation plays at the physics rate, before physics, from the file's
            # startTimeCode, and is suspended with physics.
            animation_config = UsdAnimationConfig()
            animation_config.rate = self.rate
            animation = make_usd_animation(animation_config)
            self.simulation.attach_participant("usd_animation", animation, position=POSITIONS["usd_animation"])
        self.simulation.attach_participant("physics", physics, position=POSITIONS["physics"])
        if rendering:
            self.simulation.attach_participant("renderer", renderer, position=POSITIONS["renderer"])
        for name in self.simulated:
            self.simulation.suspend_participant(name)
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
        for name in self.simulated:
            self.simulation.resume_participant(name)
        self.simulation.step(1)

    def _positions(self, paths: list[str]) -> np.ndarray:
        """Read world positions through the context, from the poses the participants publish.

        Args:
            paths: Prim paths to read.

        Returns:
            One row of X, Y and Z per path.
        """
        matrices = self.context.read(paths, "omni:fabric:worldMatrix").numpy().reshape(len(paths), 16)
        return matrices[:, 12:15].copy()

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
        """Verify advancing render output, the animation's state, and a projectile that moved and hit the pyramid.

        Does not render again.

        Returns:
            Whether rendering, when selected, advanced and produced only LdrColor, physics advanced through the
            expected interval, the projectile knocked a block farther than settling moves one, and the kept animated
            sphere moved with the animation and stayed at its authored start without it.
        """
        projectile = self._positions([PROJECTILE_PATH])
        blocks = self._positions(BLOCK_PATHS)
        # A deactivated sphere has no pose to check.
        animation_state = True
        if self.kinematic_sphere:
            # The animation participant writes the sphere's authored translation; PhysX then moves the kinematic body,
            # and its world pose follows. Newton does not drive the body from that translation, so only the authored
            # translation is checked with Newton.
            animated = [self.context.read([ANIMATED_PATH], "xformOp:translate").numpy().reshape(3)[0]]
            if self.engine == "physx":
                animated.append(self._positions([ANIMATED_PATH])[0, 0])
            # The animation moves the sphere along -X from its authored start; without it the sphere stays there.
            animation_state = all(
                x < ANIMATED_START_X if self.usd_animation else abs(x - ANIMATED_START_X) < 1e-6 for x in animated
            )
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
            and animation_state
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
        choices=("lite.gl", "full.rtx", "lite.vk", "none"),
        default="lite.gl",
        help="Renderer backend, or none for physics alone, with the animation when selected, and no viewer.",
    )
    parser.add_argument("--engine", choices=("physx", "newton"), default="physx")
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
        "--kinematic-sphere", action="store_true", help="Keep the scene's kinematic animated sphere; off by default."
    )
    parser.add_argument(
        "--usd-animation",
        action="store_true",
        help="Play the scene's USD animation, as sim_viewer does, which moves the sphere; requires --kinematic-sphere.",
    )
    parser.add_argument("--view-timeout", type=float, default=180.0)
    parser.add_argument("--warmup-frames", type=int, default=60)
    parser.add_argument("--num-frames", type=int, default=480)
    parser.add_argument("--capture-collector", action="store_true")
    args = parser.parse_args()
    if args.layers != LAYERS:
        parser.error(f"--layers: the pyramid scene file has {LAYERS} layers, which cannot change")
    if args.usd_animation and not args.kinematic_sphere:
        parser.error("--usd-animation moves the kinematic sphere and requires --kinematic-sphere")
    if min(args.width, args.height, args.num_frames) <= 0 or args.warmup_frames < 0:
        parser.error("--width, --height and --num-frames must be positive; --warmup-frames must be nonnegative")
    if not math.isfinite(args.view_timeout) or args.view_timeout <= 0:
        parser.error("--view-timeout must be finite and positive")
    if args.renderer == "lite.vk" and importlib.util.find_spec("isaacsim.rendering.lite.vk") is None:
        parser.error(
            "Vulkan is not installed; Linux x86-64, Linux aarch64 and Windows x86-64 library builds provide it "
            "unless configured without it"
        )
    parameters = vars(args).copy()
    for name in ("output", "warmup_frames", "num_frames", "capture_collector"):
        del parameters[name]
    # Physics alone is not comparable with a rendered run, so it has its own result ID.
    identifier = "benchmarks.viewer.pyramid.no_renderer" if args.renderer == "none" else "benchmarks.viewer.pyramid"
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
