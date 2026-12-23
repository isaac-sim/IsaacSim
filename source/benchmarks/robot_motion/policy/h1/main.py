# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Measure the completed H1 locomotion loop, without a renderer or with one headless camera."""

from __future__ import annotations

import argparse
import json
import posixpath
import time
from collections.abc import Iterator
from contextlib import ExitStack, closing
from pathlib import Path
from typing import NamedTuple

import isaacsim.physics_engines.physx as physx
import numpy as np
import warp as wp
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.materials.physics_materials import RigidBodyMaterial
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import Query
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.robot_motion.motion_generation import RobotState, SpatialState
from isaacsim.robot_motion.policy import (
    ArticulationPolicyAdapter,
    BatchedArticulationPolicyAdapter,
    IsaacLabPolicyController,
    PolicyArtifact,
    PolicyBinding,
    PolicyEnvConfig,
    PolicyModel,
    bind_policy,
    configure_articulation,
    derive_binding,
    load_policy_model,
    reset_articulation,
)
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from validation import validate_walking_speed

BENCHMARK_ID = "benchmarks.robot_motion.policy.h1.no_publication"
RENDER_BENCHMARK_ID = "benchmarks.robot_motion.policy.h1.render"
_ASSETS = Path(__file__).resolve().with_name("assets")
_ROBOT_PATH = "/World/Robot"
_LANE_WIDTH = 3.0
_MAX_ROBOTS = 32
_RUNTIMES = ("warp-nn", "onnxruntime", "torch")
_CAMERA_PATH = "/World/Camera"
_PRODUCT_PATH = f"{_CAMERA_PATH}/RenderProduct"
#: The rendered run's camera: 1280x720 at 50 Hz, the policy rate, looking at the robot's start from the front left.
RENDER_RATE = RationalRate(50)
_RESOLUTION = (1280, 720)
_EYE = np.array([4.7, -2.8, 2.45])
_TARGET = np.array([1.0, 0.0, 0.6])


def _lanes(num_robots: int) -> dict[str, float]:
    center = (num_robots - 1) / 2
    return {
        _ROBOT_PATH if index == 0 else f"{_ROBOT_PATH}_{index:02d}": _LANE_WIDTH * (index - center)
        for index in range(num_robots)
    }


def _look_at(eye: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Return the ``wxyz`` orientation of a USD camera, which looks along -Z with +Y up, at ``eye`` facing ``target``.

    Args:
        eye: Camera position in the Z-up world.
        target: Point the camera looks at.

    Returns:
        Unit quaternion in ``wxyz`` order.
    """
    forward = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    m = np.column_stack((right, up, -forward))
    w = 0.5 * np.sqrt(max(0.0, 1.0 + m[0, 0] + m[1, 1] + m[2, 2]))
    x = 0.5 * np.copysign(np.sqrt(max(0.0, 1.0 + m[0, 0] - m[1, 1] - m[2, 2])), m[2, 1] - m[1, 2])
    y = 0.5 * np.copysign(np.sqrt(max(0.0, 1.0 - m[0, 0] + m[1, 1] - m[2, 2])), m[0, 2] - m[2, 0])
    z = 0.5 * np.copysign(np.sqrt(max(0.0, 1.0 - m[0, 0] - m[1, 1] + m[2, 2])), m[1, 0] - m[0, 1])
    return np.array([w, x, y, z])


def _prepare_stage(
    context: LocalContext,
    config: PolicyEnvConfig,
    lanes: dict[str, float],
    *,
    gpu: bool,
    renderer_id: str | None = None,
) -> tuple[str, ...]:
    """Compose the fixed flat-ground scene with the exported H1 contact and solver settings.

    Args:
        context: Local context in its authoring phase.
        config: Settings from the bundled H1 deployment.
        lanes: Robot reference paths and their lateral offsets in meters.
        gpu: Use GPU dynamics and broadphase.
        renderer_id: Renderer whose camera and light to add, or ``None`` for a scene without them.

    Returns:
        Articulation roots in lane order.

    Raises:
        ValueError: The export does not identify the robot USD.
        RuntimeError: The asset does not compose all required geometry.
    """
    asset_path = config.spawn.usd_path
    if asset_path is None:
        raise ValueError("The benchmark configuration must specify the H1 USD path.")
    asset_root = get_asset_root_path()
    if "://" not in asset_root:
        asset_root = Path(asset_root).absolute().as_posix()
    robot_usd = posixpath.join(asset_root, asset_path)

    stage = Stage(context)
    stage.define_prim("/World")
    stage.set_up_axis("Z")
    stage.set_units(meters_per_unit=1.0)
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(gpu)
    scene.set_broadphase_types("GPU" if gpu else "MBP")
    scene.set_solver_types("TGS")
    ground = GroundPlane.define(context, "/World/Ground", sizes=100.0)
    for path, offset in lanes.items():
        if offset:
            Xform.define(context, path).set_local_poses(translations=[[0.0, offset, 0.0]])
        stage.add_reference(robot_usd, path)
    for name, prims, spec in (
        ("Ground", (ground,), config.contact_materials.ground),
        ("Robot", tuple(Xform(context, path) for path in lanes), config.contact_materials.robot),
    ):
        material = RigidBodyMaterial.define(context, f"/World/{name}Material")
        material.set_friction_coefficients(
            static_frictions=spec.static_friction, dynamic_frictions=spec.dynamic_friction
        )
        material.set_restitution_coefficients(spec.restitution)
        material.set_combine_modes(frictions=spec.friction_combine_mode, restitutions=spec.restitution_combine_mode)
        for prim in prims:
            prim.bind_materials(material, purpose="physics", weaker_than_descendants=[False])
    if renderer_id is not None:
        from isaacsim.client.prims.lights import DistantLight
        from isaacsim.client.prims.sensors.rendered import CameraSensor

        DistantLight.define(context, "/World/KeyLight").set_intensities([[3000.0]])
        camera = CameraSensor.define(context, _CAMERA_PATH, provider=renderer_id)
        camera.get_render_products().set_resolutions([list(_RESOLUTION)])
        camera.get_cameras().set_fields_of_view([60.0])
        Xform(context, _CAMERA_PATH).set_local_poses(
            translations=[_EYE], orientations=[_look_at(_EYE, _TARGET)], rotation_format="wxyz"
        )
    context.finalize()

    with closing(make_usd_context(Backend.OVSTAGE)) as editor:
        editor.attach(context.stage_id)
        roots = []
        for path in lanes:
            robot = Articulation(editor, path)
            meshes = editor.read(
                Query().prefix("usd-path", f"{path}/").in_("usd-prim-type", ["Mesh", "MeshInstance"]), "usd-path"
            )
            required = [f"{link}/visuals" for link in robot.link_paths[0]]
            required.extend(
                f"{path}/{link}/collisions" for link in ("left_ankle_link", "right_ankle_link", "torso_link")
            )
            missing = [path for path in required if not any(mesh.startswith(f"{path}/") for mesh in meshes)]
            if missing:
                raise RuntimeError(f"H1 asset {robot_usd!r} is missing geometry: {', '.join(missing)}.")

            root = robot.root_paths[0]
            Prim(editor, root).apply_api("PhysxArticulationAPI")
            spawn = config.spawn.articulation_props
            robot.set_enabled_self_collisions(spawn["enabled_self_collisions"])
            robot.set_solver_iteration_counts(
                position_counts=spawn["solver_position_iteration_count"],
                velocity_counts=spawn["solver_velocity_iteration_count"],
            )
            rigid = config.spawn.rigid_body_props
            robot.set_link_enabled_gravities(not rigid["disable_gravity"])
            links = Prim(editor, robot.link_paths[0])
            links.apply_api("PhysxRigidBodyAPI")
            for key, attribute in (
                ("linear_damping", "linearDamping"),
                ("angular_damping", "angularDamping"),
                ("max_linear_velocity", "maxLinearVelocity"),
                ("max_angular_velocity", "maxAngularVelocity"),
                ("max_depenetration_velocity", "maxDepenetrationVelocity"),
                ("retain_accelerations", "retainAccelerations"),
            ):
                links.set_attribute_values(f"physxRigidBody:{attribute}", rigid[key])
            roots.append(root)
        return tuple(roots)


class _PolicyTiming(NamedTuple):
    elapsed_ms: float
    inference_ms: float
    read_ms: float
    controller_ms: float
    write_ms: float


class _PolicyUpdate(NamedTuple):
    poses: tuple[SpatialState, ...]
    timing: _PolicyTiming | None


class _ControllerLane(NamedTuple):
    controller: IsaacLabPolicyController
    adapter: ArticulationPolicyAdapter
    command: RobotState
    timed_model: _TimedPolicy | None


class _PreparedModel(NamedTuple):
    model: PolicyModel
    pending_cleanup: ExitStack


class _TimedPolicy:
    """Measure completed model calls for the optional diagnostic run only."""

    def __init__(self, model: PolicyModel) -> None:
        self._model = model
        self.elapsed_ms = 0.0

    def __call__(self, observation: wp.array) -> wp.array:
        """Measure model wall time without including queued observation or action work.

        Args:
            observation: Policy input on the configured device.

        Returns:
            Borrowed model output.
        """
        stream = wp.get_stream(observation.device) if observation.device.is_cuda else None
        if stream is not None:
            wp.synchronize_stream(stream)
        started = time.perf_counter_ns()
        action = self._model(observation)
        if stream is not None:
            wp.synchronize_stream(stream)
        self.elapsed_ms = (time.perf_counter_ns() - started) / 1e6
        return action

    def reset(self) -> None:
        """Reset the wrapped model."""
        self._model.reset()

    def close(self) -> None:
        """Close the wrapped model."""
        self._model.close()


def _validate_options(device: str, runtime: str, torchscript: str | None, render: bool = False) -> None:
    """Reject unsupported combinations before selecting a physics engine.

    Args:
        device: Shared device for physics and policy.
        runtime: Requested inference runtime.
        torchscript: Local path to the original H1 TorchScript policy.
        render: Whether the run renders a camera.

    Raises:
        ValueError: Device or runtime is unsupported, the artifact option does not match the runtime, or
            rendering is requested on CUDA.
    """
    if device not in ("cpu", "cuda:0"):
        raise ValueError("Choose cpu or cuda:0 for the H1 benchmark.")
    if render and device != "cpu":
        raise ValueError(
            "--render needs --device cpu: PhysX does not publish the transforms the renderer draws from a "
            "DirectGPU scene."
        )
    if runtime not in _RUNTIMES:
        raise ValueError(f"Choose one of {', '.join(_RUNTIMES)} for the H1 benchmark.")
    if runtime == "torch" and not torchscript:
        raise ValueError("--runtime torch requires --torchscript PATH.")
    if torchscript is not None and (runtime != "torch" or Path(torchscript).suffix.lower() != ".pt"):
        raise ValueError("--torchscript must name a .pt file and is only usable with --runtime torch.")


def _validate_robot_count(num_robots: int) -> None:
    if not 1 <= num_robots <= _MAX_ROBOTS:
        raise ValueError(f"--num-robots must be between 1 and {_MAX_ROBOTS} so the lanes fit on the ground.")


class Workload:
    """Complete one physics tick and, when scheduled, one learned policy update.

    Args:
        time_step: Simulated seconds per physics tick, matching the bundled export.
        decimation: Physics ticks per policy update, matching the bundled export.
        velocity: Constant forward speed command in meters per second.
        profile_components: Record the policy update's wall time alongside native PhysX scopes.
        runtime: Inference runtime for the H1 policy.
        device: Shared PhysX and policy device, either CPU or the first visible CUDA device.
        num_robots: Walking H1s in one scene.
        torchscript: Path to the original, hash-verified H1 export for the Torch runtime.
        render: Add a lite.gl renderer with one headless camera at :data:`RENDER_RATE`, and have physics publish
            transforms at that rate.
    """

    def __init__(
        self,
        time_step: float = 0.005,
        decimation: int = 4,
        velocity: float = 0.5,
        profile_components: bool = False,
        runtime: str = "warp-nn",
        device: str = "cpu",
        num_robots: int = 1,
        torchscript: str | None = None,
        render: bool = False,
    ) -> None:
        _validate_options(device, runtime, torchscript, render)
        _validate_robot_count(num_robots)
        self.time_step = time_step
        self.decimation = decimation
        self.velocity = velocity
        self.profile_components = profile_components
        self.runtime = runtime
        self.torchscript = torchscript
        self.device = device
        self.render = render
        self._resources = ExitStack()
        self._steps = 0
        self.num_robots = num_robots
        self._unrecorded: tuple[int, tuple[SpatialState, ...]] | None = None
        self._unreleased: tuple[SpatialState, ...] = ()
        self._pose_ticks: list[int] = []
        self._poses: list[np.ndarray] = []

    def setup(self) -> None:
        """Prepare the pinned policy and activate the simulation at time zero.

        Raises:
            ImportError: The selected inference runtime is not installed.
            ValueError: The workload timing does not match the export, or the runtime rejects the model.
            RuntimeError: PhysX, the requested CUDA device, or the runtime's execution provider is unavailable,
                or the renderer published an error at time zero.
            Exception: ONNX Runtime cannot create its session; its error types derive directly from ``Exception``.
        """
        gpu = self.device == "cuda:0"
        if gpu and not wp.is_cuda_available():
            raise RuntimeError("--device cuda:0 requires a CUDA device visible to Warp; use --device cpu otherwise.")
        if gpu and self.runtime == "onnxruntime":
            from onnxruntime import preload_dlls

            # The H1 graph uses dense layers only. Use wheel-provided CUDA libraries when installed.
            preload_dlls(cudnn=False, directory="")
        manifest = json.loads((_ASSETS / "provenance.json").read_text(encoding="utf-8"))
        model = manifest["models"]["h1_physx"]
        artifact = PolicyArtifact.from_files(
            str(_ASSETS / model["model"]) if self.torchscript is None else self.torchscript,
            str(_ASSETS / model["environment"]["file"]),
            str(_ASSETS / model["descriptor"]["file"]),
            model_sha256=model["model-sha256"] if self.torchscript is None else model["source-sha256"],
        )
        config = PolicyEnvConfig.from_file(artifact.env_config_path)
        if (self.time_step, self.decimation) != (config.timing.physics_dt, config.timing.decimation):
            raise ValueError("The benchmark timestep and decimation must match the bundled H1 policy.")

        renderer_id = None
        if self.render:
            # Import before stage creation so the renderer's schemas are registered.
            from isaacsim.common.frames import frame_attribute
            from isaacsim.rendering.lite.gl import RENDERER_ID as renderer_id
            from isaacsim.rendering.lite.gl import GlConfig
            from isaacsim.rendering.manager import RendererConfig, make_renderer
            from isaacsim.viewports.adapters import RenderProductSource

        rate = RationalRate.from_hz(1.0 / self.time_step)
        self._period = Period(rate)
        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        physics_config.rate = rate
        physics_config.hierarchy_computation_model = "cpu"
        # The renderer draws the poses physics publishes, which it needs only at the render rate.
        physics_config.publish_transforms = self.render
        self._resources.callback(physx.set_tensor_device_ordinal, physx.get_tensor_device_ordinal())
        self._resources.callback(physx.set_suppress_readback, physx.get_suppress_readback())
        physx.set_suppress_readback(gpu)
        physx.set_tensor_device_ordinal(0 if gpu else -1)
        physics = self._resources.enter_context(closing(make_physics(physics_config)))
        if not PhysicsManager.get_instance().switch_physics_engine("physx"):
            raise RuntimeError("The PhysX physics engine is unavailable.")
        context = self._resources.enter_context(closing(make_local_context()))
        context.create()
        lanes = _lanes(self.num_robots)
        roots = _prepare_stage(context, config, lanes, gpu=gpu, renderer_id=renderer_id)
        position, _ = config.scene_entity_root_pose("robot")
        offsets = tuple(lanes.values())
        self._lane_centers = tuple(position[1] + offset for offset in offsets)
        binding = derive_binding(artifact.load_descriptor())
        models = self._prepare_models(artifact, binding)
        renderer = None
        if self.render:
            render_config = RendererConfig()
            render_config.provider_config = GlConfig()
            render_config.render_products = [_PRODUCT_PATH]
            render_config.rate = RENDER_RATE
            render_config.gpu_presentation = False
            render_config.cpu_readback = True
            renderer = self._resources.enter_context(closing(make_renderer(render_config)))
            self._product = self._resources.enter_context(closing(RenderProductSource(context, _PRODUCT_PATH)))
            self._context = context
            self._frame_attribute = frame_attribute(_PRODUCT_PATH)
        # Renderer startup can compile shaders for minutes.
        timeouts = {"startup_timeout_ns": 420_000_000_000} if self.render else {}
        self._simulation = self._resources.enter_context(make_simulation(context.stage_id, **timeouts))
        self._simulation.create()
        self._control = PythonParticipant(
            lambda _: self._control_loop(context, roots, offsets, models, binding, config), rate=rate
        )
        self._simulation.attach_participant("control", self._control, position=1)
        if renderer is None:
            self._simulation.attach_participant("physics", physics, position=2)
        else:
            self._simulation.attach_participant("physics", physics, position=2, output_rate=RENDER_RATE)
            self._simulation.attach_participant("renderer", renderer, position=3)
        self._simulation.step(1)
        self._initial_time = self._simulation.current_time
        self._faults: tuple[wp.array, ...] = self._control.value
        self._capture = self._product.read_publication()[1] if self.render else 0
        # Time zero renders too; a failed frame there fails setup.
        if self._capture and (error := self._frame_error()):
            raise RuntimeError(f"The renderer published an error instead of a frame: {error}")
        self._rendered: list[int] = []

    def prepare_sample(self) -> None:
        """Record the last policy update's root poses and release its snapshots outside the sample timer."""
        self._record_poses()

    def run(self) -> None:
        """Advance one tick and record whether the controller ran and, when rendering, whether a frame was published.

        Raises:
            RuntimeError: The renderer published an error instead of a frame.
        """
        step = self._steps
        started = time.perf_counter_ns() if self.profile_components else 0
        self._simulation.step(self._period.time_at(step + 1) - self._period.time_at(step))
        stepped = time.perf_counter_ns() if self.profile_components else 0
        self._steps += 1
        update = self._control.value
        if update is not None:
            self._unrecorded = (step, update.poses)
            if update.timing is not None:
                timing = update.timing
                for name, value in (
                    ("policy_update_ms", timing.elapsed_ms),
                    ("policy_inference_ms", timing.inference_ms),
                    ("adapter_read_ms", timing.read_ms),
                    ("controller_ms", timing.controller_ms),
                    ("adapter_write_ms", timing.write_ms),
                ):
                    benchmark.record(name, value, "ms")
        benchmark.record("policy_updates", int(update is not None), "count")
        if self.num_robots > 1:
            benchmark.record("robot_policy_updates", len(update.poses) if update is not None else 0, "count")
        if self.render:
            # A new capture ordinal means a new publication; reading it reads no pixels.
            capture = self._product.read_publication()[1]
            rendered = int(capture != self._capture)
            # A failed render also publishes, with an error instead of pixels; it fails the run instead of counting.
            if rendered and (error := self._frame_error()):
                raise RuntimeError(f"The renderer published an error instead of a frame: {error}")
            self._rendered.append(rendered)
            benchmark.record("rendered_frames", rendered, "count")
            self._capture = capture
        if self.profile_components:
            recorded = time.perf_counter_ns()
            benchmark.record("scene_step_wall_ms", (stepped - started) / 1e6, "ms")
            benchmark.record("workload_bookkeeping_ms", (recorded - stepped) / 1e6, "ms")

    def _frame_error(self) -> str:
        """Return the producer error of the camera's latest publication, or an empty string for a frame.

        The publication holds metadata, pixels, the error's UTF-8 bytes and an image reference. Its arrays share
        storage with the published row, so this reads the error without copying or reading the pixels.

        Returns:
            The error message, empty when the publication is a frame.
        """
        error = self._context.read(self._product.render_var, self._frame_attribute)[2].numpy()
        return error.tobytes().decode(errors="replace")

    def validate(self) -> bool:
        """Check elapsed time, completed policy updates and walking behavior outside timing.

        Returns:
            True if all validation checks pass.

        Raises:
            RuntimeError: The rollout did not meet a completion or walking invariant.
        """
        # The last tick has no later sample to record its poses.
        self._record_poses()
        if self._simulation.current_time - self._initial_time != self._period.time_at(self._steps):
            raise RuntimeError("The simulation did not advance by the expected duration.")
        # Tick ``n`` ends at ``time_at(n + 1)``, and renders a frame when that is a multiple of the render period.
        render_period = Period(RENDER_RATE).time_at(1)
        if self.render and self._rendered != [
            int(self._period.time_at(tick + 1) % render_period == 0) for tick in range(self._steps)
        ]:
            raise RuntimeError("The rendered frames did not follow the render rate.")
        rollout = np.asarray(self._poses, dtype=np.float32).reshape(-1, self.num_robots, 7)
        for index, (poses, fault, lane_center) in enumerate(
            zip(rollout.swapaxes(0, 1), self._faults, self._lane_centers, strict=True)
        ):
            try:
                self._validate_robot(poses, fault, lane_center)
            except RuntimeError as error:
                raise RuntimeError(f"H1 in lane {index} failed: {error}") from error
        return True

    def _validate_robot(self, poses: np.ndarray, fault: wp.array, lane_center: float) -> None:
        if self._pose_ticks != list(range(0, self._steps, self.decimation)):
            raise RuntimeError("The completed policy updates did not follow the expected cadence.")
        if fault.numpy().any():
            raise RuntimeError("The policy controller latched a fault.")
        positions, orientations = poses[:, :3], poses[:, 3:]
        if len(positions) < 2 or not (np.isfinite(positions).all() and np.isfinite(orientations).all()):
            raise RuntimeError("Validation needs at least two finite policy poses.")
        up = 1.0 - 2.0 * np.sum(np.square(orientations[:, :2]), axis=1)
        if np.any(positions[:, 2] <= 0.5 * positions[0, 2]) or np.any(up <= 0.5):
            raise RuntimeError("H1 fell during the rollout.")
        validate_walking_speed(self._pose_ticks, positions[:, 0], self.time_step, self.velocity)
        if self.num_robots > 1:
            if abs(positions[0, 1] - lane_center) > 0.01:
                raise RuntimeError("H1 did not start in its assigned lane.")
            if np.any(np.abs(positions[:, 1] - lane_center) >= 1.25):
                raise RuntimeError("H1 left its walking lane.")

    def teardown(self) -> None:
        """Close the simulation, stage, and physics participant."""
        self._resources.close()

    def _record_poses(self) -> None:
        # Keep host rows, which the collector does not track, in place of each update's snapshots. The control
        # participant drops an update during the next tick, so hold its snapshots until the call after that
        # tick: the timed samples then contain neither the copy nor the release.
        pending, self._unrecorded = self._unrecorded, None
        if pending is None:
            self._unreleased = ()
            return
        tick, poses = pending
        self._unreleased = poses
        rows = np.empty((self.num_robots, 7), dtype=np.float32)
        for row, pose in zip(rows, poses, strict=True):
            row[:3] = pose.position_data.numpy()[0]
            row[3:] = pose.orientation_data.numpy()[0]
        self._pose_ticks.append(tick)
        self._poses.append(rows)

    def _prepare_models(self, artifact: PolicyArtifact, binding: PolicyBinding) -> tuple[_PreparedModel, ...]:
        # Cold provider setup can compile kernels longer than a simulation activation allows.
        # Model buffers need only the exported feature widths, not the live PhysX joint order.
        model_joints = tuple(
            dict.fromkeys(
                name for term in (*binding.observation_terms, *binding.action_terms) for name in term.joint_names
            )
        )
        model_interface = bind_policy(binding, robot_joint_space=model_joints, device=self.device)
        models = []
        for _ in range(self.num_robots):
            pending = self._resources.enter_context(ExitStack())
            model = pending.enter_context(closing(load_policy_model(artifact, model_interface, runtime=self.runtime)))
            models.append(_PreparedModel(model, pending))
        return tuple(models)

    def _control_loop(
        self,
        context: LocalContext,
        roots: tuple[str, ...],
        offsets: tuple[float, ...],
        models: tuple[_PreparedModel, ...],
        binding: PolicyBinding,
        config: PolicyEnvConfig,
    ) -> Iterator[tuple[wp.array, ...] | _PolicyUpdate | None]:
        """Schedule one independent controller per robot on the same cadence."""
        with ExitStack() as resources:
            lanes = tuple(
                self._prepare_controller(resources, context, root, offset, prepared, binding, config)
                for root, offset, prepared in zip(roots, offsets, models, strict=True)
            )
            batch = None
            if len(roots) > 1:
                batch = BatchedArticulationPolicyAdapter(
                    tuple(lane.adapter.articulation for lane in lanes), device=self.device
                )
            yield tuple(lane.controller.fault for lane in lanes)
            tick = 0
            while True:
                yield self._update(lanes, batch, tick) if tick % self.decimation == 0 else None
                tick += 1

    def _prepare_controller(
        self,
        resources: ExitStack,
        context: LocalContext,
        root: str,
        offset: float,
        prepared: _PreparedModel,
        binding: PolicyBinding,
        config: PolicyEnvConfig,
    ) -> _ControllerLane:
        robot = Articulation(context, root)
        configure_articulation(robot, config)
        reset_articulation(robot, config, reset_root_pose=True)
        if offset:
            position, _ = config.scene_entity_root_pose("robot")
            robot.set_world_poses(positions=[[position[0], position[1] + offset, position[2]]])
        bound = bind_policy(binding, robot_joint_space=tuple(robot.dof_names), device=self.device)
        model = prepared.model
        timed_model = _TimedPolicy(model) if self.profile_components else None
        adapter = ArticulationPolicyAdapter(robot, device=self.device)
        controller = resources.enter_context(
            closing(
                IsaacLabPolicyController(
                    model if timed_model is None else timed_model, bound, robot_spec=adapter.robot_spec
                )
            )
        )
        # The controller now owns the model. Unclaimed models remain owned by setup's cleanup stack.
        prepared.pending_cleanup.pop_all()
        if not controller.reset(t=0.0):
            raise RuntimeError("Policy controller reset failed.")

        def zeros(width: int) -> wp.array:
            return wp.zeros((1, width), dtype=wp.float32, device=self.device)

        # Linear and angular velocity are the commanded columns of the root site.
        commanded = np.zeros((1, 7), dtype=np.bool_)
        commanded[0, 2:4] = True
        command = RobotState(
            robot_spec=controller.robot_spec,
            # SpatialState.from_name builds CPU storage; the constructor keeps the command on the policy device.
            sites=SpatialState(
                controller.robot_spec.site_space,
                zeros(3),
                wp.array([[self.velocity, 0.0, 0.0]], dtype=wp.float32, device=self.device),
                zeros(4),
                zeros(3),
                zeros(3),
                zeros(3),
                zeros(3),
                wp.array(commanded, dtype=wp.bool, device="cpu"),
            ),
        )
        return _ControllerLane(controller, adapter, command, timed_model)

    def _update(
        self, lanes: tuple[_ControllerLane, ...], batch: BatchedArticulationPolicyAdapter | None, tick: int
    ) -> _PolicyUpdate:
        profile = self.profile_components
        profile_stream = wp.get_stream(self.device) if profile and self.device == "cuda:0" else None
        read_ns = controller_ns = write_ns = 0
        started = time.perf_counter_ns() if profile else 0
        states = batch.read() if batch is not None else None
        if states is not None and profile:
            read_ns = time.perf_counter_ns() - started
        poses = []
        targets = []
        for row, lane in enumerate(lanes):
            before_read = time.perf_counter_ns() if profile else 0
            state = lane.adapter.read() if states is None else states[row]
            before_controller = time.perf_counter_ns() if profile else 0
            action = lane.controller.forward(
                estimated_state=state, setpoint_state=lane.command, t=tick * self.time_step
            )
            if action is None:
                raise RuntimeError("Policy controller rejected the state or command.")
            if profile_stream is not None:
                # Charge queued observation and action work to the controller, not the next I/O phase.
                wp.synchronize_stream(profile_stream)
            before_write = time.perf_counter_ns() if profile else 0
            if batch is None:
                lane.adapter.apply(action)
            else:
                targets.append(action)
            if profile:
                read_ns += before_controller - before_read
                controller_ns += before_write - before_controller
                write_ns += time.perf_counter_ns() - before_write
            poses.append(state.sites)
        if batch is not None:
            before_commit = time.perf_counter_ns() if profile else 0
            batch.apply(targets)
            if profile:
                write_ns += time.perf_counter_ns() - before_commit
        timing = None
        if profile:
            timing = _PolicyTiming(
                (time.perf_counter_ns() - started) / 1e6,
                sum(lane.timed_model.elapsed_ms for lane in lanes if lane.timed_model is not None),
                read_ns / 1e6,
                controller_ns / 1e6,
                write_ns / 1e6,
            )
        return _PolicyUpdate(tuple(poses), timing)


def main() -> None:
    """Run the benchmark and fail the command if validation fails.

    Raises:
        RuntimeError: The benchmark reports an invalid result.
        ValueError: The requested ``--benchmark-id`` is not a normalized lowercase identifier.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--profile-components", action="store_true", help="Record policy update timings and native PhysX scopes."
    )
    parser.add_argument("--warmup-frames", type=int, default=100)
    parser.add_argument("--measured-frames", "--num-frames", type=int, default=1000)
    parser.add_argument("--runtime", choices=_RUNTIMES, default="warp-nn", help="Inference runtime.")
    parser.add_argument("--torchscript", metavar="PATH", help="Local original H1 TorchScript export; used with torch.")
    parser.add_argument(
        "--device", choices=("cpu", "cuda:0"), default="cpu", help="Device for both PhysX and policy execution."
    )
    parser.add_argument(
        "--render",
        action="store_true",
        help="Render one 1280x720 lite.gl camera at 50 Hz, headless with CPU readback; physics publishes at 50 Hz. "
        "Needs --device cpu.",
    )
    parser.add_argument(
        "--benchmark-id",
        help="Result identity for CI benchmark variants. The default adds a suffix for each non-default option.",
    )
    parser.add_argument("--num-robots", type=int, default=1, help="Number of H1s walking in one scene.")
    args = parser.parse_args()
    try:
        _validate_robot_count(args.num_robots)
        _validate_options(args.device, args.runtime, args.torchscript, args.render)
    except ValueError as error:
        parser.error(str(error))
    result_id = args.benchmark_id
    if result_id is None:
        # Rendering, another robot count, device or runtime, or profiling overhead is not comparable with the
        # default run.
        result_id = RENDER_BENCHMARK_ID if args.render else BENCHMARK_ID
        if args.num_robots > 1:
            result_id += f".scale_n{args.num_robots}.io_both"
        if args.device == "cuda:0":
            result_id += ".cuda"
        if args.runtime == "onnxruntime":
            result_id += ".onnxruntime"
        elif args.runtime == "torch":
            result_id += ".torchscript"
        if args.profile_components:
            result_id += ".components"
    workload = benchmark.workflow(
        result_id,
        component="isaacsim.robot_motion.policy",
        metrics=("simulation",),
        # A CUDA run and a rendered run also exercise the GPU; the others run on the CPU only.
        resources=("cpu", "gpu") if args.device == "cuda:0" or args.render else ("cpu",),
        simulated_time="time_step",
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="fetched",
    )(Workload)
    parameters = {
        "profile_components": args.profile_components,
        "runtime": args.runtime,
        "device": args.device,
        "num_robots": args.num_robots,
        "render": args.render,
    }
    if args.torchscript is not None:
        parameters["torchscript"] = args.torchscript
    result = benchmark.run(
        workload,
        parameters=parameters,
        output=args.output,
        capture_collector=args.profile_components,
    )
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
