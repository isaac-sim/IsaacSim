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

"""Benchmark O3dyn robots rotating in a warehouse with standalone OvPhysX."""

from __future__ import annotations

import argparse
import json
import math
import posixpath
import time
from contextlib import ExitStack, closing

import isaacsim.physics_engines.physx as physx_backend
import numpy as np
import warp as wp
from isaacsim.client.prims import Xform
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysxGpuConfiguration, PhysxScene
from isaacsim.client.stage import Stage
from isaacsim.context.physics import make_physics_context
from isaacsim.context.usd import Backend, make_scene_root_layer, make_usd_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsManager
from isaacsim.storage.native import get_asset_root_path

ENGINE = "physx"
BENCHMARK_ID = "benchmarks.physics.robots.o3dyn"
ROBOT_ASSET = "Isaac/Robots_Multiphysics/Fraunhofer/O3dyn/o3dyn.usda"
WAREHOUSE_ASSET = "Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
WAREHOUSE_PHYSICS_SCENE = "/PhysicsScene"
WHEEL_JOINTS = ["wheel_fr_joint", "wheel_fl_joint", "wheel_rr_joint", "wheel_rl_joint"]
WHEEL_VELOCITIES = [5.0, -5.0, 5.0, -5.0]
# Preserve the legacy benchmark's headroom for the articulated wheel collision aggregates.
GPU_AGGREGATE_PAIRS_PER_ROBOT = 256
PARTICIPANT_TIMEOUT_NS = 420_000_000_000


def _author_stage(num_robots: int, asset_root: str, physics_device: str, scene: str | None = None) -> str:
    """Author unresolved asset references for OVStage to load before robot placement.

    Args:
        num_robots: Number of robots to place.
        asset_root: Root directory or URL of the benchmark assets.
        physics_device: Device the physics simulation runs on.
        scene: Environment USD path or URL; None selects the warehouse under asset_root.

    Returns:
        Authored stage layer serialized as USDA text.

    Raises:
        RuntimeError: OpenUSD cannot reconstruct the authored stage layer, or the scene cannot be opened.
    """
    from pxr import Sdf

    context = make_usd_context(Backend.OPENUSD)
    context.create()
    try:
        stage = Stage(context)
        stage.define_prim("/World")
        stage.define_prim("/Robots")
        physics_scene = PhysxScene.define(context, WAREHOUSE_PHYSICS_SCENE)
        physics_scene.set_enabled_gpu_dynamics(physics_device == "gpu")
        physics_scene.set_broadphase_types("GPU" if physics_device == "gpu" else "MBP")
        for index in range(num_robots):
            Xform.define(context, f"/Robots/Robot_{index}")
        stage_text = context.export_to_string()
    finally:
        context.close()

    # OpenUSD authoring cannot resolve the remote assets; OVStage loads these references below.
    authored = Sdf.Layer.CreateAnonymous("o3dyn_overlay.usda")
    if not authored.ImportFromString(stage_text):
        raise RuntimeError("OpenUSD could not reconstruct the authored stage layer.")
    # Stage metadata does not compose through sublayers, so the root carries the environment's own, not the authoring
    # context's.
    layer = make_scene_root_layer(posixpath.join(asset_root, WAREHOUSE_ASSET) if scene is None else scene)
    for prim in authored.rootPrims:
        Sdf.CopySpec(authored, prim.path, layer, prim.path)
    for index in range(num_robots):
        robot = Sdf.CreatePrimInLayer(layer, f"/Robots/Robot_{index}")
        robot.referenceList.prependedItems = [Sdf.Reference(posixpath.join(asset_root, ROBOT_ASSET))]
        robot.variantSelections["Physics"] = "physx"
    return layer.ExportToString()


class Workload:
    """Step a grid of O3dyn robots through the selected API, with optional transform publication."""

    def __init__(
        self,
        num_robots: int = 1,
        max_in_line: int = 10,
        time_step: float = 0.005,
        physics_device: str = "cpu",
        asset_root: str | None = None,
        warmup_frames: int = 100,
        setup_diagnostics: bool = False,
        scene: str | None = None,
        driver: str = "manager",
        publish_transforms: bool | None = None,
    ) -> None:
        if num_robots < 1 or max_in_line < 1:
            raise ValueError("num_robots and max_in_line must be positive")
        if not math.isfinite(time_step) or time_step <= 0:
            raise ValueError("time_step must be finite and positive")
        if physics_device not in ("cpu", "gpu"):
            raise ValueError("physics_device must be cpu or gpu")
        if warmup_frames < 0:
            raise ValueError("warmup_frames must be nonnegative")
        if driver not in ("manager", "participant", "ovphysx"):
            raise ValueError("driver must be manager, participant, or ovphysx")
        self.driver = driver
        self.publish_transforms = driver != "ovphysx" if publish_transforms is None else publish_transforms
        if driver == "ovphysx" and self.publish_transforms:
            raise ValueError("The direct ovphysx driver does not publish transforms; use --no-publish-transforms")
        self._resources = ExitStack()
        self._simulation = self._native = None
        asset_root = get_asset_root_path() if asset_root is None else asset_root.strip()
        if not asset_root:
            raise ValueError("asset_root must not be empty")
        self.num_robots = num_robots
        self.max_in_line = max_in_line
        self.time_step = time_step
        self.physics_device = physics_device
        self.asset_root = asset_root
        self.scene = posixpath.join(asset_root, WAREHOUSE_ASSET) if scene is None else scene
        self.warmup_frames = warmup_frames
        self.context = self.manager = None
        self.completed_steps = 0
        self.setup_diagnostics = setup_diagnostics

    def _diagnose_setup(self, phase: str, **details: object) -> None:
        """Print optional setup progress outside measured simulation steps.

        Args:
            phase: Setup milestone being reported.
            **details: JSON-compatible state associated with the milestone.
        """
        if self.setup_diagnostics:
            print(
                "O3dyn setup: "
                + json.dumps(
                    {"phase": phase, "elapsed_s": round(time.perf_counter() - self._setup_started, 3), **details}
                ),
                flush=True,
            )

    def setup(self) -> None:
        """Load the environment, configure physics, and command all four wheels on each robot.

        Raises:
            RuntimeError: Robot references do not load, the OvPhysX engine is unavailable, physics initialization fails,
                the robots are not at their requested grid positions, or the loaded articulations do not match the
                requested robot count.
        """
        if not physx_backend.activate():
            raise RuntimeError("OvPhysX physics engine is unavailable.")
        self._setup_started = time.perf_counter()
        self._diagnose_setup("authoring_started", asset_root=self.asset_root, physics_device=self.physics_device)
        self.context = make_usd_context(Backend.OVSTAGE)
        stage_text = _author_stage(self.num_robots, self.asset_root, self.physics_device, scene=self.scene)
        self._diagnose_setup("asset_load_started")
        self.context.create_from_string(stage_text)
        self._diagnose_setup("asset_load_finished")
        robot_paths = [f"/Robots/Robot_{index}" for index in range(self.num_robots)]
        children = self.context.read(robot_paths, "usd-children")
        if any(not items for items in children):
            raise RuntimeError(
                f"O3dyn robot references did not load from {posixpath.join(self.asset_root, ROBOT_ASSET)}. "
                "Check the asset root and native resolver access."
            )
        if self.setup_diagnostics:
            try:
                root_apis = self.context.has_api(robot_paths, "PhysicsArticulationRootAPI")
                self._diagnose_setup(
                    "robot_stage_state",
                    robots=[
                        {
                            "path": path,
                            "child_count": len(items),
                            "children": items[:8],
                            "root_has_articulation_api": has_api,
                        }
                        for path, items, has_api in zip(robot_paths, children, root_apis, strict=True)
                    ],
                )
            except Exception as error:
                # Diagnostic queries must not replace the physics initialization error.
                self._diagnose_setup("stage_query_failed", error=str(error))
        robot_positions = np.asarray(
            [
                [3.0 - 3.0 * (index % self.max_in_line), -3.0 * (index // self.max_in_line), 0.1]
                for index in range(self.num_robots)
            ],
            dtype=np.float32,
        )
        # Place robots after loading their references so OVStage updates the composed transform hierarchy.
        # Authoring these offsets only in the input layer can leave physics links at their local origins.
        Xform(self.context, robot_paths).set_world_poses(positions=robot_positions, orientations=[0.0, 0.0, 0.0, 1.0])
        # Wrap the scene authored in the warehouse asset without traversing its many geometry prims.
        scene = PhysxScene(self.context, WAREHOUSE_PHYSICS_SCENE)
        scene.set_time_steps_per_second(1.0 / self.time_step)
        if self.physics_device == "gpu":
            capacity = scene.get_gpu_configuration().gpu_found_lost_aggregate_pairs_capacity.numpy().astype(np.int64)
            scene.set_gpu_configuration(
                PhysxGpuConfiguration(
                    gpu_found_lost_aggregate_pairs_capacity=np.maximum(
                        capacity, GPU_AGGREGATE_PAIRS_PER_ROBOT * self.num_robots
                    )
                )
            )
        if self.driver == "ovphysx":
            from native import NativePhysics

            # Keep the same schema/population and grid refresh as the other drivers, then transfer
            # SDK ownership before attaching physics. The measured path uses only native step_sync.
            physx_backend.shutdown()
            self._native = NativePhysics(self.context)
            self._native.initialize(robot_positions, WHEEL_JOINTS, WHEEL_VELOCITIES)
            self.commands_started = False
            return
        if self.driver == "participant":
            from isaacsim.context.local import make_local_context
            from isaacsim.physics.manager import PhysicsConfig, make_physics
            from isaacsim.simulation import FrameClock, RationalRate, make_simulation

            local_context = make_local_context(self.context.stage_id, Backend.OVSTAGE)
            self._resources.callback(local_context.close)
            config = PhysicsConfig()
            config.rate = RationalRate.from_hz(1.0 / self.time_step)
            config.publish_transforms = self.publish_transforms
            physics = self._resources.enter_context(closing(make_physics(config)))
            self._simulation = self._resources.enter_context(
                make_simulation(
                    self.context.stage_id,
                    startup_timeout_ns=PARTICIPANT_TIMEOUT_NS,
                    activation_timeout_ns=PARTICIPANT_TIMEOUT_NS,
                )
            )
            self._simulation.create()
            self._simulation.attach_participant("physics", physics, position=1)
            self._clock = FrameClock(config.rate)
            self._simulation.step(self._clock.next_interval_ns())
            self.robots = Articulation(local_context, robot_paths)
        else:
            self.manager = PhysicsManager.get_instance()
            if not self.manager.switch_physics_engine(ENGINE):
                raise RuntimeError("OvPhysX physics engine is unavailable.")
            self.manager.setup(delta_time=self.time_step)
            self._diagnose_setup("physics_initialize_started")
            if not self.manager.initialize(self.context.stage_pointer, self.context.stage_id):
                raise RuntimeError("Physics initialization failed.")
            self._diagnose_setup("physics_initialize_finished")
            # Match Kit's two initialization steps before the explicit root and velocity reset.
            # Stepping before tensor access also avoids an automatic OvPhysX warmup at another timestep.
            for _ in range(2):
                self.manager.step()
            self._diagnose_setup("initial_step_finished")
            self._diagnose_setup("articulation_binding_started", expected_robots=self.num_robots)
            self.robots = Articulation(make_physics_context(), robot_paths)
            self._diagnose_setup("articulation_binding_finished")
        # Allow the small displacement from the initial physics step, but reject ignored grid offsets.
        if not np.allclose(self.robots.get_world_poses()[0].numpy(), robot_positions, atol=0.02, rtol=0.0):
            raise RuntimeError("Physics did not initialize the robots at their requested grid positions.")
        self.wheel_indices = self.robots.get_dof_indices(WHEEL_JOINTS).numpy()
        # Match `set_articulation_defaults()` and `reset_to_default_state()` in the 6.3 workload.
        _, orientations = self.robots.get_world_poses()
        joint_positions = self.robots.get_dof_positions().numpy().copy()
        root_zeros = np.zeros((self.num_robots, 3), dtype=np.float32)
        joint_zeros = np.zeros_like(joint_positions)
        self.robots.set_world_poses(positions=robot_positions, orientations=orientations.numpy().copy())
        self.robots.set_velocities(linear_velocities=root_zeros, angular_velocities=root_zeros)
        self.robots.set_dof_positions(joint_positions)
        self.robots.set_dof_position_targets(joint_positions)
        self.robots.set_dof_velocities(joint_zeros)
        self.robots.set_dof_velocity_targets(joint_zeros)
        self.robots.set_dof_efforts(joint_zeros)
        velocity_targets = np.tile(np.asarray(WHEEL_VELOCITIES, dtype=np.float32), (self.num_robots, 1))
        self.velocity_targets = wp.array(velocity_targets, device="cpu")
        self.commands_started = False
        self.initial_wheel_positions = self.robots.get_dof_positions().numpy()[:, self.wheel_indices].copy()
        if self.initial_wheel_positions.shape != (self.num_robots, len(WHEEL_JOINTS)):
            raise RuntimeError("The loaded O3dyn articulations do not match the requested robot count.")
        if self._simulation is not None:
            self.initial_time = self._simulation.current_time
        else:
            self.initial_time = self.manager.get_simulated_time()
            self.initial_steps = self.manager.get_simulated_physics_step_count()

    def prepare_sample(self) -> None:
        """Start rotation after warmup, outside the first measured frame's timer."""
        if not self.commands_started and self.completed_steps == self.warmup_frames:
            if self._native is not None:
                self._native.start_rotation()
            else:
                self.robots.set_dof_velocity_targets(self.velocity_targets, dof_indices=self.wheel_indices.tolist())
                self.initial_wheel_positions = self.robots.get_dof_positions().numpy()[:, self.wheel_indices].copy()
            self.commands_started = True

    def run(self) -> None:
        """Finish one physics update through the selected driver and optional publication.

        Raises:
            RuntimeError: Physics does not complete exactly one step or fails to publish transforms.
        """
        if self._native is not None:
            self._native.physx.step_sync(self.time_step)
        elif self._simulation is not None:
            self._simulation.step(self._clock.next_interval_ns())
        else:
            if self.manager.step() != 1:
                raise RuntimeError("Physics did not complete exactly one step.")
            if self.publish_transforms and not self.manager.publish_transforms_to_stage():
                raise RuntimeError("Physics transform publication failed.")
        self.completed_steps += 1

    def validate(self) -> bool:
        """Reject incomplete simulation, nonfinite state, or stationary wheels on any robot."""
        if self._native is not None:
            return self.commands_started and self.completed_steps > self.warmup_frames and self._native.validate()
        if self._simulation is not None:
            progress_valid = (
                abs(
                    self._simulation.current_time
                    - self.initial_time
                    - round(self.completed_steps * self.time_step * 1e9)
                )
                <= 1
            )
        else:
            progress_valid = (
                self.manager.get_simulated_physics_step_count() - self.initial_steps == self.completed_steps
                and self.manager.get_simulated_time() > self.initial_time
            )
        positions = self.robots.get_dof_positions().numpy()
        velocities = self.robots.get_dof_velocities().numpy()
        translations, orientations = self.robots.get_world_poses()
        wheel_positions = positions[:, self.wheel_indices]
        wheel_velocities = velocities[:, self.wheel_indices]
        return bool(
            self.commands_started
            and self.completed_steps > self.warmup_frames
            and progress_valid
            and np.isfinite(positions).all()
            and np.isfinite(velocities).all()
            and np.isfinite(translations.numpy()).all()
            and np.isfinite(orientations.numpy()).all()
            and np.all(np.abs(wheel_positions - self.initial_wheel_positions) > np.finfo(np.float32).eps)
            and np.all(wheel_velocities * np.asarray(WHEEL_VELOCITIES) > 0.0)
        )

    def teardown(self) -> None:
        """Release physics and stage resources even after a setup or validation failure."""
        try:
            self._resources.close()
            if self._native is not None:
                self._native.close()
            if self.manager is not None and self.manager.is_initialized():
                self.manager.invalidate()
        finally:
            if self.context is not None:
                self.context.close()


def main() -> None:
    """Run the standalone benchmark and fail when its results are invalid.

    Raises:
        RuntimeError: The benchmark result reports an invalid status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--driver", choices=("manager", "participant", "ovphysx"), default="manager")
    parser.add_argument(
        "--publish-transforms",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="Publish physics poses to the stage (default: enabled, except for direct ovphysx).",
    )
    parser.add_argument("--num-robots", type=int, default=1)
    parser.add_argument("--max-in-line", type=int, default=10)
    parser.add_argument("--physics-device", choices=("cpu", "gpu"), default="cpu")
    parser.add_argument("--time-step", type=float, default=0.005)
    parser.add_argument("--warmup-frames", type=int, default=100)
    parser.add_argument("--measured-frames", "--num-frames", type=int, default=1000)
    parser.add_argument(
        "--asset-root", help="Asset collection root; overrides the shared get_asset_root_path() selection"
    )
    parser.add_argument("--scene", help="Environment USD path or URL; defaults to the warehouse under the asset root")
    parser.add_argument("--output", help="Benchmark result JSON path")
    parser.add_argument("--benchmark-id", default=BENCHMARK_ID, help="Result identity for CI benchmark variants")
    parser.add_argument("--setup-diagnostics", action="store_true", help="Log asset loading and physics setup progress")
    args = parser.parse_args()
    if args.driver == "ovphysx" and args.publish_transforms:
        parser.error("--driver ovphysx requires --no-publish-transforms")
    if args.publish_transforms is None:
        args.publish_transforms = args.driver != "ovphysx"
    asset_root = get_asset_root_path() if args.asset_root is None else args.asset_root.strip()
    workload = benchmark.workflow(
        args.benchmark_id,
        metrics=("simulation",),
        resources=("cpu", "gpu"),
        simulated_time="time_step",
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="fetched",
    )(Workload)
    result = benchmark.run(
        workload,
        parameters={
            "driver": args.driver,
            "publish_transforms": args.publish_transforms,
            "num_robots": args.num_robots,
            "max_in_line": args.max_in_line,
            "time_step": args.time_step,
            "physics_device": args.physics_device,
            "asset_root": asset_root,
            "scene": posixpath.join(asset_root, WAREHOUSE_ASSET) if args.scene is None else args.scene,
            "warmup_frames": args.warmup_frames,
            "setup_diagnostics": args.setup_diagnostics,
        },
        output=args.output,
    )
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
