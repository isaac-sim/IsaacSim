# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Example demonstration of a Franka robot performing an open drawer task using a policy-based approach."""

import carb
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.experimental.utils.stage import add_reference_to_stage
from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
from isaacsim.robot.policy.examples import (
    PolicyEnvConfig,
    RobotPolicyRunner,
    get_franka_spec,
    make_franka_task_state_provider,
)
from isaacsim.robot.policy.examples.bundled.franka import add_franka_cabinet_reference
from isaacsim.robot.policy.examples.interactive.example_base import PolicySampleBase
from isaacsim.storage.native import get_assets_root_path


class FrankaExample(PolicySampleBase):
    """Franka open-drawer policy example over the bundled spec and cabinet task state.

    Creates a ground plane, a Sektion cabinet, and a Franka deployed through the generic
    ``RobotPolicyRunner`` (explicit binding + task state provider + controller) with the
    caller-owned cabinet articulation. The robot initializes on the first physics step
    after play and the scene auto-resets at the exported episode duration. Each physics
    engine selects its corresponding policy artifact and exported environment configuration.
    """

    physics_callback_event = IsaacEvents.PRE_PHYSICS_STEP

    def __init__(self) -> None:
        super().__init__()
        self._world_settings["device"] = "cuda"
        self.franka = None
        self.cabinet = None
        self._time_elapsed = 0.0
        self._previous_newton_config = None

    def setup_scene(self) -> None:
        """Set up the scene with robot, cabinet, and environment."""
        # The CUDA device selected for this sample is global; cleanup restores what it replaces.
        self._snapshot_physics_state()
        # Resolve the selected engine's configuration on each scene load.
        engine = (SimulationManager.get_active_physics_engine() or "").lower()
        spec = get_franka_spec()
        env_config = PolicyEnvConfig.from_file(spec.engines[engine].env_config_path)
        timing = env_config.timing
        self._world_settings["physics_dt"] = timing.physics_dt
        # Render no more often than policy updates while preserving the exported physics timestep.
        self._world_settings["rendering_dt"] = max(timing.render_interval, timing.decimation) * timing.physics_dt

        assets_root_path = get_assets_root_path()
        if not assets_root_path:
            raise RuntimeError("Could not resolve the assets root path; check the Isaac Sim asset configuration.")

        add_reference_to_stage(
            usd_path=f"{assets_root_path}/Isaac/Environments/Grid/default_environment.usd",
            path="/World/defaultGroundPlane",
        )

        # Cabinet articulation, owned by the caller and consumed by the task state provider.
        cabinet_prim_path = "/World/cabinet"
        add_franka_cabinet_reference(assets_root_path, cabinet_prim_path, engine)
        self.cabinet = Articulation(paths=cabinet_prim_path, reset_xform_op_properties=True)
        cabinet_position, cabinet_orientation = env_config.scene_entity_root_pose("cabinet")
        if cabinet_position is None or cabinet_orientation is None:
            raise ValueError("Franka policy env config does not define the cabinet initial root pose.")
        self.cabinet.set_world_poses([cabinet_position], [cabinet_orientation])

        if engine == "newton":
            from isaacsim.physics.newton import NewtonConfig, get_newton_config

            if self._previous_newton_config is None:
                self._previous_newton_config = get_newton_config() or NewtonConfig()
            _configure_newton_scene(env_config, "/PhysicsScene")
        elif engine == "physx":
            from isaacsim.core.simulation_manager import PhysxScene

            scene = PhysxScene("/PhysicsScene")
            device = self._world_settings["device"]
            scene.set_enabled_gpu_dynamics(device != "cpu")
            scene.set_broadphase_type("MBP" if device == "cpu" else "GPU")

        # Author the Franka through the runner; policy initialization happens on the first physics step.
        self.franka = RobotPolicyRunner(
            spec,
            prim_path="/World/franka",
            task_state_provider=make_franka_task_state_provider(self.cabinet, env_config),
        )
        self.franka.spawn()
        applied_materials = self.franka.apply_scene_properties({"cabinet": self.cabinet})
        if applied_materials != {"robot", "cabinet"}:
            raise ValueError("The exported policy config is missing the robot or drawer-handle startup material event.")
        self._episode_length_s = env_config.episode_length_s
        print("Scene setup complete with Franka robot and cabinet")

    async def setup_post_load(self) -> None:
        """Set up the physics callback after initial load."""
        self._physics_ready = False
        self._policy_failed = False
        self._register_physics_callback()
        print("Franka open drawer scene loaded successfully")

    def on_physics_step(self, dt: float, context: object) -> None:
        """Initialize the runner on the first step, then step the policy and reset in place.

        Args:
            dt: Time delta for the physics step.
            context: Physics step context information.
        """
        if self.franka is None or self.franka.articulation is None or self._policy_failed:
            return

        # If the physics tensors were invalidated, reinitialize on this step.
        if not self.franka.articulation.is_physics_tensor_entity_valid():
            self._physics_ready = False

        try:
            if self._physics_ready:
                self._time_elapsed += dt
                if self._time_elapsed >= self._episode_length_s:
                    self._time_elapsed = 0.0
                    self.franka.reset()
                    print(f"Simulation reset at {self._episode_length_s:g} seconds")
                else:
                    self.franka.step(dt)
            else:
                self.franka.initialize()
                if self.franka.engine == "physx":
                    # Stabilization and sleep can freeze the arm while it holds the drawer.
                    self.franka.articulation.set_stabilization_thresholds([0.0])
                    self.franka.articulation.set_sleep_thresholds([0.0])
                self._physics_ready = True
        except Exception as error:  # noqa: BLE001 - a physics callback must not raise
            self._policy_failed = True
            carb.log_error(f"Franka policy failed at {self._time_elapsed:g} s: {error}")

    def physics_cleanup(self) -> None:
        """Release the runner and restore the Newton configuration, physics device, and Fabric state."""
        self._deregister_physics_callback()
        if self.franka is not None:
            self.franka.close()
        self.franka = None
        self.cabinet = None
        if self._previous_newton_config is not None:
            from isaacsim.physics.newton import configure_newton

            configure_newton(self._previous_newton_config)
            self._previous_newton_config = None
        self._restore_physics_state()
        self._physics_ready = False
        self._time_elapsed = 0.0

    def _on_timeline_stop(self, event: object) -> None:
        super()._on_timeline_stop(event)
        self._time_elapsed = 0.0
        if self.franka is not None:
            # Play rebuilds the physics articulations. Reapply the exported joint
            # state and drive settings when the runner initializes on the next step.
            self.franka.close()


def _configure_newton_scene(env_config: PolicyEnvConfig, scene_path: str) -> None:
    """Apply the exported Franka solver settings before starting physics."""
    from dataclasses import replace

    from isaacsim.core.simulation_manager import NewtonMjcScene
    from isaacsim.physics.newton import MuJoCoSolverConfig, NewtonConfig, configure_newton, get_newton_config

    options = dict(env_config.newton_solver_options)
    runtime_options = {
        name: options.pop(name) for name in ("njmax", "nconmax", "use_mujoco_contacts") if name in options
    }
    config = get_newton_config() or NewtonConfig()
    configure_newton(replace(config, solver_cfg=MuJoCoSolverConfig(**runtime_options)))
    scene = NewtonMjcScene(scene_path)
    for name, value in options.items():
        attribute = scene.prim.GetAttribute(f"mjc:option:{name}")
        if not attribute or not attribute.Set(value):
            raise ValueError(f"Could not author exported MuJoCo option {name!r}.")
