# SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Behavioral tests for the bundled Franka open-drawer policy on the runner deployment path.

Exercise scene construction, drawer opening, and episode resets through ``RobotPolicyRunner``
with the bundled Franka spec and its task state provider on PhysX and Newton.
"""

import asyncio
from collections.abc import Callable

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np

# NOTE:
#   omni.kit.test - std python's unittest module with additional wrapping to add suport for async/await tests
#   For most things refer to unittest docs: https://docs.python.org/3/library/unittest.html
import omni.kit.test
import omni.timeline
import warp as wp
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from isaacsim.core.rendering_manager import RenderingManager
from isaacsim.core.simulation_manager import PhysicsScene, PhysxScene, SimulationManager
from isaacsim.core.simulation_manager.impl.isaac_events import IsaacEvents
from isaacsim.robot.policy.examples.binding import bind_policy
from isaacsim.robot.policy.examples.bundled.franka import (
    FRANKA_CABINET_ASSET_PATH,
    FRANKA_JOINT_NAMES,
    add_franka_cabinet_reference,
    franka_open_drawer_binding,
    get_franka_spec,
    make_franka_task_state_provider,
)
from isaacsim.robot.policy.examples.controller import IsaacLabPolicyController
from isaacsim.robot.policy.examples.env_config import PolicyEnvConfig, _load_env_config_data
from isaacsim.robot.policy.examples.interactive.franka import FrankaExample
from isaacsim.robot.policy.examples.interactive.franka.franka_example import _configure_newton_scene
from isaacsim.robot.policy.examples.interactive.utils import (
    restore_physics_simulation_state,
    snapshot_physics_simulation_state,
)
from isaacsim.robot.policy.examples.model import load_policy_model
from isaacsim.robot.policy.examples.runtime import RobotPolicyRunner
from isaacsim.storage.native import get_assets_root_path
from pxr import UsdPhysics

# Success threshold of the drawer-opening task, in meters.
_DRAWER_OPEN_THRESHOLD = 0.30
# Simulated time the drawer must stay open after it reopens following a reset, in seconds.
_HOLD_AFTER_REOPEN_S = 3.0
# Kit updates without simulation progress after which a rollout fails instead of waiting for the suite timeout.
_MAX_STALLED_UPDATES = 120


async def _advance_simulation_until(deadline: float, done: Callable[[], bool] = lambda: False) -> None:
    """Advance Kit until the simulation reaches a deadline or a condition holds.

    Args:
        deadline: Simulation time at which to stop, in seconds.
        done: Condition that ends the rollout early.

    Raises:
        AssertionError: If simulation time stops advancing, for example because the timeline stopped.
    """
    stalled = 0
    while (now := SimulationManager.get_simulation_time()) < deadline and not done():
        await omni.kit.app.get_app().next_update_async()
        stalled = stalled + 1 if SimulationManager.get_simulation_time() <= now else 0
        if stalled > _MAX_STALLED_UPDATES:
            raise AssertionError(f"Simulation time stopped advancing at {now:g} s before the deadline {deadline:g} s.")


class TestFrankaExampleExtension(omni.kit.test.AsyncTestCase):
    """Test suite for the Franka open-drawer runner deployment.

    This test class validates the Franka drawer-opening policy by setting up a simulation
    environment with a Franka robot and cabinet, then verifying the robot can successfully open
    a drawer. The tests ensure proper robot initialization, cabinet interaction, and physics
    simulation behavior on the runner runtime path.

    The test suite creates a physics scene with a ground plane and Sektion cabinet, deploys a
    ``RobotPolicyRunner`` over the bundled Franka spec against the caller-owned cabinet articulation,
    and validates that the robot can open the cabinet drawer to a specified threshold. It uses
    each policy artifact's exported physics rate.
    """

    def get_device(self) -> str:
        """Return the simulation device. Override in subclasses.

        Returns:
            The simulation device string.
        """
        return "cpu"

    async def setUp(self) -> None:
        """Set up the test environment with physics scene, ground plane, and cabinet."""
        engine = (SimulationManager.get_active_physics_engine() or "").lower()
        self._engine = engine
        self._previous_newton_config = None
        if engine == "newton":
            from isaacsim.physics.newton import NewtonConfig, get_newton_config

            self._previous_newton_config = get_newton_config() or NewtonConfig()
        await stage_utils.create_new_stage_async()
        self._physics_state = snapshot_physics_simulation_state()
        self._rendering_dt = RenderingManager.get_dt()
        self._franka = None
        self._physics_callback_id = None

        device_str = self.get_device()
        print(f"Setting up test with device: {device_str}")

        self._spec = get_franka_spec()
        self._env_config = PolicyEnvConfig.from_file(self._spec.engines[engine].env_config_path)
        self._physics_dt = self._env_config.timing.physics_dt
        RenderingManager.set_dt(
            max(self._env_config.timing.render_interval, self._env_config.timing.decimation) * self._physics_dt
        )
        stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")

        if engine == "newton":
            _configure_newton_scene(self._env_config, "/World/PhysicsScene")
        elif engine == "physx":
            scene = PhysxScene("/World/PhysicsScene")
            scene.set_enabled_gpu_dynamics(device_str != "cpu")
            scene.set_broadphase_type("MBP" if device_str == "cpu" else "GPU")

        # spawn simulation manager
        SimulationManager.set_physics_sim_device(device_str)
        SimulationManager.set_physics_dt(self._physics_dt)

        assets_root_path = get_assets_root_path()
        self.assertIsNotNone(assets_root_path)
        stage_utils.add_reference_to_stage(
            usd_path=f"{assets_root_path}/Isaac/Environments/Grid/default_environment.usd",
            path="/World/ground",
        )

        cabinet_prim_path = "/World/cabinet"
        add_franka_cabinet_reference(assets_root_path, cabinet_prim_path, engine)

        self.cabinet = Articulation(cabinet_prim_path, reset_xform_op_properties=True)
        cabinet_position, cabinet_orientation = self._env_config.scene_entity_root_pose("cabinet")
        if cabinet_position is None or cabinet_orientation is None:
            raise ValueError("Franka policy env config does not define the cabinet initial root pose.")
        self.cabinet.set_world_poses([cabinet_position], [cabinet_orientation])

        self._timeline = omni.timeline.get_timeline_interface()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Clean up test environment by stopping timeline and deregistering callbacks."""
        await omni.kit.app.get_app().next_update_async()
        self._timeline.stop()
        if self._previous_newton_config is not None:
            from isaacsim.physics.newton import configure_newton

            configure_newton(self._previous_newton_config)
        if self._franka is not None:
            self._franka.close()
        if self._physics_callback_id is not None:
            SimulationManager.deregister_callback(self._physics_callback_id)
            self._physics_callback_id = None
        while omni.usd.get_context().get_stage_loading_status()[2] > 0:
            print("tearDown, assets still loading, waiting to finish...")
            await asyncio.sleep(1.0)
        await omni.kit.app.get_app().next_update_async()

        restore_physics_simulation_state(*self._physics_state)
        RenderingManager.set_dt(self._rendering_dt)

    async def test_franka_add(self) -> None:
        """Test adding a Franka robot to the scene and verify its properties."""
        await self.spawn_franka()
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()
        self.assertEqual(self._franka.articulation.num_dofs, 9)
        robot = self._franka.articulation
        properties = self._env_config.joint_properties(robot.dof_names)
        for expected, actual in (
            (properties.effort_limits, robot.get_dof_max_efforts().numpy()[0]),
            (properties.velocity_limits, robot.get_dof_max_velocities().numpy()[0]),
        ):
            for index, value in enumerate(expected):
                if value is not None:
                    self.assertAlmostEqual(actual[index], value, delta=1e-5)
        if self._engine == "physx":
            scene = stage_utils.get_current_stage(backend="usd").GetPrimAtPath("/World/PhysicsScene")
            exported = self._env_config.physx_external_forces_every_iteration
            self.assertIsNotNone(exported, "The PhysX export no longer configures force integration")
            self.assertEqual(scene.GetAttribute("physxScene:enableExternalForcesEveryIteration").Get(), exported)
        if self._engine == "newton":
            robot = self._franka.articulation
            indices = robot.get_dof_indices(
                [f"panda_joint{i}" for i in range(1, 8)] + ["panda_finger_joint1", "panda_finger_joint2"]
            )
            stiffness, damping = robot.get_dof_gains(dof_indices=indices)
            np.testing.assert_allclose(
                stiffness.numpy()[0], [1000.0, 1000.0, 750.0, 750.0, 300.0, 300.0, 300.0, 350.0, 0.0]
            )
            np.testing.assert_allclose(damping.numpy()[0], [80.0] * 7 + [10.0, 0.0])

        # Verify robot prim exists
        robot_prim = stage_utils.get_current_stage().GetPrimAtPath("/World/franka")
        self.assertIsNotNone(robot_prim, "Robot prim should exist in stage at /World/franka")
        self.assertTrue(robot_prim.IsValid(), "Robot prim should be valid")
        articulation_prim = stage_utils.get_current_stage().GetPrimAtPath(self._franka.articulation.paths[0])
        self.assertTrue(
            prim_utils.has_api(articulation_prim, UsdPhysics.ArticulationRootAPI),
            "Resolved robot articulation prim should have ArticulationRootAPI",
        )

        # Verify cabinet prim exists
        cabinet_prim = stage_utils.get_current_stage().GetPrimAtPath("/World/cabinet")
        self.assertIsNotNone(cabinet_prim, "Cabinet prim should exist in stage at /World/cabinet")
        self.assertTrue(cabinet_prim.IsValid(), "Cabinet prim should be valid")

    async def test_newton_scene_uses_exported_solver_settings(self) -> None:
        """The scene helper authors every exported MuJoCo option and configures the solver limits."""
        if self._engine != "newton":
            self.skipTest("Uses the exported MuJoCo solver settings")
        from isaacsim.physics.newton import get_newton_config

        options = dict(self._env_config.newton_solver_options)
        solver = get_newton_config().solver_cfg
        runtime_names = ("njmax", "nconmax", "use_mujoco_contacts")
        self.assertTrue(set(runtime_names) <= set(options), "The Newton export no longer sizes the solver")
        for name in runtime_names:
            self.assertEqual(getattr(solver, name), options.pop(name), name)
        self.assertTrue(options, "The Newton export no longer configures MuJoCo options")
        scene = stage_utils.get_current_stage(backend="usd").GetPrimAtPath("/World/PhysicsScene")
        for name, exported in options.items():
            with self.subTest(option=name):
                authored = scene.GetAttribute(f"mjc:option:{name}").Get()
                if isinstance(exported, float):
                    self.assertAlmostEqual(authored, exported, delta=abs(exported) * 1e-6)
                else:
                    self.assertEqual(authored, exported)

    async def test_franka_open_drawer(self) -> None:
        """Test the Franka robot's ability to open a drawer through the runner deployment."""
        await self.spawn_franka()
        await omni.kit.app.get_app().next_update_async()
        drawer_link_idx = self.cabinet.get_dof_indices("drawer_top_joint")
        drawer_openings = []

        def record_opening() -> bool:
            position = self.cabinet.get_dof_positions(indices=[0], dof_indices=drawer_link_idx)
            drawer_openings.append(float(position.numpy()[0][0]))
            return False

        await _advance_simulation_until(
            SimulationManager.get_simulation_time() + self._env_config.episode_length_s, record_opening
        )

        first_open_step = next(
            (index for index, opening in enumerate(drawer_openings) if opening > _DRAWER_OPEN_THRESHOLD), None
        )
        self.assertIsNotNone(first_open_step, f"Expected drawer to open past {_DRAWER_OPEN_THRESHOLD}")
        self.assertGreater(
            min(drawer_openings[first_open_step:]),
            _DRAWER_OPEN_THRESHOLD,
            f"Expected drawer to remain open past {_DRAWER_OPEN_THRESHOLD}",
        )
        hand_index = self._franka.articulation.link_names.index("panda_hand")
        hand = RigidPrim(self._franka.articulation.link_paths[0][hand_index])
        hand_position, _ = hand.get_world_poses()
        self.assertGreater(float(hand_position.numpy()[0][2]), 0.4)

    async def spawn_franka(self, name: str = "franka", add_physics_callback: bool = True) -> None:
        """Spawn a Franka robot with the drawer-opening runner in the simulation.

        Args:
            name: Name for the robot prim in the stage.
            add_physics_callback: Whether to register a physics step callback for the robot.
        """
        self._prim_path = "/World/" + name

        self._franka = RobotPolicyRunner(
            self._spec,
            prim_path=self._prim_path,
            position=[0, 0, 0],
            task_state_provider=make_franka_task_state_provider(self.cabinet, self._env_config),
        )
        self._franka.spawn()
        applied_materials = self._franka.apply_scene_properties({"cabinet": self.cabinet})
        self.assertEqual(applied_materials, {"robot", "cabinet"})
        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        self._franka.initialize()
        # Disable stabilization and sleep so the nearly stationary arm remains active during the task.
        self._franka.articulation.set_stabilization_thresholds([0.0])
        self._franka.articulation.set_sleep_thresholds([0.0])
        await omni.kit.app.get_app().next_update_async()

        if add_physics_callback:
            self._physics_callback_id = SimulationManager.register_callback(
                self.on_physics_step, IsaacEvents.PRE_PHYSICS_STEP
            )
        await omni.kit.app.get_app().next_update_async()

    def on_physics_step(self, step_size: float, context: object) -> None:
        """Physics step callback that advances the Franka runner by one physics tick.

        Args:
            step_size: The physics time step size.
            context: The simulation context.
        """
        if self._franka:
            self._franka.step(step_size)


class TestFrankaGPU(TestFrankaExampleExtension):
    """GPU-accelerated test class for the Franka drawer-opening runner deployment.

    This class extends the base Franka test functionality to run on the CUDA simulation
    device while preserving the selected policy artifact's exported physics cadence.
    """

    def get_device(self) -> str:
        """Return the simulation device.

        Returns:
            The CUDA simulation device string.
        """
        return "cuda"


class TestFrankaInteractive(omni.kit.test.AsyncTestCase):
    """Exercise the example load path, including a switch after sample construction."""

    async def test_cabinet_preserves_isaac_lab_joint_physics(self) -> None:
        """Keep the training cabinet's drives, friction, and stops on both engines."""
        await stage_utils.create_new_stage_async()
        sample = FrankaExample()
        try:
            sample.setup_scene()
            reference = stage_utils.add_reference_to_stage(
                f"{get_assets_root_path()}/{FRANKA_CABINET_ASSET_PATH}",
                "/World/Reference",
                variants=[("Physics", "Isaac_Lab_Settings")],
            )
            stage = stage_utils.get_current_stage(backend="usd")
            cabinet = stage.GetPrimAtPath("/World/cabinet")
            self.assertEqual(cabinet.GetVariantSet("Physics").GetVariantSelection(), "Isaac_Lab_Settings")
            for name in ("door_left_joint", "door_right_joint", "drawer_bottom_joint", "drawer_top_joint"):
                expected = stage.GetPrimAtPath(f"{reference.GetPath()}/sektion/{name}")
                actual = stage.GetPrimAtPath(f"{cabinet.GetPath()}/sektion/{name}")
                self.assertTrue(actual.IsValid())
                # Compare both ways so a setting the example authors only on its own cabinet is seen.
                names = {
                    attribute.GetName()
                    for prim in (expected, actual)
                    for attribute in prim.GetAttributes()
                    if attribute.GetName().startswith(("drive:", "physxJoint:", "physics:", "mjc:"))
                }
                self.assertTrue(names)
                for attribute in sorted(names):
                    with self.subTest(joint=name, attribute=attribute):
                        self.assertEqual(actual.GetAttribute(attribute).Get(), expected.GetAttribute(attribute).Get())
        finally:
            sample.physics_cleanup()
            await stage_utils.create_new_stage_async()

    def test_newton_previous_action_clip(self) -> None:
        """Use the exported clipping bounds for the Newton checkpoint's previous action."""
        binding = franka_open_drawer_binding(self._newton_env_config())
        previous_action = next(term for term in binding.observation_terms if term.semantic == "last_action")
        self.assertEqual(previous_action.clip, (-5.0, 5.0))

    async def test_interactive_drawer_episode(self) -> None:
        """Open the drawer during each episode and reopen after both kinds of reset."""
        engine = SimulationManager.get_active_physics_engine()
        task_config = PolicyEnvConfig.from_file(get_franka_spec().engines[engine].env_config_path)
        expected_dt = task_config.timing.physics_dt
        physics_state = snapshot_physics_simulation_state()
        rendering_dt = RenderingManager.get_dt()
        callback_id = None
        sample = None

        try:
            if engine == "newton":
                self.assertTrue(SimulationManager.switch_physics_engine("physx"))
            sample = FrankaExample()
            if engine == "newton":
                self.assertTrue(SimulationManager.switch_physics_engine(engine))

            await sample.load_world_async()
            self.assertEqual(sample.franka.engine, engine)
            self.assertAlmostEqual(PhysicsScene("/PhysicsScene").get_dt(), expected_dt, delta=1e-7)

            robot = sample.franka.articulation
            cabinet = sample.cabinet
            drawer_index = cabinet.get_dof_indices("drawer_top_joint")
            lower, upper = (float(limit.numpy()[0, 0]) for limit in cabinet.get_dof_limits(dof_indices=drawer_index))
            openings = [[], [], []]
            opened_at = [None, None, None]
            last_sample_at = [None, None, None]
            attempt = 0
            previous_elapsed = 0.0
            reset_joint_positions = None
            invalid_state = False
            mismatched_dt = None

            def record_step(dt: float, _context: object) -> None:
                nonlocal attempt, previous_elapsed, reset_joint_positions, invalid_state, mismatched_dt
                if invalid_state:
                    return
                if attempt == 0 and sample._time_elapsed < previous_elapsed:
                    attempt = 1
                previous_elapsed = sample._time_elapsed
                if abs(dt - expected_dt) > 1e-7:
                    mismatched_dt = dt
                position = cabinet.get_dof_positions(dof_indices=drawer_index).numpy()[0, 0]
                velocity = cabinet.get_dof_velocities(dof_indices=drawer_index).numpy()[0, 0]
                joint_positions = robot.get_dof_positions().numpy()
                invalid_state = not (
                    np.isfinite(position)
                    and np.isfinite(velocity)
                    and np.isfinite(joint_positions).all()
                    and np.isfinite(robot.get_dof_velocities().numpy()).all()
                )
                if attempt == 2 and reset_joint_positions is None:
                    reset_joint_positions = joint_positions.copy()
                openings[attempt].append(float(position))
                if opened_at[attempt] is None and position > _DRAWER_OPEN_THRESHOLD:
                    opened_at[attempt] = SimulationManager.get_simulation_time()
                last_sample_at[attempt] = SimulationManager.get_simulation_time()

            def finished(index: int) -> bool:
                """Stop on a failure, or once the drawer has stayed open for the hold window."""
                if invalid_state or mismatched_dt is not None:
                    return True
                opened = opened_at[index]
                return opened is not None and SimulationManager.get_simulation_time() - opened >= _HOLD_AFTER_REOPEN_S

            callback_id = SimulationManager.register_callback(record_step, IsaacEvents.POST_PHYSICS_STEP)
            await _advance_simulation_until(
                SimulationManager.get_simulation_time() + 2.0 * task_config.episode_length_s, lambda: finished(1)
            )

            self.assertTrue(openings[1], "The automatic episode reset did not run")
            self.assertGreater(
                max(openings[1]), _DRAWER_OPEN_THRESHOLD, "Drawer did not reopen after the automatic reset"
            )

            default_joint_positions, _ = task_config.scene_entity_joint_default_state("robot", robot.dof_names)
            attempt = 2
            await sample.reset_async()
            await _advance_simulation_until(
                SimulationManager.get_simulation_time() + task_config.episode_length_s, lambda: finished(2)
            )

            self.assertIsNone(mismatched_dt, f"Expected physics dt {expected_dt}, got {mismatched_dt}")
            self.assertFalse(invalid_state, "Non-finite articulation state")
            self.assertFalse(sample._policy_failed, "The interactive policy callback failed")
            self.assertIsNotNone(reset_joint_positions, "No physics step after manual reset")
            np.testing.assert_allclose(reset_joint_positions[0], default_joint_positions, atol=0.1)
            for index in (1, 2):
                self.assertIsNotNone(opened_at[index], f"Drawer did not reopen in attempt {index}")
                self.assertGreaterEqual(
                    last_sample_at[index] - opened_at[index],
                    _HOLD_AFTER_REOPEN_S - 0.1,
                    f"Attempt {index} ended before the drawer was observed open for the hold window",
                )
            for positions in openings:
                self.assertGreater(max(positions), _DRAWER_OPEN_THRESHOLD)
                first_open = next(i for i, value in enumerate(positions) if value > _DRAWER_OPEN_THRESHOLD)
                self.assertGreater(min(positions[first_open:]), _DRAWER_OPEN_THRESHOLD)
                self.assertGreaterEqual(min(positions), lower - 0.01, "Drawer went past its closed stop")
                self.assertLessEqual(max(positions), upper + 0.01, "Drawer went past its open stop")
        finally:
            if callback_id is not None:
                SimulationManager.deregister_callback(callback_id)
            app_utils.stop(commit=True)
            if sample is not None:
                sample.physics_cleanup()
            if SimulationManager.get_active_physics_engine() != engine:
                SimulationManager.switch_physics_engine(engine)
            restore_physics_simulation_state(*physics_state)
            RenderingManager.set_dt(rendering_dt)

    @staticmethod
    def _newton_env_config() -> PolicyEnvConfig:
        return PolicyEnvConfig.from_file(get_franka_spec().engines["newton"].env_config_path)


class TestFrankaPolicyBinding(omni.kit.test.AsyncTestCase):
    """Check the explicit Franka binding against the hosted exports, without a simulation."""

    def setUp(self) -> None:
        """Load the hosted Newton export, the one with the smoothed arm action."""
        self._artifact = get_franka_spec().engines["newton"]
        self._data = _load_env_config_data(self._artifact.env_config_path)

    def test_franka_filter_restarts_from_feedback(self) -> None:
        """The hosted model passes its digest check and reproduces its first targets after controller reset."""
        config = PolicyEnvConfig(self._data)
        spec = mg.RobotSpec(joint_space=list(FRANKA_JOINT_NAMES))
        bound = bind_policy(
            franka_open_drawer_binding(config),
            robot_spec=spec,
            joint_limits=dict.fromkeys(FRANKA_JOINT_NAMES, (-3.0, 3.0)),
        )
        defaults = config.joint_properties(FRANKA_JOINT_NAMES).default_positions
        feedback = mg.RobotState(
            spec,
            joints=mg.JointState.from_name(
                robot_joint_space=spec.joint_space,
                positions=(spec.joint_space, wp.array(defaults, dtype=wp.float32)),
                velocities=(spec.joint_space, wp.zeros(9, dtype=wp.float32)),
            ),
        )
        context = {
            "cabinet.joint_pos": [0.0],
            "cabinet.joint_vel": [0.0],
            "drawer_handle.position": [0.5, 0.0, 0.5],
            "end_effector.position": [0.3, 0.0, 0.4],
        }
        context = {name: np.asarray(value, dtype=np.float32) for name, value in context.items()}
        # The loader verifies the hosted bytes against the digest pinned in the spec.
        model = load_policy_model(self._artifact, bound, "cpu")
        try:
            controller = IsaacLabPolicyController(model, bound)
            self.assertTrue(controller.reset(estimated_state=feedback, t=0.0))
            first = controller.forward(estimated_state=feedback, t=0.0, context=context)
            controller.forward(estimated_state=feedback, t=0.02, context=context)
            self.assertTrue(controller.reset(estimated_state=feedback, t=0.0))
            replay = controller.forward(estimated_state=feedback, t=0.0, context=context)
            np.testing.assert_allclose(first.joints.positions.numpy(), replay.joints.positions.numpy(), atol=1e-6)
            targets = dict(zip(first.joints.position_names, first.joints.positions.numpy().reshape(-1)))
            for name, initial in zip(FRANKA_JOINT_NAMES[:7], defaults[:7]):
                self.assertLess(abs(targets[name] - initial), 0.06)
        finally:
            model.close()

    def test_arm_action_follows_the_exported_action_class(self) -> None:
        """The arm term mirrors the exported action class and refuses one the binding cannot decode."""
        exported = self._data["actions"]["arm_action"]
        arm = franka_open_drawer_binding(PolicyEnvConfig(self._data)).action_terms[0]
        self.assertEqual(arm.semantic, "joint_position_to_limits")
        self.assertEqual((arm.scale, arm.rescale_to_limits, arm.alpha), (1.0, True, 0.01))
        self.assertEqual((exported["scale"], exported["rescale_to_limits"], exported["alpha"]), (1.0, True, 0.01))

        exported["class_type"] = "isaaclab.envs.mdp.actions.joint_actions:JointPositionAction"
        config = PolicyEnvConfig(self._data)
        arm = franka_open_drawer_binding(config).action_terms[0]
        self.assertEqual(arm.semantic, "joint_position")
        self.assertEqual(arm.offsets, tuple(config.joint_properties(FRANKA_JOINT_NAMES).default_positions[:7]))
        self.assertIsNone(arm.alpha)

        exported["class_type"] = "isaaclab.envs.mdp.actions.joint_actions:JointEffortAction"
        with self.assertRaisesRegex(ValueError, "Unsupported Franka arm action: JointEffortAction"):
            franka_open_drawer_binding(PolicyEnvConfig(self._data))

    def test_incomplete_arm_action_is_refused_by_name(self) -> None:
        """A config without the arm action, or without its smoothing settings, names what is missing."""
        del self._data["actions"]["arm_action"]["alpha"]
        with self.assertRaisesRegex(ValueError, r"arm_action does not define \['alpha'\]"):
            franka_open_drawer_binding(PolicyEnvConfig(self._data))
        del self._data["actions"]["arm_action"]
        with self.assertRaisesRegex(ValueError, "does not define actions.arm_action"):
            franka_open_drawer_binding(PolicyEnvConfig(self._data))
