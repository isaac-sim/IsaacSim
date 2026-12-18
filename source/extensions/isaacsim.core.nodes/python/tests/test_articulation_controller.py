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

"""Verify joint selection, command conditioning, NaN handling, and atomic validation of articulation commands."""

import asyncio
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.graph.core as og
import omni.graph.core.tests as ogts
import omni.kit.test
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.nodes.ogn.python.nodes.OgnIsaacArticulationController import (
    OgnIsaacArticulationController,
    OgnIsaacArticulationControllerInternalState,
)
from isaacsim.storage.native import get_assets_root_path_async


class TestArticulationControllerWrapper(omni.kit.test.AsyncTestCase):
    """Verify controller compute errors without building a full OmniGraph."""

    # ----------------------------------------------------------------------
    async def test_initialization_exception_logs_error_with_prim_path(self) -> None:
        """Test that initialization errors include the prim path."""

        class FakeInputs:
            robotPath = "/BadRobot"
            targetPrim = []
            jointNames = []
            jointIndices = []
            positionCommand = []
            velocityCommand = []
            effortCommand = []
            positionScale = []
            positionOffset = []
            positionLimit = []
            velocityScale = []
            velocityOffset = []
            velocityLimit = []
            effortScale = []
            effortOffset = []
            effortLimit = []

        class FakeState:
            initialized = False
            prim_path = None

            def initialize_controller(self) -> None:
                raise RuntimeError("init failed")

        class FakeDb:
            def __init__(self) -> None:
                self.inputs = FakeInputs()
                self.per_instance_state = FakeState()
                self.errors = []
                self.warnings = []

            def log_error(self, message: Any) -> None:
                self.errors.append(message)

            def log_warn(self, message: Any) -> None:
                self.warnings.append(message)

        db = FakeDb()

        self.assertFalse(OgnIsaacArticulationController.compute(db))
        self.assertEqual(db.warnings, [])
        self.assertEqual(len(db.errors), 1)
        self.assertIn("/BadRobot", db.errors[0])
        self.assertIn("init failed", db.errors[0])

    # ----------------------------------------------------------------------
    async def test_command_mismatch_logs_actionable_error_and_does_not_apply_partial_targets(self) -> None:
        """Verify a width mismatch rejects the whole command instead of applying partial targets."""

        class FakeInputs:
            robotPath = "/Robot"
            targetPrim = []
            jointNames = []
            jointIndices = []
            positionCommand = [0.1, 0.2]
            velocityCommand = []
            effortCommand = [0.3]
            positionScale = []
            positionOffset = []
            positionLimit = []
            velocityScale = []
            velocityOffset = []
            velocityLimit = []
            effortScale = []
            effortOffset = []
            effortLimit = []

        class FakeArticulation:
            def __init__(self) -> None:
                self.position_targets = []
                self.velocity_targets = []
                self.efforts = []

            def set_dof_position_targets(self, *args: Any, **kwargs: Any) -> None:
                self.position_targets.append((args, kwargs))

            def set_dof_velocity_targets(self, *args: Any, **kwargs: Any) -> None:
                self.velocity_targets.append((args, kwargs))

            def set_dof_efforts(self, *args: Any, **kwargs: Any) -> None:
                self.efforts.append((args, kwargs))

        class FakeDb:
            def __init__(self, state: Any) -> None:
                self.inputs = FakeInputs()
                self.per_instance_state = state
                self.errors = []
                self.warnings = []

            def log_error(self, message: Any) -> None:
                self.errors.append(message)

            def log_warn(self, message: Any) -> None:
                self.warnings.append(message)

        state = OgnIsaacArticulationControllerInternalState.__new__(OgnIsaacArticulationControllerInternalState)
        state.initialized = True
        state.prim_path = "/Robot"
        state.joint_names = None
        state.joint_indices = [1, 2]
        state.joint_picked = True
        state.articulation = FakeArticulation()
        db = FakeDb(state)

        self.assertFalse(OgnIsaacArticulationController.compute(db))
        self.assertEqual(db.warnings, [])
        self.assertEqual(len(db.errors), 1)
        self.assertIn("/Robot", db.errors[0])
        self.assertIn("effortCommand", db.errors[0])
        self.assertIn("1", db.errors[0])
        self.assertIn("2", db.errors[0])
        self.assertEqual(state.articulation.position_targets, [])
        self.assertEqual(state.articulation.velocity_targets, [])
        self.assertEqual(state.articulation.efforts, [])


class TestArticulationControllerConditioning(omni.kit.test.AsyncTestCase):
    """Verify command conditioning and atomic validation without a physics backend."""

    @staticmethod
    def _make_state(joint_indices: list[int] | None = None) -> OgnIsaacArticulationControllerInternalState:
        """Create an initialized controller with a recording articulation.

        Args:
            joint_indices: Selected joints, or None for all three joints.

        Returns:
            Controller state whose articulation records target writes.
        """
        state = OgnIsaacArticulationControllerInternalState.__new__(OgnIsaacArticulationControllerInternalState)
        state.initialized = True
        state.prim_path = "/Robot"
        state.joint_names = None
        state.joint_indices = joint_indices
        state.joint_picked = True
        state.articulation = Mock(num_dofs=3)
        return state

    async def test_scalar_and_per_joint_settings_for_each_channel(self) -> None:
        """Apply affine transformation before symmetric clipping for every command channel."""
        channels = (
            ("position", "set_dof_position_targets"),
            ("velocity", "set_dof_velocity_targets"),
            ("effort", "set_dof_efforts"),
        )
        for channel_index, (channel, setter_name) in enumerate(channels):
            for scale, offset, limit, expected in (
                ([2], [1], [5], [-5, 5, 5]),
                ([1, -2, 0], [0, 1, 2], [2, 2, 0], [-2, -2, 0]),
            ):
                with self.subTest(channel=channel, scale=scale):
                    state = self._make_state([4, 0, 2])
                    commands = [[], [], []]
                    commands[channel_index] = [-4, 2, 10]
                    settings = {f"{channel}_scale": scale, f"{channel}_offset": offset, f"{channel}_limit": limit}
                    self.assertTrue(state.apply_action(*commands, **settings))
                    setter = getattr(state.articulation, setter_name)
                    setter.assert_called_once()
                    np.testing.assert_array_equal(setter.call_args.args[0], expected)
                    np.testing.assert_array_equal(setter.call_args.kwargs["dof_indices"], [4, 0, 2])

    async def test_nan_mask_preserves_selected_joint_settings(self) -> None:
        """Keep per-joint scales, offsets, and asymmetric bounds aligned after skipping NaN commands."""
        state = self._make_state([4, 0, 2])
        command = np.array([10.0, np.nan, -10.0])
        self.assertTrue(
            state.apply_action(
                [],
                [],
                command,
                effort_scale=[2, 3, -1],
                effort_offset=[1, 2, 3],
                effort_limit=[-2, 5, -4, 6, 1, 9],
            )
        )
        (values,) = state.articulation.set_dof_efforts.call_args.args
        np.testing.assert_array_equal(values, [5, 9])
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.kwargs["dof_indices"], [4, 2])
        np.testing.assert_array_equal(command, [10, np.nan, -10])

    async def test_all_nan_commands_do_not_write_targets(self) -> None:
        """Leave targets unchanged when every command entry is NaN."""
        state = self._make_state([2, 0])
        self.assertTrue(state.apply_action([np.nan, np.nan], [], [], position_scale=[2], position_limit=[1, 2]))
        state.articulation.set_dof_position_targets.assert_not_called()
        state.articulation.set_dof_velocity_targets.assert_not_called()
        state.articulation.set_dof_efforts.assert_not_called()

    async def test_scalar_all_joint_command_uses_per_joint_settings(self) -> None:
        """Broadcast an all-joint scalar command before applying distinct settings."""
        state = self._make_state()
        self.assertTrue(state.apply_action([], [], [2], effort_scale=[1, 2, 3], effort_limit=[1, 3, 5]))
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [1, 3, 5])

    async def test_explicit_joint_selection_keeps_strict_command_width(self) -> None:
        """Reject scalar commands for multiple explicitly selected joints even when conditioning is enabled."""
        state = self._make_state([2, 0])
        self.assertFalse(state.apply_action([], [], [2], effort_scale=[1]))
        self.assertEqual(state.articulation.mock_calls, [])

    async def test_two_joint_limit_array_is_symmetric_and_single_joint_pair_is_asymmetric(self) -> None:
        """Resolve limit encodings without treating two per-joint bounds as a shared interval."""
        state = self._make_state([2, 0])
        self.assertTrue(state.apply_action([], [], [-10, 10], effort_limit=[2, 4]))
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [-2, 4])
        state = self._make_state([0])
        self.assertTrue(state.apply_action([], [], [-10], effort_limit=[1, 4]))
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [1])

    async def test_invalid_settings_reject_all_channels(self) -> None:
        """Reject invalid settings on any channel before writing any targets."""
        invalid_settings = (
            ("scale", [1, 2]),
            ("offset", [1, 2]),
            ("limit", [1, 2, 3, 4]),
            ("limit", [-1]),
            ("scale", [np.inf]),
            ("offset", [np.nan]),
            ("limit", [np.nan]),
            ("limit", [2, 1, -1, 1, -2, 2]),
        )
        input_suffixes = {"scale": "Scale", "offset": "Offset", "limit": "Limit"}
        for channel in ("position", "velocity", "effort"):
            for setting, values in invalid_settings:
                with self.subTest(channel=channel, setting=setting, values=values):
                    state = self._make_state([2, 0, 1])
                    settings = {f"{channel}_{setting}": values}
                    self.assertFalse(state.apply_action([1, 2, 3], [4, 5, 6], [7, 8, 9], **settings))
                    self.assertEqual(state.articulation.mock_calls, [])
                    self.assertIn("/Robot", state.command_error_message)
                    self.assertIn(channel + input_suffixes[setting], state.command_error_message)

    async def test_nonfinite_results_are_rejected_unless_clipped_to_finite_values(self) -> None:
        """Reject unbounded overflow while allowing finite limits to bound infinite affine results."""
        for command in ([np.inf, -np.inf, 1], [1e308, -1e308, 1]):
            with self.subTest(command=command):
                state = self._make_state([2, 0, 1])
                self.assertFalse(state.apply_action([1, 2, 3], [], command, effort_scale=[2]))
                self.assertEqual(state.articulation.mock_calls, [])
                self.assertTrue(state.apply_action([], [], command, effort_scale=[2], effort_limit=[5]))
                np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [5, -5, 2])
        state = self._make_state([0])
        self.assertFalse(state.apply_action([], [], [np.inf], effort_scale=[0], effort_limit=[5]))
        self.assertEqual(state.articulation.mock_calls, [])

    async def test_conditioned_targets_must_fit_backend_float32(self) -> None:
        """Prevent a finite double from becoming infinite when converted to the backend target dtype."""
        state = self._make_state([0])
        self.assertFalse(state.apply_action([], [], [1e38], effort_scale=[10]))
        self.assertEqual(state.articulation.mock_calls, [])
        self.assertTrue(state.apply_action([], [], [1e38], effort_scale=[10], effort_limit=[5]))
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [5])

    async def test_empty_settings_preserve_unbounded_commands_and_ignore_unused_channel_settings(self) -> None:
        """Keep default infinity behavior and ignore configuration for absent commands."""
        state = self._make_state([2, 0])
        self.assertTrue(state.apply_action([], [], [np.inf, -np.inf], position_scale=[np.nan]))
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [np.inf, -np.inf])
        self.assertTrue(state.apply_action([], [], [1, 2], effort_limit=[-np.inf, np.inf, -np.inf, np.inf]))
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [1, 2])

    async def test_joint_names_preserve_per_joint_limit_order(self) -> None:
        """Resolve joint names before aligning per-joint limits with the selected DOFs."""
        state = self._make_state()
        state.articulation.get_dof_indices.return_value.numpy.return_value = np.array([2, 0])
        inputs = SimpleNamespace(robotPath="/Robot", targetPrim=[], jointNames=["wheel", "hip"], jointIndices=[])
        for channel in ("position", "velocity", "effort"):
            setattr(inputs, f"{channel}Command", [])
            for suffix in ("Scale", "Offset", "Limit"):
                setattr(inputs, channel + suffix, [])
        inputs.effortCommand = [10, -10]
        inputs.effortLimit = [2, 4]
        db = SimpleNamespace(inputs=inputs, per_instance_state=state, log_error=Mock())

        self.assertTrue(OgnIsaacArticulationController.compute(db))
        state.articulation.get_dof_indices.assert_called_once_with(["wheel", "hip"])
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [2, -4])
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.kwargs["dof_indices"], [2, 0])
        db.log_error.assert_not_called()

    async def test_compute_reads_current_settings_on_each_update(self) -> None:
        """Forward all conditioning inputs and use changed values without rebuilding controller state."""
        state = self._make_state([2, 0])
        inputs = SimpleNamespace(robotPath="/Robot", targetPrim=[], jointNames=[], jointIndices=[])
        for channel in ("position", "velocity", "effort"):
            setattr(inputs, f"{channel}Command", [10, -10])
            setattr(inputs, f"{channel}Scale", [2])
            setattr(inputs, f"{channel}Offset", [1])
            setattr(inputs, f"{channel}Limit", [4, 5])
        db = SimpleNamespace(inputs=inputs, per_instance_state=state, log_error=Mock())
        self.assertTrue(OgnIsaacArticulationController.compute(db))
        for setter_name in ("set_dof_position_targets", "set_dof_velocity_targets", "set_dof_efforts"):
            np.testing.assert_array_equal(getattr(state.articulation, setter_name).call_args.args[0], [4, -5])
        inputs.effortScale = [0]
        inputs.effortOffset = [3]
        self.assertTrue(OgnIsaacArticulationController.compute(db))
        np.testing.assert_array_equal(state.articulation.set_dof_efforts.call_args.args[0], [3, 3])
        db.log_error.assert_not_called()


class TestArticulationControllerNode(ogts.OmniGraphTestCase):
    """Verify articulation controller graph behavior on a loaded Franka articulation."""

    async def setUp(self) -> None:
        """Set up  test environment, to be torn down when done."""
        await omni.usd.get_context().new_stage_async()
        # add franka robot for test
        assets_root_path = await get_assets_root_path_async()
        if assets_root_path is None:
            carb.log_error("Could not find Isaac Sim assets folder")
            return
        await stage_utils.open_stage_async(
            assets_root_path + "/Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda"
        )

    # ----------------------------------------------------------------------
    async def tearDown(self) -> None:
        """Get rid of temporary data used by the test."""
        await omni.kit.app.get_app().next_update_async()
        while omni.usd.get_context().get_stage_loading_status()[2] > 0:
            print("tearDown, assets still loading, waiting to finish...")
            await asyncio.sleep(1.0)
        await omni.kit.app.get_app().next_update_async()
        return

    # ----------------------------------------------------------------------
    async def test_effort_conditioning_ports_and_live_updates_ogn(self) -> None:
        """Bound commanded efforts through graph inputs and keep conditioning settings across stop/play."""
        graph, _, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("ArticulationController.inputs:robotPath", "/panda"),
                    ("ArticulationController.inputs:jointIndices", [1, 2]),
                    ("ArticulationController.inputs:positionScale", [1]),
                    ("ArticulationController.inputs:positionOffset", [0]),
                    ("ArticulationController.inputs:positionLimit", [2]),
                    ("ArticulationController.inputs:velocityScale", [1]),
                    ("ArticulationController.inputs:velocityOffset", [0]),
                    ("ArticulationController.inputs:velocityLimit", [2]),
                    ("ArticulationController.inputs:effortCommand", [3, -3]),
                    ("ArticulationController.inputs:effortScale", [2]),
                    ("ArticulationController.inputs:effortOffset", [1]),
                    ("ArticulationController.inputs:effortLimit", [2, 4]),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                ],
            },
        )
        robot = Articulation("/panda")
        app_utils.play()
        await app_utils.update_app_async(steps=2)
        await og.Controller.evaluate(graph)
        np.testing.assert_allclose(robot.get_dof_efforts(dof_indices=[1, 2]).numpy()[0], [2, -4])

        node_path = "/ActionGraph/ArticulationController"
        og.Controller.attribute("inputs:effortLimit", node_path).set([1])
        await og.Controller.evaluate(graph)
        np.testing.assert_allclose(robot.get_dof_efforts(dof_indices=[1, 2]).numpy()[0], [1, -1])

        app_utils.stop()
        await app_utils.update_app_async(steps=1)
        for attribute, expected in (("effortScale", [2]), ("effortOffset", [1]), ("effortLimit", [1])):
            np.testing.assert_array_equal(og.Controller.attribute(f"inputs:{attribute}", node_path).get(), expected)
        self.assertEqual(np.size(og.Controller.attribute("inputs:effortCommand", node_path).get()), 0)
        og.Controller.attribute("inputs:effortCommand", node_path).set([3, -3])
        app_utils.play()
        await app_utils.update_app_async(steps=2)
        await og.Controller.evaluate(graph)
        np.testing.assert_allclose(robot.get_dof_efforts(dof_indices=[1, 2]).numpy()[0], [1, -1])

    # ----------------------------------------------------------------------
    async def test_joint_name_ogn(self) -> None:
        """Verify position commands are applied to joints selected by name."""
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("JointNameArray", "omni.graph.nodes.ConstructArray"),
                    ("JointCommandArray", "omni.graph.nodes.ConstructArray"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.CREATE_ATTRIBUTES: [
                    ("JointCommandArray.inputs:input1", "double"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("JointNameArray.inputs:arraySize", 2),
                    ("JointNameArray.inputs:arrayType", "token[]"),
                    ("JointNameArray.inputs:input0", "panda_joint2"),
                    ("JointNameArray.inputs:input1", "panda_joint3"),
                    ("JointCommandArray.inputs:arraySize", 2),
                    ("JointCommandArray.inputs:arrayType", "double[]"),
                    ("JointCommandArray.inputs:input0", -1.0),
                    ("JointCommandArray.inputs:input1", 1.2),
                    ("ArticulationController.inputs:robotPath", "/panda"),
                ],
                og.Controller.Keys.CREATE_ATTRIBUTES: [
                    ("JointNameArray.inputs:input1", "token"),
                    ("JointCommandArray.inputs:input1", "double"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("JointNameArray.outputs:array", "ArticulationController.inputs:jointNames"),
                    ("JointCommandArray.outputs:array", "ArticulationController.inputs:positionCommand"),
                ],
            },
        )

        await og.Controller.evaluate(test_graph)

        # check where the joints are after evaluate
        robot = Articulation("/panda")
        app_utils.play()
        await app_utils.update_app_async(steps=120)

        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 1], -1.0, delta=0.001)
        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 2], 1.2, delta=0.002)

    # ----------------------------------------------------------------------
    async def test_joint_index_ogn(self) -> None:
        """Verify position commands are applied to joints selected by index."""
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Joint1Index", "omni.graph.nodes.ConstantInt"),
                    ("Joint2Index", "omni.graph.nodes.ConstantInt"),
                    ("JointIndexArray", "omni.graph.nodes.ConstructArray"),
                    ("Joint1Position", "omni.graph.nodes.ConstantDouble"),
                    ("Joint2Position", "omni.graph.nodes.ConstantDouble"),
                    ("JointCommandArray", "omni.graph.nodes.ConstructArray"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.CREATE_ATTRIBUTES: [
                    ("JointIndexArray.inputs:input1", "int"),
                    ("JointCommandArray.inputs:input1", "double"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("Joint1Index.inputs:value", 1),
                    ("Joint2Index.inputs:value", 2),
                    ("Joint1Position.inputs:value", -1.0),
                    ("Joint2Position.inputs:value", 1.2),
                    ("JointIndexArray.inputs:arraySize", 2),
                    ("JointCommandArray.inputs:arraySize", 2),
                    ("ArticulationController.inputs:robotPath", "/panda"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("Joint1Index.inputs:value", "JointIndexArray.inputs:input0"),
                    ("Joint2Index.inputs:value", "JointIndexArray.inputs:input1"),
                    ("JointIndexArray.outputs:array", "ArticulationController.inputs:jointIndices"),
                    ("Joint1Position.inputs:value", "JointCommandArray.inputs:input0"),
                    ("Joint2Position.inputs:value", "JointCommandArray.inputs:input1"),
                    ("JointCommandArray.outputs:array", "ArticulationController.inputs:positionCommand"),
                ],
            },
        )

        await og.Controller.evaluate(test_graph)

        # check where the joints are after evaluate
        robot = Articulation("/panda")
        app_utils.play()
        await app_utils.update_app_async(steps=120)

        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 1], -1.0, delta=0.002)
        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 2], 1.2, delta=0.002)

    # ----------------------------------------------------------------------
    async def test_short_command_fails_for_explicit_joint_selection_mismatch(self) -> None:
        """Verify a command shorter than the explicit joint selection fails with a mismatch error."""
        state = OgnIsaacArticulationControllerInternalState.__new__(OgnIsaacArticulationControllerInternalState)
        state.initialized = True
        state.joint_indices = [1, 2]
        command = [0.0]

        command_valid, resolved_indices = state._resolve_command_indices(command)

        self.assertFalse(command_valid)
        self.assertEqual(resolved_indices, state.joint_indices)
        self.assertFalse(state.apply_action(command, [], []))

    # ----------------------------------------------------------------------
    async def test_invalid_command_does_not_apply_partial_targets(self) -> None:
        """Verify an invalid command input prevents other command targets from being written."""

        class FakeArticulation:
            def __init__(self) -> None:
                self.position_targets = []
                self.velocity_targets = []
                self.efforts = []

            def set_dof_position_targets(self, *args: Any, **kwargs: Any) -> None:
                self.position_targets.append((args, kwargs))

            def set_dof_velocity_targets(self, *args: Any, **kwargs: Any) -> None:
                self.velocity_targets.append((args, kwargs))

            def set_dof_efforts(self, *args: Any, **kwargs: Any) -> None:
                self.efforts.append((args, kwargs))

        state = OgnIsaacArticulationControllerInternalState.__new__(OgnIsaacArticulationControllerInternalState)
        state.initialized = True
        state.joint_indices = [1, 2]
        state.articulation = FakeArticulation()

        self.assertFalse(state.apply_action([0.1, 0.2], [], [0.3]))
        self.assertEqual(state.articulation.position_targets, [])
        self.assertEqual(state.articulation.velocity_targets, [])
        self.assertEqual(state.articulation.efforts, [])

    # ----------------------------------------------------------------------
    async def test_nan_command_filters_to_finite_entries(self) -> None:
        """Verify NaN command entries are skipped while finite entries are applied."""
        state = OgnIsaacArticulationControllerInternalState.__new__(OgnIsaacArticulationControllerInternalState)
        command = np.array([0.1, np.nan, 0.3])

        resolved_command, resolved_indices = state._filter_finite_command(command, [1, 2, 3])

        self.assertTrue(np.array_equal(resolved_command, np.array([0.1, 0.3])))
        self.assertTrue(np.array_equal(resolved_indices, np.array([1, 3])))

    # ----------------------------------------------------------------------
    async def test_full_array_no_index_ogn(self) -> None:
        """Verify full-width commands apply to all DOFs when no joint selection is provided."""
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Joint1Position", "omni.graph.nodes.ConstantDouble"),
                    ("Joint2Position", "omni.graph.nodes.ConstantDouble"),
                    ("JointCommandArray", "omni.graph.nodes.ConstructArray"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.CREATE_ATTRIBUTES: [
                    ("JointCommandArray.inputs:input1", "double"),
                    ("JointCommandArray.inputs:input2", "double"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("Joint1Position.inputs:value", -1.0),
                    ("Joint2Position.inputs:value", 1.2),
                    ("JointCommandArray.inputs:arraySize", 9),
                    ("ArticulationController.inputs:robotPath", "/panda"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("Joint1Position.inputs:value", "JointCommandArray.inputs:input1"),
                    ("Joint2Position.inputs:value", "JointCommandArray.inputs:input2"),
                    ("JointCommandArray.outputs:array", "ArticulationController.inputs:positionCommand"),
                ],
            },
        )

        await og.Controller.evaluate(test_graph)

        # check where the joints are after evaluate
        robot = Articulation("/panda")
        app_utils.play()
        await app_utils.update_app_async(steps=120)

        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 1], -1.0, delta=0.01)
        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 2], 1.2, delta=0.003)

    # ----------------------------------------------------------------------
    async def test_single_joint_name_ogn(self) -> None:
        """Verify a one-element command applies to a single joint selected by name."""
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Joint1Name", "omni.graph.nodes.ConstantToken"),
                    ("JointNameArray", "omni.graph.nodes.ConstructArray"),
                    ("Joint1Position", "omni.graph.nodes.ConstantDouble"),
                    ("JointCommandArray", "omni.graph.nodes.ConstructArray"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("Joint1Name.inputs:value", "panda_joint3"),
                    ("Joint1Position.inputs:value", 1.7),
                    ("JointNameArray.inputs:arraySize", 1),
                    ("JointCommandArray.inputs:arraySize", 1),
                    ("ArticulationController.inputs:robotPath", "/panda"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("Joint1Name.inputs:value", "JointNameArray.inputs:input0"),
                    ("JointNameArray.outputs:array", "ArticulationController.inputs:jointNames"),
                    ("Joint1Position.inputs:value", "JointCommandArray.inputs:input0"),
                    ("JointCommandArray.outputs:array", "ArticulationController.inputs:positionCommand"),
                ],
            },
        )

        await og.Controller.evaluate(test_graph)

        # check where the joints are after evaluate
        robot = Articulation("/panda")
        app_utils.play()
        await app_utils.update_app_async(steps=120)

        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 2], 1.7, delta=0.002)
        self.assertGreater(abs(robot.get_dof_positions().numpy()[0, 3] - 1.7), 0.1)

    # ----------------------------------------------------------------------
    async def test_single_joint_index_ogn(self) -> None:
        """Verify a one-element command applies to a single joint selected by index."""
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Joint1Index", "omni.graph.nodes.ConstantInt"),
                    ("JointIndexArray", "omni.graph.nodes.ConstructArray"),
                    ("Joint1Position", "omni.graph.nodes.ConstantDouble"),
                    ("JointCommandArray", "omni.graph.nodes.ConstructArray"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("Joint1Index.inputs:value", 2),
                    ("Joint1Position.inputs:value", 1.7),
                    ("JointIndexArray.inputs:arraySize", 1),
                    ("JointCommandArray.inputs:arraySize", 1),
                    ("ArticulationController.inputs:robotPath", "/panda"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("Joint1Index.inputs:value", "JointIndexArray.inputs:input0"),
                    ("JointIndexArray.outputs:array", "ArticulationController.inputs:jointIndices"),
                    ("Joint1Position.inputs:value", "JointCommandArray.inputs:input0"),
                    ("JointCommandArray.outputs:array", "ArticulationController.inputs:positionCommand"),
                ],
            },
        )

        await og.Controller.evaluate(test_graph)

        # check where the joints are after evaluate
        robot = Articulation("/panda")
        app_utils.play()
        await app_utils.update_app_async(steps=120)

        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 2], 1.7, delta=0.002)
        self.assertGreater(abs(robot.get_dof_positions().numpy()[0, 3] - 1.7), 0.002)

    # ----------------------------------------------------------------------
    async def test_single_joint_index_zero_ogn(self) -> None:
        """Verify jointIndices=[0] selects only DOF 0, not all DOFs.

        Regression test: np.asarray([0]).any() is False, which previously caused
        the "no indices provided" branch to be taken and the command to be
        broadcast to every DOF instead of just DOF 0.
        """
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Joint1Index", "omni.graph.nodes.ConstantInt"),
                    ("JointIndexArray", "omni.graph.nodes.ConstructArray"),
                    ("Joint1Position", "omni.graph.nodes.ConstantDouble"),
                    ("JointCommandArray", "omni.graph.nodes.ConstructArray"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("Joint1Index.inputs:value", 0),
                    ("Joint1Position.inputs:value", 1.7),
                    ("JointIndexArray.inputs:arraySize", 1),
                    ("JointCommandArray.inputs:arraySize", 1),
                    ("ArticulationController.inputs:robotPath", "/panda"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("Joint1Index.inputs:value", "JointIndexArray.inputs:input0"),
                    ("JointIndexArray.outputs:array", "ArticulationController.inputs:jointIndices"),
                    ("Joint1Position.inputs:value", "JointCommandArray.inputs:input0"),
                    ("JointCommandArray.outputs:array", "ArticulationController.inputs:positionCommand"),
                ],
            },
        )

        await og.Controller.evaluate(test_graph)

        # check where the joints are after evaluate
        robot = Articulation("/panda")
        app_utils.play()
        await app_utils.update_app_async(steps=120)

        self.assertAlmostEqual(robot.get_dof_positions().numpy()[0, 0], 1.7, delta=0.002)
        self.assertGreater(abs(robot.get_dof_positions().numpy()[0, 1] - 1.7), 0.002)

    # ----------------------------------------------------------------------
    async def test_joint_indices_different_shape(self) -> None:
        """Verify differently shaped joint index inputs still select the intended DOFs."""
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Joint1Index", "omni.graph.nodes.ConstantInt"),
                    ("JointIndexArray", "omni.graph.nodes.ConstructArray"),
                    ("Joint1Position", "omni.graph.nodes.ConstantDouble"),
                    ("JointCommandArray", "omni.graph.nodes.ConstructArray"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("Joint1Index.inputs:value", 2),
                    ("Joint1Position.inputs:value", 1.7),
                    ("JointIndexArray.inputs:arraySize", 1),
                    ("JointCommandArray.inputs:arraySize", 1),
                    ("ArticulationController.inputs:robotPath", "/panda"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                    ("Joint1Index.inputs:value", "JointIndexArray.inputs:input0"),
                    ("JointIndexArray.outputs:array", "ArticulationController.inputs:jointIndices"),
                    ("Joint1Position.inputs:value", "JointCommandArray.inputs:input0"),
                    ("JointCommandArray.outputs:array", "ArticulationController.inputs:positionCommand"),
                ],
            },
        )

        # Initialize robot
        robot = Articulation("/panda")
        app_utils.play()
        await og.Controller.evaluate(test_graph)
        await app_utils.update_app_async(steps=120)

        # Store initial joint positions
        initial_position = robot.get_dof_positions().numpy()[0, 2]

        # Access nodes directly by their paths
        articulation_controller_node = "/ActionGraph/ArticulationController"
        joint1_position_node = "/ActionGraph/Joint1Position"

        # Change the joint position value directly
        og.Controller.attribute("inputs:value", joint1_position_node).set(0.5)

        # Update the joint indices to have a different shape but same content
        current_indices = og.Controller.attribute("inputs:jointIndices", articulation_controller_node).get()
        # Reshape to 1D if it's not already
        reshaped_indices = current_indices.reshape(-1)
        og.Controller.attribute("inputs:jointIndices", articulation_controller_node).set(reshaped_indices)

        # Evaluate the graph again with the updated values
        await og.Controller.evaluate(test_graph)
        await app_utils.update_app_async(steps=120)

        new_position = robot.get_dof_positions().numpy()[0, 2]

        self.assertNotAlmostEqual(initial_position, new_position, delta=0.01)
        self.assertAlmostEqual(new_position, 0.5, delta=0.01)
