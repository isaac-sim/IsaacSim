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

"""Verify mixed-command graphs, lifecycle isolation, sparse outputs, and failure propagation."""

from __future__ import annotations

import json
from importlib import import_module
from unittest.mock import patch

import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import omni.usd
import warp as wp
from isaacsim.robot_motion.nodes import (
    ObjectSlot,
    register_controller_factory,
    resolve_object,
    unregister_controller_factory,
)
from isaacsim.robot_motion.nodes.impl.runtime import ControllerRunner, joint_commands


class _EchoController(mg.BaseController):
    def __init__(self, robot_spec: mg.RobotSpec) -> None:
        self._spec = robot_spec
        self.resets = 0
        self.reset_result = True
        self.fail = False
        self.last_inputs = None

    @property
    def robot_spec(self) -> mg.RobotSpec:
        return self._spec

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        self.resets += 1
        return self.reset_result

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> mg.RobotState | None:
        self.last_inputs = estimated_state, setpoint_state, t, kwargs
        if self.fail:
            raise RuntimeError("Test controller failure")
        return setpoint_state


class TestControllerRuntime(omni.kit.test.AsyncTestCase):
    """Exercise controller ownership and state preservation without simulation assets."""

    def setUp(self) -> None:
        """Create isolated test resources."""
        self.spec = mg.RobotSpec(joint_space=["arm", "wheel", "gripper"])
        self.controller = _EchoController(self.spec)
        self.runner = ControllerRunner()

    def tearDown(self) -> None:
        """Release test resources."""
        self.runner.close()

    def test_reset_edges_rewind_replacement_and_failed_reset(self) -> None:
        """Reset edges rewind replacement and failed reset."""
        self.runner.step(self.controller, None, None, 0.0)
        self.runner.step(self.controller, None, None, 1.0)
        self.assertEqual(self.controller.resets, 1)
        self.runner.step(self.controller, None, None, 2.0, reset=True)
        self.runner.step(self.controller, None, None, 3.0, reset=True)
        self.assertEqual(self.controller.resets, 2)
        self.runner.step(self.controller, None, None, 0.0)
        self.assertEqual(self.controller.resets, 3)
        replacement = _EchoController(self.spec)
        replacement.reset_result = False
        self.assertIsNone(self.runner.step(replacement, None, None, 0.0))
        replacement.reset_result = True
        self.runner.step(replacement, None, None, 0.1)
        self.assertEqual(replacement.resets, 2)

    def test_signals_and_optional_states_pass_through_without_copying(self) -> None:
        """Signals and optional states pass through without copying."""
        key = mg.SignalKey("mode", dtype=int)
        spec = mg.RobotSpec(signals=[key])
        controller = _EchoController(spec)
        state = mg.RobotState(spec, signals={key: wp.array([2], dtype=int, device="cpu")})
        result = self.runner.step(controller, None, state, 0.0, arguments={"gain": 3})
        self.assertIs(result, state)
        self.assertIs(controller.last_inputs[1].signals[key], state.signals[key])
        self.assertEqual(controller.last_inputs[3], {"gain": 3})

    def test_shared_controller_rejected_until_owner_closes(self) -> None:
        """Shared controller rejected until owner closes."""
        self.runner.step(self.controller, None, None, 0.0)
        other = ControllerRunner()
        try:
            with self.assertRaises(ValueError):
                other.step(self.controller, None, None, 0.0)
            self.runner.close()
            other.step(self.controller, None, None, 0.1)
        finally:
            other.close()

    def test_failure_forces_reset_before_retry(self) -> None:
        """Failure forces reset before retry."""
        self.controller.fail = True
        with self.assertRaises(RuntimeError):
            self.runner.step(self.controller, None, None, 0.0)
        self.controller.fail = False
        self.runner.step(self.controller, None, None, 0.1)
        self.assertEqual(self.controller.resets, 2)

    def test_invalid_spec_and_reserved_arguments_fail(self) -> None:
        """Invalid spec and reserved arguments fail."""
        foreign = mg.RobotState(mg.RobotSpec(joint_space=["other"]))
        with self.assertRaises(ValueError):
            self.runner.step(self.controller, foreign, None, 0.0)
        with self.assertRaises(ValueError):
            self.runner.step(self.controller, None, None, 0.0, arguments={"t": 1})

    def test_sparse_mixed_commands_preserve_zero_and_absence(self) -> None:
        """Sparse mixed commands preserve zero and absence."""
        state = self.spec.joint_state(
            positions=(["arm"], wp.array([0.0], device="cpu")),
            velocities=(["wheel"], wp.array([2.0], device="cpu")),
            efforts=(["gripper"], wp.array([0.3], device="cpu")),
            as_robot_state=True,
        )
        names, positions, velocities, efforts = joint_commands(state)
        self.assertEqual(names, self.spec.joint_space)
        np.testing.assert_allclose(positions, [0, np.nan, np.nan], equal_nan=True)
        np.testing.assert_allclose(velocities, [np.nan, 2, np.nan], equal_nan=True)
        np.testing.assert_allclose(efforts, [np.nan, np.nan, 0.3], equal_nan=True)
        self.assertTrue(all(a.size == 0 for a in joint_commands(mg.RobotState(self.spec))[1:]))

    def test_handles_reject_foreign_stale_and_retired_values(self) -> None:
        """Handles reject foreign stale and retired values."""
        slot = ObjectSlot(("/Graph", 1))
        try:
            state = mg.RobotState(self.spec)
            handle = slot.publish(state, time=1.0)
            self.assertIs(resolve_object(handle, slot.scope, mg.RobotState, time=1.0), state)
            for scope, time in ((slot.scope, 2.0), (("/Graph", 2), 1.0)):
                with self.assertRaises(ValueError):
                    resolve_object(handle, scope, mg.RobotState, time=time)
            slot.close()
            with self.assertRaises(ValueError):
                resolve_object(handle, slot.scope, mg.RobotState)
            self.assertNotEqual(slot.publish(state, time=2.0), handle)
        finally:
            slot.close()


class TestControllerGraphs(omni.kit.test.AsyncTestCase):
    """Evaluate generated nodes together in an actual execution graph."""

    async def setUp(self) -> None:
        """Create isolated test resources."""
        await omni.usd.get_context().new_stage_async()
        register_controller_factory("test_echo", _EchoController)

    async def tearDown(self) -> None:
        """Release test resources."""
        unregister_controller_factory("test_echo")
        await omni.usd.get_context().new_stage_async()

    async def test_focused_composers_match_spec_helpers_and_invalidate_failed_outputs(self) -> None:
        """Preserve named subsets and all supported quantities, and retire output on invalid input."""
        keys = og.Controller.Keys
        prefix = "isaacsim.robot_motion.nodes."
        spec = mg.RobotSpec(joint_space=["arm", "gripper"], site_space=["base", "tool"])
        cases = (
            (
                "ComposeRobotStateFromJointState",
                "joint_state",
                "joints",
                ["gripper"],
                {"positions": [0.0], "velocities": [2.0], "efforts": [0.3]},
            ),
            (
                "ComposeRobotStateFromSpatialState",
                "spatial_state",
                "sites",
                ["tool"],
                {
                    "positions": [[1.0, 2.0, 3.0]],
                    "orientations": [[1.0, 0.0, 0.0, 0.0]],
                    "linearVelocities": [[0.0, 0.2, 0.0]],
                    "angularVelocities": [[0.0, 0.0, 0.5]],
                    "forces": [[1.0, 0.0, 0.0]],
                    "moments": [[0.0, 0.0, 0.1]],
                    "forcePositions": [[0.1, 0.0, 0.0]],
                },
            ),
        )
        for node_type, helper, field, names, quantities in cases:
            with self.subTest(node_type=node_type):
                graph, nodes, _, _ = og.Controller.edit(
                    {
                        "graph_path": "/" + node_type,
                        "evaluator_name": "execution",
                        "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
                    },
                    {
                        keys.CREATE_NODES: [
                            ("Impulse", "omni.graph.action.OnImpulseEvent"),
                            ("Spec", prefix + "CreateRobotSpec"),
                            ("Compose", prefix + node_type),
                        ],
                        keys.SET_VALUES: [
                            ("Impulse.inputs:onlyPlayback", False),
                            ("Spec.inputs:jointNames", spec.joint_space),
                            ("Spec.inputs:siteNames", spec.site_space),
                            ("Compose.inputs:names", names),
                            ("Compose.inputs:time", 2.0),
                        ]
                        + [("Compose.inputs:" + pin, values) for pin, values in quantities.items()],
                        keys.CONNECT: [
                            ("Impulse.outputs:execOut", "Spec.inputs:execIn"),
                            ("Spec.outputs:execOut", "Compose.inputs:execIn"),
                            ("Spec.outputs:robotSpec", "Compose.inputs:robotSpec"),
                        ],
                    },
                )
                await omni.kit.app.get_app().next_update_async()
                impulse = og.Controller.attribute("Impulse.state:enableImpulse", graph_id=graph)
                impulse.set(True)
                await og.Controller.evaluate(graph)
                database_name = "Ogn" + node_type + "Database"
                database = getattr(import_module(prefix + "ogn." + database_name), database_name)
                scope = database.per_instance_internal_state(nodes[2]).scope
                output = og.Controller.attribute("Compose.outputs:robotState", graph_id=graph)
                handle = output.get()
                actual = resolve_object(handle, scope, mg.RobotState, time=2.0)
                fields = {
                    "linearVelocities": "linear_velocities",
                    "angularVelocities": "angular_velocities",
                    "forcePositions": "force_positions",
                }
                expected = getattr(spec, helper)(
                    names=names,
                    as_robot_state=True,
                    **{
                        fields.get(pin, pin): wp.array(values, dtype=wp.float32, device="cpu")
                        for pin, values in quantities.items()
                    },
                )
                self.assertEqual(actual.robot_spec, spec)
                for pin in quantities:
                    quantity = fields.get(pin, pin)
                    np.testing.assert_allclose(
                        getattr(getattr(actual, field), quantity).numpy(),
                        getattr(getattr(expected, field), quantity).numpy(),
                    )
                np.testing.assert_array_equal(
                    getattr(actual, field).valid_array.numpy(), getattr(expected, field).valid_array.numpy()
                )
                self.assertIsNone(actual.sites if field == "joints" else actual.joints)
                with self.assertRaises(ValueError):
                    resolve_object(handle, scope, mg.RobotState, time=3.0)

                # Empty names select the complete space in spec order.
                og.Controller.attribute("Compose.inputs:names", graph_id=graph).set([])
                for pin, values in quantities.items():
                    og.Controller.attribute("Compose.inputs:" + pin, graph_id=graph).set(values * 2)
                impulse.set(True)
                await og.Controller.evaluate(graph)
                complete = resolve_object(output.get(), scope, mg.RobotState, time=2.0)
                for pin, values in quantities.items():
                    quantity = fields.get(pin, pin)
                    np.testing.assert_allclose(getattr(getattr(complete, field), quantity).numpy(), values * 2)

                # Failed composition must not leave the previous successful state available.
                og.Controller.attribute("Compose.inputs:names", graph_id=graph).set(["missing"])
                impulse.set(True)
                with patch.object(database, "log_error") as log_error:
                    await og.Controller.evaluate(graph)
                    log_error.assert_called_once()
                self.assertEqual(output.get(), 0)
                with self.assertRaises(ValueError):
                    resolve_object(handle, scope, mg.RobotState, time=2.0)

                # The focused helpers require at least one nonempty quantity.
                og.Controller.attribute("Compose.inputs:names", graph_id=graph).set([])
                for pin in quantities:
                    og.Controller.attribute("Compose.inputs:" + pin, graph_id=graph).set([])
                impulse.set(True)
                with patch.object(database, "log_error") as log_error:
                    await og.Controller.evaluate(graph)
                    log_error.assert_called_once()
                self.assertEqual(output.get(), 0)

    async def test_composer_rejects_stale_base_feedback_before_runtime(self) -> None:
        """Reject untimed or stale measurements without refreshing their time or running the controller."""
        keys = og.Controller.Keys
        prefix = "isaacsim.robot_motion.nodes."
        spec = mg.RobotSpec(joint_space=["arm"], site_space=["tool"])
        measurements = (
            spec.joint_state(positions=wp.array([0.4], device="cpu"), as_robot_state=True),
            spec.spatial_state(positions=wp.array([[1.0, 2.0, 3.0]], device="cpu"), as_robot_state=True),
        )
        database_name = "OgnComposeRobotStateDatabase"
        database = getattr(import_module(prefix + "ogn." + database_name), database_name)
        for index, measured in enumerate(measurements):
            graph, nodes, _, _ = og.Controller.edit(
                {
                    "graph_path": "/Feedback" + str(index),
                    "evaluator_name": "execution",
                    "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
                },
                {
                    keys.CREATE_NODES: [
                        ("Impulse", "omni.graph.action.OnImpulseEvent"),
                        ("Compose", prefix + "ComposeRobotState"),
                        ("Run", prefix + "ControllerRuntime"),
                    ],
                    keys.SET_VALUES: [
                        ("Impulse.inputs:onlyPlayback", False),
                        ("Compose.inputs:jointVelocities", [0.3]),
                    ],
                    keys.CONNECT: [
                        ("Impulse.outputs:execOut", "Compose.inputs:execIn"),
                        ("Compose.outputs:execOut", "Run.inputs:execIn"),
                        ("Compose.outputs:robotState", "Run.inputs:estimatedState"),
                        ("Compose.outputs:robotState", "Run.inputs:setpointState"),
                    ],
                },
            )
            await omni.kit.app.get_app().next_update_async()
            scope = database.per_instance_internal_state(nodes[1]).scope
            spec_slot, base_slot, controller_slot = (ObjectSlot(scope) for _ in range(3))
            controller = _EchoController(spec)
            output = og.Controller.attribute("Compose.outputs:robotState", graph_id=graph)
            desired = og.Controller.attribute("Run.outputs:desiredState", graph_id=graph)
            impulse = og.Controller.attribute("Impulse.state:enableImpulse", graph_id=graph)
            try:
                og.Controller.attribute("Compose.inputs:robotSpec", graph_id=graph).set(spec_slot.publish(spec))
                og.Controller.attribute("Run.inputs:controller", graph_id=graph).set(
                    controller_slot.publish(controller)
                )
                composed_handle = None
                for source_time, current_time, valid in (
                    (None, 1.0, False),
                    (0.0, 1.0, False),
                    (1.0, 1.0, True),
                    (1.0, 2.0, False),
                    (2.0, 2.0, True),
                ):
                    with self.subTest(measurements=index, source_time=source_time, current_time=current_time):
                        og.Controller.attribute("Compose.inputs:baseState", graph_id=graph).set(
                            base_slot.publish(measured, time=source_time)
                        )
                        for name in ("Compose", "Run"):
                            og.Controller.attribute(name + ".inputs:time", graph_id=graph).set(current_time)
                        previous_inputs = controller.last_inputs
                        impulse.set(True)
                        with patch.object(database, "log_error") as log_error:
                            await og.Controller.evaluate(graph)
                        if valid:
                            log_error.assert_not_called()
                            composed_handle = output.get()
                            result = resolve_object(composed_handle, scope, mg.RobotState, time=current_time)
                            self.assertIs(controller.last_inputs[0], result)
                            self.assertEqual(controller.last_inputs[2], current_time)
                            self.assertIs(
                                resolve_object(desired.get(), scope, mg.RobotState, time=current_time), result
                            )
                            np.testing.assert_allclose(result.joints.velocities.numpy(), [0.3])
                            field = "joints" if index == 0 else "sites"
                            np.testing.assert_allclose(
                                getattr(result, field).positions.numpy(), getattr(measured, field).positions.numpy()
                            )
                        else:
                            log_error.assert_called_once()
                            self.assertIn("current simulation time", log_error.call_args[0][0])
                            self.assertEqual(output.get(), 0)
                            self.assertIs(controller.last_inputs, previous_inputs)
                            if composed_handle is not None:
                                with self.assertRaises(ValueError):
                                    resolve_object(composed_handle, scope, mg.RobotState)
                                with self.assertRaises(ValueError):
                                    resolve_object(desired.get(), scope, mg.RobotState, time=current_time)
            finally:
                for slot in (spec_slot, base_slot, controller_slot):
                    slot.close()

    async def test_three_controllers_merge_position_velocity_and_effort(self) -> None:
        """Three controllers merge position velocity and effort."""
        keys = og.Controller.Keys
        prefix = "isaacsim.robot_motion.nodes."
        create = [("Impulse", "omni.graph.action.OnImpulseEvent"), ("Spec", prefix + "CreateRobotSpec")]
        values = [("Spec.inputs:jointNames", ["arm", "wheel", "gripper"]), ("Impulse.inputs:onlyPlayback", False)]
        connect = [("Impulse.outputs:execOut", "Spec.inputs:execIn")]
        for name, joint, field, value in (
            ("Arm", "arm", "jointPositions", 0.0),
            ("Wheel", "wheel", "jointVelocities", 2.0),
            ("Grip", "gripper", "jointEfforts", 0.3),
        ):
            create.extend(
                [
                    (name + "Make", prefix + "CreateController"),
                    (name + "Goal", prefix + "ComposeRobotState"),
                    (name + "Run", prefix + "ControllerRuntime"),
                ]
            )
            values.extend(
                [
                    (name + "Make.inputs:factory", "test_echo"),
                    (name + "Goal.inputs:jointNames", [joint]),
                    (name + "Goal.inputs:" + field, [value]),
                ]
            )
            connect.extend(
                [
                    ("Spec.outputs:robotSpec", name + "Make.inputs:robotSpec"),
                    ("Spec.outputs:robotSpec", name + "Goal.inputs:robotSpec"),
                    (name + "Make.outputs:controller", name + "Run.inputs:controller"),
                    (name + "Goal.outputs:robotState", name + "Run.inputs:setpointState"),
                ]
            )
        create.extend(
            [
                ("MergeA", prefix + "MergeRobotStates"),
                ("MergeB", prefix + "MergeRobotStates"),
                ("Commands", prefix + "RobotStateToJointCommands"),
            ]
        )
        connect.extend(
            [
                ("ArmRun.outputs:desiredState", "MergeA.inputs:stateA"),
                ("WheelRun.outputs:desiredState", "MergeA.inputs:stateB"),
                ("MergeA.outputs:robotState", "MergeB.inputs:stateA"),
                ("GripRun.outputs:desiredState", "MergeB.inputs:stateB"),
                ("MergeB.outputs:robotState", "Commands.inputs:robotState"),
            ]
        )
        chain = [
            "Spec",
            "ArmMake",
            "ArmGoal",
            "ArmRun",
            "WheelMake",
            "WheelGoal",
            "WheelRun",
            "GripMake",
            "GripGoal",
            "GripRun",
            "MergeA",
            "MergeB",
            "Commands",
        ]
        connect.extend((a + ".outputs:execOut", b + ".inputs:execIn") for a, b in zip(chain, chain[1:]))
        graph, _, _, _ = og.Controller.edit(
            {
                "graph_path": "/Test",
                "evaluator_name": "execution",
                "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
            },
            {keys.CREATE_NODES: create, keys.SET_VALUES: values, keys.CONNECT: connect},
        )
        await omni.kit.app.get_app().next_update_async()
        # Explicitly trigger the head node; execution ordering is part of this test.
        og.Controller.set(og.Controller.attribute("Impulse.state:enableImpulse", graph_id=graph), True)
        await og.Controller.evaluate(graph)
        read = lambda pin: og.Controller.get(og.Controller.attribute("Commands.outputs:" + pin, graph_id=graph))
        self.assertEqual(list(read("jointNames")), ["arm", "wheel", "gripper"])
        np.testing.assert_allclose(read("positionCommand"), [0, np.nan, np.nan], equal_nan=True)
        np.testing.assert_allclose(read("velocityCommand"), [np.nan, 2, np.nan], equal_nan=True)
        np.testing.assert_allclose(read("effortCommand"), [np.nan, np.nan, 0.3], equal_nan=True)

        # On a later tick, a missing required producer must not replay a prior command.
        og.Controller.set(og.Controller.attribute("MergeB.inputs:time", graph_id=graph), 1.0)
        og.Controller.set(og.Controller.attribute("Impulse.state:enableImpulse", graph_id=graph), True)
        from isaacsim.robot_motion.nodes.ogn.OgnMergeRobotStatesDatabase import OgnMergeRobotStatesDatabase

        with patch.object(OgnMergeRobotStatesDatabase, "log_error") as log_error:
            await og.Controller.evaluate(graph)
            log_error.assert_called_once()
        self.assertEqual(og.Controller.get(og.Controller.attribute("MergeB.outputs:robotState", graph_id=graph)), 0)

    async def test_differential_construction_and_spatial_setpoint(self) -> None:
        """Construct a differential-drive controller through the generic factory and execute a spatial setpoint."""
        keys = og.Controller.Keys
        prefix = "isaacsim.robot_motion.nodes."
        graph, _, _, _ = og.Controller.edit(
            {
                "graph_path": "/Drive",
                "evaluator_name": "execution",
                "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
            },
            {
                keys.CREATE_NODES: [
                    ("Impulse", "omni.graph.action.OnImpulseEvent"),
                    ("Spec", prefix + "CreateRobotSpec"),
                    ("Make", prefix + "CreateController"),
                    ("Goal", prefix + "ComposeRobotStateFromSpatialState"),
                    ("Run", prefix + "ControllerRuntime"),
                    ("Commands", prefix + "RobotStateToJointCommands"),
                ],
                keys.SET_VALUES: [
                    ("Impulse.inputs:onlyPlayback", False),
                    ("Spec.inputs:jointNames", ["left", "right"]),
                    ("Spec.inputs:siteNames", ["control_point"]),
                    ("Make.inputs:factory", "differential_drive"),
                    (
                        "Make.inputs:parameters",
                        json.dumps(
                            {
                                "left_wheel_joint": "left",
                                "right_wheel_joint": "right",
                                "wheel_radius": 0.03,
                                "wheel_base": 0.2,
                            }
                        ),
                    ),
                    ("Goal.inputs:linearVelocities", [[0.1, 0, 0]]),
                    ("Goal.inputs:angularVelocities", [[0, 0, 0.1]]),
                ],
                keys.CONNECT: [
                    ("Impulse.outputs:execOut", "Spec.inputs:execIn"),
                    ("Spec.outputs:execOut", "Make.inputs:execIn"),
                    ("Make.outputs:execOut", "Goal.inputs:execIn"),
                    ("Goal.outputs:execOut", "Run.inputs:execIn"),
                    ("Run.outputs:execOut", "Commands.inputs:execIn"),
                    ("Spec.outputs:robotSpec", "Make.inputs:robotSpec"),
                    ("Spec.outputs:robotSpec", "Goal.inputs:robotSpec"),
                    ("Make.outputs:controller", "Run.inputs:controller"),
                    ("Goal.outputs:robotState", "Run.inputs:setpointState"),
                    ("Run.outputs:desiredState", "Commands.inputs:robotState"),
                ],
            },
        )
        await omni.kit.app.get_app().next_update_async()
        og.Controller.attribute("/Drive/Impulse.state:enableImpulse").set(True)
        await og.Controller.evaluate(graph)
        np.testing.assert_allclose(
            og.Controller.attribute("/Drive/Commands.outputs:velocityCommand").get(),
            [3.0, 11.0 / 3.0],
            rtol=1e-5,
        )
        self.assertEqual(len(og.Controller.attribute("/Drive/Commands.outputs:positionCommand").get()), 0)
