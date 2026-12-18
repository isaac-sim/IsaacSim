# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Verify construction and graph execution of motion-generation controller structures."""

from __future__ import annotations

import json

import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import omni.usd
import warp as wp
from isaacsim.robot_motion.nodes import register_controller_factory, resolve_object, unregister_controller_factory
from isaacsim.robot_motion.nodes.impl.factories import construct_controller
from isaacsim.robot_motion.nodes.impl.runtime import ControllerRunner, joint_commands


class _CommandController(mg.BaseController):
    def __init__(
        self,
        *,
        robot_spec: mg.RobotSpec,
        joint: str,
        quantity: str,
        value: float,
        fail: bool = False,
        reset_result: bool = True,
    ) -> None:
        self._spec = robot_spec
        self.joint = joint
        self.quantity = quantity
        self.value = value
        self.fail = fail
        self.reset_result = reset_result
        self.resets = 0
        self.last_inputs = None

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared interface."""
        return self._spec

    def reset(self, **kwargs: object) -> bool:
        """Record initialization and return the configured result.

        Args:
            **kwargs: Runtime states, simulation time, and extra arguments.

        Returns:
            Whether this child can initialize.
        """
        self.resets += 1
        return self.reset_result

    def forward(self, **kwargs: object) -> mg.RobotState | None:
        """Record shared inputs and supply a disjoint joint quantity.

        Args:
            **kwargs: Runtime states, simulation time, and extra arguments.

        Returns:
            The configured sparse state, or None to exercise failure propagation.
        """
        self.last_inputs = kwargs
        if self.fail:
            return None
        return self.robot_spec.joint_state(
            **{self.quantity: ([self.joint], wp.array([self.value], dtype=wp.float32, device="cpu"))},
            as_robot_state=True,
        )


class TestControllerFactories(omni.kit.test.AsyncTestCase):
    """Bind CombinedController without reproducing its execution or merging implementation."""

    async def setUp(self) -> None:
        """Create a fresh stage and register a factory that tracks constructed children."""
        await omni.usd.get_context().new_stage_async()
        self.created = []
        self.runners = []
        self.spec = mg.RobotSpec(joint_space=["arm", "wheel", "gripper"])

        def factory(**kwargs: object) -> _CommandController:
            controller = _CommandController(**kwargs)
            self.created.append(controller)
            return controller

        register_controller_factory("test_combined_command", factory)

    async def tearDown(self) -> None:
        """Release controller ownership and temporary registrations."""
        for runner in self.runners:
            runner.close()
        unregister_controller_factory("test_combined_command")
        unregister_controller_factory("test_combined_foreign")
        await omni.usd.get_context().new_stage_async()

    def _recipe(self, joint: str, quantity: str, value: float, **kwargs: object) -> dict:
        """Describe one child using the public factory JSON schema.

        Args:
            joint: Controlled joint name.
            quantity: Position, velocity, or effort field.
            value: Desired command value.
            **kwargs: Additional test-controller options.

        Returns:
            A JSON-compatible child recipe.
        """
        return {
            "factory": "test_combined_command",
            "parameters": {"joint": joint, "quantity": quantity, "value": value, **kwargs},
        }

    def _mixed_recipe(self) -> dict:
        """Describe arm positions plus a nested wheel/gripper combination.

        Returns:
            Constructor parameters for a combined controller.
        """
        return {
            "controllers": [
                self._recipe("arm", "positions", 0.5),
                {
                    "factory": "combined",
                    "parameters": {
                        "controllers": [
                            self._recipe("wheel", "velocities", 2.0),
                            self._recipe("gripper", "efforts", 0.3),
                        ]
                    },
                },
            ]
        }

    def _runner(self) -> ControllerRunner:
        """Create a runner owned by this test.

        Returns:
            Runtime lifecycle adapter.
        """
        runner = ControllerRunner()
        self.runners.append(runner)
        return runner

    def test_nested_combination_preserves_inputs_outputs_and_lifecycle(self) -> None:
        """Construct actual CombinedControllers and let one runtime initialize and reset the tree."""
        controller = construct_controller("combined", self.spec, self._mixed_recipe())
        self.assertIsInstance(controller, mg.CombinedController)
        self.assertEqual(len(self.created), 3)
        self.assertEqual(len({id(child) for child in self.created}), 3)
        measured = mg.RobotState(self.spec)
        goal = mg.RobotState(self.spec)
        runner = self._runner()
        result = runner.step(controller, measured, goal, 1.0, arguments={"gain": 3})
        _, positions, velocities, efforts = joint_commands(result)
        for actual, expected in (
            (positions, [0.5, np.nan, np.nan]),
            (velocities, [np.nan, 2.0, np.nan]),
            (efforts, [np.nan, np.nan, 0.3]),
        ):
            np.testing.assert_allclose(actual, expected, equal_nan=True)
        for child in self.created:
            self.assertIs(child.robot_spec, self.spec)
            self.assertIs(child.last_inputs["estimated_state"], measured)
            self.assertIs(child.last_inputs["setpoint_state"], goal)
            self.assertEqual(child.last_inputs["t"], 1.0)
            self.assertEqual(child.last_inputs["gain"], 3)
            self.assertEqual(child.resets, 1)
        runner.step(controller, measured, goal, 2.0)
        self.assertTrue(all(child.resets == 1 for child in self.created))
        runner.step(controller, measured, goal, 3.0, reset=True)
        self.assertTrue(all(child.resets == 2 for child in self.created))
        runner.step(controller, measured, goal, 0.0)
        self.assertTrue(all(child.resets == 3 for child in self.created))

    def test_combination_supports_existing_builtin_factories(self) -> None:
        """Construct built-in child controllers with the shared full-robot spec."""
        spec = mg.RobotSpec(
            joint_space=["front_left", "front_right", "rear_left", "rear_right"], site_space=["control_point"]
        )
        recipes = [
            {
                "factory": "differential_drive",
                "parameters": {
                    "left_wheel_joint": side + "_left",
                    "right_wheel_joint": side + "_right",
                    "wheel_radius": 0.1,
                    "wheel_base": 0.4,
                    "device": "cpu",
                },
            }
            for side in ("front", "rear")
        ]
        controller = construct_controller("combined", spec, {"controllers": recipes})
        goal = spec.spatial_state(
            linear_velocities=wp.array([[0.2, 0, 0]], dtype=wp.float32, device="cpu"),
            angular_velocities=wp.array([[0, 0, 0]], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        result = self._runner().step(controller, None, goal, 0.0)
        np.testing.assert_allclose(result.joints.velocities.numpy(), [2, 2, 2, 2])

    def test_invalid_recipes_and_reserved_names_fail(self) -> None:
        """Reject malformed structures, unknown constructors, and attempts to override the shared spec."""
        valid = self._recipe("arm", "positions", 1.0)
        invalid = (
            [],
            {},
            {"controllers": None},
            {"controllers": []},
            {"controllers": [valid]},
            {"controllers": [valid, valid], "extra": 1},
            {"controllers": [valid, "test_combined_command"]},
            {"controllers": [valid, {}]},
            {"controllers": [valid, {"factory": []}]},
            {"controllers": [valid, {"factory": ""}]},
            {"controllers": [valid, {"factory": "missing"}]},
            {"controllers": [valid, {**valid, "extra": 1}]},
            {"controllers": [valid, {**valid, "parameters": []}]},
            {"controllers": [valid, {**valid, "parameters": {"robot_spec": None}}]},
        )
        for parameters in invalid:
            with self.subTest(parameters=parameters), self.assertRaises(ValueError):
                construct_controller("combined", self.spec, parameters)
        with self.assertRaises(ValueError):
            register_controller_factory("combined", _CommandController)
        # Omitted parameters are an empty object for a factory that needs only the spec.
        register_controller_factory(
            "test_combined_foreign",
            lambda **kwargs: _CommandController(
                robot_spec=mg.RobotSpec(joint_space=["other"]), joint="other", quantity="positions", value=0.0
            ),
        )
        with self.assertRaises(ValueError):
            construct_controller("combined", self.spec, {"controllers": [valid, {"factory": "test_combined_foreign"}]})

    def test_child_reset_failure_none_and_conflicts_produce_no_partial_result(self) -> None:
        """Keep the motion-generation structure's failure and conflict behavior."""
        first = self._recipe("arm", "positions", 0.5)
        for second in (
            self._recipe("wheel", "velocities", 2.0, reset_result=False),
            self._recipe("wheel", "velocities", 2.0, fail=True),
            self._recipe("arm", "positions", 1.0),
        ):
            controller = construct_controller("combined", self.spec, {"controllers": [first, second]})
            self.assertIsNone(self._runner().step(controller, None, None, 0.0))

    async def test_one_graph_runtime_caches_rebuilds_and_invalidates_combined_outputs(self) -> None:
        """Execute mixed commands through one runtime and invalidate output when a child conflicts."""
        keys = og.Controller.Keys
        prefix = "isaacsim.robot_motion.nodes."
        recipe = self._mixed_recipe()
        graph, nodes, _, _ = og.Controller.edit(
            {
                "graph_path": "/CombinedGraph",
                "evaluator_name": "execution",
                "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
            },
            {
                keys.CREATE_NODES: [
                    ("Impulse", "omni.graph.action.OnImpulseEvent"),
                    ("Spec", prefix + "CreateRobotSpec"),
                    ("Make", prefix + "CreateController"),
                    ("Goal", prefix + "ComposeRobotStateFromJointState"),
                    ("Run", prefix + "ControllerRuntime"),
                    ("Commands", prefix + "RobotStateToJointCommands"),
                ],
                keys.SET_VALUES: [
                    ("Impulse.inputs:onlyPlayback", False),
                    ("Spec.inputs:jointNames", self.spec.joint_space),
                    ("Make.inputs:factory", "combined"),
                    ("Make.inputs:parameters", json.dumps(recipe)),
                    ("Goal.inputs:names", ["arm"]),
                    ("Goal.inputs:positions", [0.2]),
                ],
                keys.CONNECT: [
                    ("Impulse.outputs:execOut", "Spec.inputs:execIn"),
                    ("Spec.outputs:execOut", "Make.inputs:execIn"),
                    ("Make.outputs:execOut", "Goal.inputs:execIn"),
                    ("Goal.outputs:execOut", "Run.inputs:execIn"),
                    ("Run.outputs:execOut", "Commands.inputs:execIn"),
                    ("Spec.outputs:robotSpec", "Make.inputs:robotSpec"),
                    ("Make.outputs:robotSpec", "Goal.inputs:robotSpec"),
                    ("Make.outputs:controller", "Run.inputs:controller"),
                    ("Goal.outputs:robotState", "Run.inputs:estimatedState"),
                    ("Goal.outputs:robotState", "Run.inputs:setpointState"),
                    ("Run.outputs:desiredState", "Commands.inputs:robotState"),
                ],
            },
        )
        await omni.kit.app.get_app().next_update_async()
        scope = (graph.get_path_to_graph(), nodes[2].get_graph_instance_id())
        impulse = og.Controller.attribute("Impulse.state:enableImpulse", graph_id=graph)
        controller_output = og.Controller.attribute("Make.outputs:controller", graph_id=graph)
        state_output = og.Controller.attribute("Run.outputs:desiredState", graph_id=graph)
        impulse.set(True)
        await og.Controller.evaluate(graph)
        first = resolve_object(controller_output.get(), scope, mg.BaseController)
        self.assertIsInstance(first, mg.CombinedController)
        self.assertEqual(len(self.created), 3)
        result = resolve_object(state_output.get(), scope, mg.RobotState, time=0.0)
        np.testing.assert_allclose(joint_commands(result)[1], [0.5, np.nan, np.nan], equal_nan=True)
        np.testing.assert_allclose(
            og.Controller.attribute("Commands.outputs:velocityCommand", graph_id=graph).get(),
            [np.nan, 2.0, np.nan],
            equal_nan=True,
        )

        # Changing only the goal preserves the entire constructed controller tree.
        og.Controller.attribute("Goal.inputs:positions", graph_id=graph).set([0.4])
        impulse.set(True)
        await og.Controller.evaluate(graph)
        self.assertIs(resolve_object(controller_output.get(), scope, mg.BaseController), first)
        self.assertEqual(len(self.created), 3)
        self.assertTrue(all(child.resets == 1 for child in self.created))

        # A nested child's constructor change rebuilds the tree and initializes the replacement.
        recipe["controllers"][1]["parameters"]["controllers"][0]["parameters"]["value"] = 4.0
        og.Controller.attribute("Make.inputs:parameters", graph_id=graph).set(json.dumps(recipe))
        impulse.set(True)
        await og.Controller.evaluate(graph)
        self.assertIsNot(resolve_object(controller_output.get(), scope, mg.BaseController), first)
        self.assertEqual(len(self.created), 6)
        self.assertTrue(all(child.resets == 1 for child in self.created[3:]))
        desired_handle = state_output.get()
        result = resolve_object(desired_handle, scope, mg.RobotState, time=0.0)
        np.testing.assert_allclose(joint_commands(result)[2], [np.nan, 4.0, np.nan], equal_nan=True)

        # A conflicting child must suppress the combined output, rather than apply the other children.
        recipe["controllers"][1]["parameters"]["controllers"][0] = self._recipe("arm", "positions", 1.0)
        og.Controller.attribute("Make.inputs:parameters", graph_id=graph).set(json.dumps(recipe))
        impulse.set(True)
        await og.Controller.evaluate(graph)
        self.assertEqual(state_output.get(), 0)
        with self.assertRaises(ValueError):
            resolve_object(desired_handle, scope, mg.RobotState)
