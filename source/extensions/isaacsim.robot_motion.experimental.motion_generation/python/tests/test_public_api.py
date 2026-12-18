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

"""Test the public API of the experimental.motion_generation extension."""

from __future__ import annotations

import inspect
from functools import partialmethod

import omni.kit.test

# The public API is frozen: this list must stay identical to the Kit extension it was relocated from.
_FROZEN_PUBLIC_API = [
    "BaseController",
    "SelectableController",
    "CombinedController",
    "ChainedController",
    "ObstacleConfiguration",
    "ObstacleRepresentation",
    "ObstacleStrategy",
    "Path",
    "SceneQuery",
    "TrackableApi",
    "Trajectory",
    "TrajectoryFollower",
    "JointState",
    "RobotState",
    "RobotSpec",
    "SignalKey",
    "SpatialState",
    "check_robot_state_specs",
    "combine_robot_states",
    "WorldBinding",
    "WorldInterface",
]


class TestPublicApi(omni.kit.test.AsyncTestCase):

    def test_public_import_path_and_frozen_all(self) -> None:
        """The public import path resolves and exposes the frozen ``__all__`` names in any order."""
        import isaacsim.robot_motion.experimental.motion_generation as motion_generation

        self.assertEqual(set(motion_generation.__all__), set(_FROZEN_PUBLIC_API))
        for symbol in _FROZEN_PUBLIC_API:
            self.assertTrue(hasattr(motion_generation, symbol), f"missing public symbol: {symbol}")

    def _check_controller_keyword_contract(self, controller_name: str, method_name: str) -> None:
        """Keep state inputs optional while requiring explicit keyword clock time."""
        import isaacsim.robot_motion.experimental.motion_generation as mg

        signature = inspect.signature(getattr(getattr(mg, controller_name), method_name))
        for name in ("estimated_state", "setpoint_state", "t"):
            self.assertIs(signature.parameters[name].kind, inspect.Parameter.KEYWORD_ONLY)
        for name in ("estimated_state", "setpoint_state"):
            self.assertIsNone(signature.parameters[name].default)
        self.assertIs(signature.parameters["t"].default, inspect.Parameter.empty)
        signature.bind(object(), t=0.0)
        with self.assertRaises(TypeError):
            signature.bind(object())
        with self.assertRaises(TypeError):
            signature.bind(object(), None, None, 0.0)

    test_controller_keyword_contract_basecontroller_forward = partialmethod(
        _check_controller_keyword_contract, "BaseController", "forward"
    )
    test_controller_keyword_contract_basecontroller_reset = partialmethod(
        _check_controller_keyword_contract, "BaseController", "reset"
    )
    test_controller_keyword_contract_selectablecontroller_forward = partialmethod(
        _check_controller_keyword_contract, "SelectableController", "forward"
    )
    test_controller_keyword_contract_selectablecontroller_reset = partialmethod(
        _check_controller_keyword_contract, "SelectableController", "reset"
    )
    test_controller_keyword_contract_combinedcontroller_forward = partialmethod(
        _check_controller_keyword_contract, "CombinedController", "forward"
    )
    test_controller_keyword_contract_combinedcontroller_reset = partialmethod(
        _check_controller_keyword_contract, "CombinedController", "reset"
    )
    test_controller_keyword_contract_chainedcontroller_forward = partialmethod(
        _check_controller_keyword_contract, "ChainedController", "forward"
    )
    test_controller_keyword_contract_chainedcontroller_reset = partialmethod(
        _check_controller_keyword_contract, "ChainedController", "reset"
    )
    test_controller_keyword_contract_trajectoryfollower_forward = partialmethod(
        _check_controller_keyword_contract, "TrajectoryFollower", "forward"
    )
    test_controller_keyword_contract_trajectoryfollower_reset = partialmethod(
        _check_controller_keyword_contract, "TrajectoryFollower", "reset"
    )

    def _check_composition_forwards_keyword_inputs(self, composition: str) -> None:
        """Exercise default states and explicit state/time/context forwarding to a child."""
        import isaacsim.robot_motion.experimental.motion_generation as mg

        spec = mg.RobotSpec()

        class RecordingController(mg.BaseController):
            def __init__(self) -> None:
                self.calls = []
                self.output = spec.state()

            @property
            def robot_spec(self) -> mg.RobotSpec:
                return spec

            def reset(
                self,
                *,
                estimated_state: mg.RobotState | None = None,
                setpoint_state: mg.RobotState | None = None,
                t: float,
                **kwargs: object,
            ) -> bool:
                self.calls.append(("reset", estimated_state, setpoint_state, t, kwargs))
                return True

            def forward(
                self,
                *,
                estimated_state: mg.RobotState | None = None,
                setpoint_state: mg.RobotState | None = None,
                t: float,
                **kwargs: object,
            ) -> mg.RobotState:
                self.calls.append(("forward", estimated_state, setpoint_state, t, kwargs))
                return self.output

        children = [RecordingController() for _ in range(1 if composition == "SelectableController" else 2)]
        controller_type = getattr(mg, composition)
        controller = (
            controller_type({0: children[0]}, 0) if composition == "SelectableController" else controller_type(children)
        )
        self.assertTrue(controller.reset(t=1.0))
        self.assertEqual(controller.forward(t=2.0).robot_spec, spec)
        for index, child in enumerate(children):
            forwarded_setpoint = children[index - 1].output if composition == "ChainedController" and index else None
            self.assertEqual(
                child.calls, [("reset", None, None, 1.0, {}), ("forward", None, forwarded_setpoint, 2.0, {})]
            )

        estimated, setpoint = spec.state(), spec.state()
        for child in children:
            child.calls.clear()
        self.assertTrue(controller.reset(estimated_state=estimated, setpoint_state=setpoint, t=3.0, context="reset"))
        self.assertIsNotNone(
            controller.forward(estimated_state=estimated, setpoint_state=setpoint, t=4.0, context="step")
        )
        for index, child in enumerate(children):
            forwarded_setpoint = (
                children[index - 1].output if composition == "ChainedController" and index else setpoint
            )
            self.assertEqual(
                child.calls,
                [
                    ("reset", estimated, setpoint, 3.0, {"context": "reset"}),
                    ("forward", estimated, forwarded_setpoint, 4.0, {"context": "step"}),
                ],
            )
        for method in (controller.reset, controller.forward):
            with self.assertRaises(TypeError):
                method()
            with self.assertRaises(TypeError):
                method(None, None, 0.0)

    test_composition_forwards_keyword_inputs_selectablecontroller = partialmethod(
        _check_composition_forwards_keyword_inputs, "SelectableController"
    )
    test_composition_forwards_keyword_inputs_combinedcontroller = partialmethod(
        _check_composition_forwards_keyword_inputs, "CombinedController"
    )
    test_composition_forwards_keyword_inputs_chainedcontroller = partialmethod(
        _check_composition_forwards_keyword_inputs, "ChainedController"
    )
