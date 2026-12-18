# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verify controller selection through typed state signals."""

from enum import Enum, IntEnum

import omni.kit.test
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation import (
    BaseController,
    ChainedController,
    CombinedController,
    RobotSpec,
    RobotState,
    SelectableController,
    SignalKey,
)


class _Mode(IntEnum):
    APPROACH = 0
    GRASP = 1


class _Controller(BaseController):
    def __init__(self, spec: RobotSpec) -> None:
        self._spec = spec
        self.resets: int = 0
        self.forwards: int = 0
        self.reset_succeeds: bool = True

    @property
    def robot_spec(self) -> RobotSpec:
        return self._spec

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        self.resets += 1
        return self.reset_succeeds

    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState:
        self.forwards += 1
        return setpoint_state if setpoint_state is not None else RobotState(self.robot_spec)


class TestSelectableSignals(omni.kit.test.AsyncTestCase):

    def test_composition_without_estimated_state(self) -> None:
        """Pass absent feedback through each composition to open-loop children."""
        spec = RobotSpec()
        first, second = _Controller(spec), _Controller(spec)
        controllers = (
            SelectableController({0: first, 1: second}, 0),
            CombinedController([first, second]),
            ChainedController([first, second]),
        )
        for controller in controllers:
            with self.subTest(controller=type(controller).__name__):
                self.assertTrue(controller.reset(t=0.0))
                result = controller.forward(t=0.0)
                self.assertIsNotNone(result)
                self.assertIs(result.robot_spec, spec)

    def test_switching_and_reset(self) -> None:
        """Read CPU/CUDA signals, reset on transitions only, and forward the complete setpoint."""
        key = SignalKey("phase", int)
        spec = RobotSpec(signals=[key])
        state = RobotState(spec)
        for device in wp.get_devices():
            with self.subTest(device=device):
                first, second = _Controller(spec), _Controller(spec)
                selector = SelectableController(
                    {_Mode.APPROACH: first, _Mode.GRASP: second},
                    _Mode.APPROACH,
                    selection_signal=key,
                )
                self.assertTrue(selector.reset(estimated_state=state, setpoint_state=None, t=0.0))
                self.assertEqual((first.resets, second.resets), (1, 0))
                selector.forward(estimated_state=state, setpoint_state=None, t=0.0)
                command = RobotState(spec, signals={key: wp.array([_Mode.GRASP], dtype=int, device=device)})
                self.assertIs(selector.forward(estimated_state=state, setpoint_state=command, t=1.0), command)
                self.assertEqual(selector.get_active_controller_enum(), _Mode.GRASP)
                self.assertEqual(second.resets, 1)
                selector.forward(estimated_state=state, setpoint_state=command, t=2.0)
                selector.forward(estimated_state=state, setpoint_state=state, t=3.0)
                selector.forward(estimated_state=state, setpoint_state=None, t=4.0)
                self.assertEqual(second.resets, 1)
                self.assertEqual(second.forwards, 4)
                self.assertTrue(selector.reset(estimated_state=state, setpoint_state=command, t=5.0))
                self.assertEqual(selector.get_active_controller_enum(), _Mode.APPROACH)
                self.assertEqual(first.resets, 2)

    def test_invalid_selection_does_not_switch(self) -> None:
        """Reject unknown values without dispatching or changing the active selection."""
        key = SignalKey("phase", int)
        spec = RobotSpec(signals=[key])
        child = _Controller(spec)
        selector = SelectableController({0: child}, 0, selection_signal=key)
        command = RobotState(spec, signals={key: wp.array([99], dtype=int, device="cpu")})
        self.assertIsNone(selector.forward(estimated_state=RobotState(spec), setpoint_state=command, t=0.0))
        self.assertEqual((child.resets, child.forwards), (0, 0))
        self.assertEqual(selector.get_active_controller_enum(), 0)
        with self.assertRaises(ValueError):
            selector.set_next_controller(0)

    def test_reset_failure(self) -> None:
        """Preserve the existing exception contract when a selected child fails reset."""
        key = SignalKey("phase", int)
        spec = RobotSpec(signals=[key])
        first, second = _Controller(spec), _Controller(spec)
        second.reset_succeeds = False
        selector = SelectableController({0: first, 1: second}, 0, selection_signal=key)
        command = RobotState(spec, signals={key: wp.array([1], dtype=int, device="cpu")})
        with self.assertRaises(RuntimeError):
            selector.forward(estimated_state=RobotState(spec), setpoint_state=command, t=0.0)
        self.assertEqual(second.forwards, 0)

    def test_constructor_validation(self) -> None:
        """Require declared scalar integer signals and representable integer option keys."""
        key = SignalKey("phase", int)
        spec = RobotSpec(signals=[key])
        child = _Controller(spec)
        for invalid in (SignalKey("other", int), SignalKey("phase", float), SignalKey("phase", int, (1,)), "phase"):
            with self.subTest(key=invalid), self.assertRaises(ValueError):
                SelectableController({0: child}, 0, selection_signal=invalid)
        for key in (SignalKey("phase", float), SignalKey("phase", int, (1,))):
            with self.subTest(key=key), self.assertRaises(ValueError):
                SelectableController({0: _Controller(RobotSpec(signals=[key]))}, 0, selection_signal=key)

        class PlainMode(Enum):
            APPROACH = 0

        for selection in ("approach", PlainMode.APPROACH, True):
            with self.subTest(selection=selection), self.assertRaises(TypeError):
                SelectableController({selection: child}, selection, selection_signal=spec.signals["phase"])
        for selection in (2**31, -(2**31) - 1):
            with self.subTest(selection=selection), self.assertRaises(ValueError):
                SelectableController({selection: child}, selection, selection_signal=spec.signals["phase"])
