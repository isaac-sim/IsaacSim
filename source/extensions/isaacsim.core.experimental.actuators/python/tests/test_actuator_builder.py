# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Test the parsed-specification boundary with the real Newton builder on CPU."""

from __future__ import annotations

import warnings
from unittest.mock import patch

import omni.kit.test
from isaacsim.core.experimental.actuators.impl import articulation_actuators
from isaacsim.core.experimental.actuators.impl.articulation_actuators import _add_actuator_from_spec
from newton import ModelBuilder
from newton.actuators import (
    ActuatorControlPD,
    ActuatorParsed,
    ClampingMaxEffort,
    ClampingPositionBased,
    CommandInterfaceDelay,
)


class _CustomClamping(ClampingMaxEffort):
    """Represent a registered clamping subclass unknown to the Isaac Sim adapter."""


class _CustomDelay(CommandInterfaceDelay):
    """Represent a delay that must not silently become a built-in delay."""


class TestActuatorBuilder(omni.kit.test.AsyncTestCase):
    """Verify parameter preservation and unsupported component diagnostics."""

    def test_runtime_without_deprecated_newton_aliases(self) -> None:
        """Load the actuator runtime without deprecated Newton symbols."""
        with patch.object(articulation_actuators, "_RUNTIME_LOADED", False), warnings.catch_warnings():
            warnings.simplefilter("error", DeprecationWarning)
            articulation_actuators._ensure_runtime()

    def test_builder_without_deprecated_newton_aliases(self) -> None:
        """Preserve canonical delay components without accessing deprecated aliases."""
        from newton.actuators import CommandInterfaceDelay

        builder = self._builder_with_dofs(1)
        spec = ActuatorParsed(
            ActuatorControlPD, {"kp": 1.0, "kd": 0.0}, [(CommandInterfaceDelay, {"delay_steps": 2, "max_delay": 4})]
        )
        with warnings.catch_warnings():
            warnings.simplefilter("error", DeprecationWarning)
            _add_actuator_from_spec(builder, spec, index=0)
        actuator = builder.finalize(device="cpu").actuators[0]
        self.assertIsInstance(actuator.command_interface, CommandInterfaceDelay)
        self.assertEqual(actuator.command_interface.delay_steps.numpy().tolist(), [2])
        self.assertEqual(actuator.command_interface.buf_depth, 4)

    def test_preserves_custom_clamping_and_batches_parameters(self) -> None:
        """Keep component classes, order, shared tables, and per-DOF values through grouping."""
        builder = self._builder_with_dofs(5)
        for index, gain, delay in ((4, 10.0, 1), (1, 20.0, 3)):
            spec = ActuatorParsed(
                control_class=ActuatorControlPD,
                control_kwargs={"kp": gain, "kd": 1.0},
                component_specs=[
                    (_CustomClamping, {"max_effort": gain}),
                    (CommandInterfaceDelay, {"delay_steps": delay}),
                    (ClampingPositionBased, {"lookup_positions": [0.0, 1.0], "lookup_efforts": [30.0, 10.0]}),
                ],
                target_path=f"/Robot/joint{index}",
            )
            _add_actuator_from_spec(builder, spec, index=index)

        model = builder.finalize(device="cpu")
        self.assertEqual(len(model.actuators), 1)
        actuator = model.actuators[0]
        self.assertEqual(actuator.indices.numpy().tolist(), [4, 1])
        self.assertEqual(actuator.control.kp.numpy().tolist(), [10.0, 20.0])
        self.assertEqual(actuator.command_interface.delay_steps.numpy().tolist(), [1, 3])
        self.assertEqual([type(component) for component in actuator.clamping], [_CustomClamping, ClampingPositionBased])
        self.assertEqual(actuator.clamping[0].max_effort.numpy().tolist(), [10.0, 20.0])

    def test_accepts_drive_without_optional_components(self) -> None:
        """Leave optional stages absent when the parsed specification has none."""
        builder = self._builder_with_dofs(1)
        _add_actuator_from_spec(builder, ActuatorParsed(ActuatorControlPD, {"kp": 1.0, "kd": 0.0}), index=0)
        actuator = builder.finalize(device="cpu").actuators[0]
        self.assertIsNone(actuator.command_interface)
        self.assertEqual(actuator.clamping, [])

    def test_rejects_unrepresentable_components_before_mutating_builder(self) -> None:
        """Reject unknown component kinds and custom delays instead of changing their semantics."""
        for component_class in (object, _CustomDelay):
            with self.subTest(component_class=component_class):
                builder = ModelBuilder()
                spec = ActuatorParsed(
                    ActuatorControlPD,
                    {"kp": 1.0, "kd": 0.0},
                    [(component_class, {"delay_steps": 2})],
                    "/Robot/joint",
                )
                with self.assertRaisesRegex(TypeError, "/Robot/joint.*unsupported component"):
                    _add_actuator_from_spec(builder, spec, index=0)
                self.assertFalse(builder.finalize(device="cpu").actuators)

    def test_rejects_multiple_delays(self) -> None:
        """Do not silently keep only the last delay stage."""
        builder = ModelBuilder()
        spec = ActuatorParsed(
            ActuatorControlPD,
            {"kp": 1.0, "kd": 0.0},
            [(CommandInterfaceDelay, {"delay_steps": 1}), (CommandInterfaceDelay, {"delay_steps": 2})],
        )
        with self.assertRaisesRegex(ValueError, "multiple delay"):
            _add_actuator_from_spec(builder, spec, index=0)
        self.assertFalse(builder.finalize(device="cpu").actuators)

    def test_rejects_invalid_or_unrepresentable_delay_parameters(self) -> None:
        """Validate delay parameters rather than losing missing or unsupported values."""
        for parameters in ({}, {"delay_steps": -1}, {"delay_steps": 2, "custom_parameter": 1}):
            with self.subTest(parameters=parameters):
                builder = self._builder_with_dofs(1)
                spec = ActuatorParsed(ActuatorControlPD, {"kp": 1.0, "kd": 0.0}, [(CommandInterfaceDelay, parameters)])
                with self.assertRaises(ValueError):
                    _add_actuator_from_spec(builder, spec, index=0)
                self.assertFalse(builder.finalize(device="cpu").actuators)

    @staticmethod
    def _builder_with_dofs(count: int) -> ModelBuilder:
        """Build a chain with valid actuator targets for Newton's index validation.

        Args:
            count: Number of revolute joints and scalar degrees of freedom.

        Returns:
            Builder containing one articulation with the requested joints.
        """
        builder = ModelBuilder()
        parent = -1
        joints = []
        for index in range(count):
            child = builder.add_link(label=f"link{index}")
            builder.add_shape_box(child, hx=0.1, hy=0.1, hz=0.1)
            joints.append(builder.add_joint_revolute(parent=parent, child=child, label=f"joint{index}"))
            parent = child
        builder.add_articulation(joints)
        return builder
