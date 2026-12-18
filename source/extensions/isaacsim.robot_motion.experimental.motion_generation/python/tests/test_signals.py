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

"""Verify typed signal declarations, state validation, and combination."""

from dataclasses import FrozenInstanceError
from enum import IntEnum

import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation import (
    JointState,
    RobotSpec,
    RobotState,
    SignalKey,
    combine_robot_states,
)


class TestSignals(omni.kit.test.AsyncTestCase):
    """Exercise signals through the public state API."""

    def test_signal_declarations(self) -> None:
        """Keep declarations immutable and compare keys by name, dtype, and shape."""
        key = SignalKey("camera/rgb", wp.uint8, (3, 4, 5))
        other = SignalKey("camera/rgb", wp.uint8, (3, 4, 5))
        self.assertIsNot(key, other)
        self.assertEqual(key, key)
        self.assertEqual(key, other)
        self.assertEqual(hash(key), hash(other))
        self.assertEqual(len({key, other}), 1)
        self.assertNotEqual(key, "camera/rgb")
        self.assertNotEqual(key, SignalKey("other", wp.uint8, (3, 4, 5)))
        self.assertNotEqual(key, SignalKey("camera/rgb", wp.float32, (3, 4, 5)))
        self.assertNotEqual(key, SignalKey("camera/rgb", wp.uint8, (3, 5, 4)))
        with self.assertRaises(FrozenInstanceError):
            key.name = "renamed"
        declarations = [key]
        spec = RobotSpec(signals=declarations)
        declarations.clear()
        spec.signals.clear()
        self.assertIs(spec.signals[key.name], key)
        self.assertEqual(RobotSpec().signals, {})

    def test_builtin_dtype_aliases(self) -> None:
        """Normalize built-in types for equality, hashing, and state validation."""
        for alias, canonical in ((int, wp.int32), (float, wp.float32)):
            with self.subTest(dtype=alias):
                key = SignalKey("value", alias)
                equivalent = SignalKey("value", canonical)
                self.assertIs(key.dtype, canonical)
                self.assertEqual(key, equivalent)
                self.assertEqual(hash(key), hash(equivalent))
                spec = RobotSpec(signals=[key])
                self.assertEqual(spec, RobotSpec(signals=[equivalent]))
                values = wp.array([1], dtype=alias, device="cpu")
                state = RobotState(spec, signals={equivalent: values})
                self.assertIs(state.signals[key], values)

    def test_int_enum_signal(self) -> None:
        """Accept IntEnum values directly in an integer Warp signal."""

        class Mode(IntEnum):
            GRASP = 1

        key = SignalKey("selection", int)
        state = RobotState(RobotSpec(signals=[key]), signals={key: wp.array([Mode.GRASP], dtype=int, device="cpu")})
        self.assertEqual(state.signals[key].numpy().tolist(), [Mode.GRASP])

    def test_invalid_declarations(self) -> None:
        """Reject unsupported types, shapes, and duplicate declarations."""
        for name in ("", None, 1):
            with self.subTest(name=name), self.assertRaises(ValueError):
                SignalKey(name, wp.float32)
        for dtype in (str, np.float32, wp.vec3, "float32", None):
            with self.subTest(dtype=dtype), self.assertRaises(ValueError):
                SignalKey("value", dtype)
        for shape in ([3], (0,), (-1,), (True,), (1.5,), (1, 1, 1, 1), None):
            with self.subTest(shape=shape), self.assertRaises(ValueError):
                SignalKey("value", wp.float32, shape)
        key = SignalKey("value", wp.float32)
        for signals in ([key, key], [key, SignalKey("value", wp.bool)], ["value"], {"value": key}):
            with self.subTest(signals=signals), self.assertRaises(ValueError):
                RobotSpec(signals=signals)

    def test_spec_signal_equality(self) -> None:
        """Compare complete signal declarations regardless of their insertion order."""
        spec = RobotSpec(signals=[SignalKey("image", wp.uint8, (3, 4, 5)), SignalKey("enabled", wp.bool)])
        equivalent = RobotSpec(signals=[SignalKey("enabled", wp.bool), SignalKey("image", wp.uint8, (3, 4, 5))])
        self.assertIsNot(spec, equivalent)
        self.assertEqual(spec, equivalent)
        self.assertEqual(equivalent, spec)
        self.assertEqual(RobotSpec(), RobotSpec(signals=[]))
        for signals in (
            [SignalKey("other", wp.uint8, (3, 4, 5)), SignalKey("enabled", wp.bool)],
            [SignalKey("image", wp.float32, (3, 4, 5)), SignalKey("enabled", wp.bool)],
            [SignalKey("image", wp.uint8, (3, 4, 6)), SignalKey("enabled", wp.bool)],
            [SignalKey("image", wp.uint8, (3, 5, 4)), SignalKey("enabled", wp.bool)],
            [SignalKey("image", wp.uint8, (3, 4, 5)), SignalKey("enabled", wp.bool, (1,))],
            [SignalKey("image", wp.uint8, (3, 4, 5))],
            list(spec.signals.values()) + [SignalKey("extra", wp.bool)],
        ):
            with self.subTest(signals=signals):
                other = RobotSpec(signals=signals)
                self.assertNotEqual(spec, other)
                self.assertNotEqual(other, spec)

    def test_scalar_dtypes(self) -> None:
        """Accept each supported scalar dtype without conversion or copies."""
        for dtype in (
            wp.bool,
            wp.int8,
            wp.int16,
            wp.int32,
            wp.int64,
            wp.uint8,
            wp.uint16,
            wp.uint32,
            wp.uint64,
            wp.float16,
            wp.float32,
            wp.float64,
        ):
            with self.subTest(dtype=dtype):
                key = SignalKey("value", dtype)
                values = wp.zeros((1,), dtype=dtype, device="cpu")
                state = RobotState(RobotSpec(signals=[key]), signals={key: values})
                self.assertIs(state.signals[key], values)

    def test_image_and_optional_signals(self) -> None:
        """Preserve array identity and device while protecting the validated mapping."""
        key = SignalKey("image", wp.uint8, (3, 4, 5))
        flag = SignalKey("enabled", wp.bool)
        spec = RobotSpec(signals=[key, flag])
        for device in wp.get_devices():
            with self.subTest(device=device):
                pixels = wp.zeros((1, 3, 4, 5), dtype=wp.uint8, device=device)
                supplied = {key: pixels}
                state = RobotState(spec, signals=supplied)
                supplied.clear()
                state.signals.clear()
                self.assertIs(state.signals[key], pixels)
                self.assertNotIn(flag, state.signals)
        self.assertEqual(RobotState(spec).signals, {})

    def test_invalid_signal_values(self) -> None:
        """Reject undeclared keys, implicit conversions, and incorrect robot dimensions."""
        key = SignalKey("velocity", wp.float32, (3,))
        spec = RobotSpec(signals=[key])
        valid = wp.zeros((1, 3), dtype=wp.float32, device="cpu")
        equivalent = SignalKey("velocity", wp.float32, (3,))
        state = RobotState(spec, signals={equivalent: valid})
        self.assertIs(state.signals[key], valid)
        self.assertIs(state.signals[equivalent], valid)
        for foreign in (
            SignalKey("velocity", wp.float64, (3,)),
            SignalKey("velocity", wp.float32, (4,)),
            SignalKey("other", wp.float32),
            "velocity",
        ):
            with self.subTest(key=foreign), self.assertRaises(ValueError):
                RobotState(spec, signals={foreign: valid})
        for value in (
            np.zeros((1, 3), dtype=np.float32),
            None,
            wp.zeros((1, 3), dtype=wp.float64, device="cpu"),
            wp.zeros((3,), dtype=wp.float32, device="cpu"),
            wp.zeros((2, 3), dtype=wp.float32, device="cpu"),
            wp.zeros((1, 4), dtype=wp.float32, device="cpu"),
        ):
            with self.subTest(value=value), self.assertRaises(ValueError):
                RobotState(spec, signals={key: value})
        with self.assertRaises(ValueError):
            RobotState(spec, signals=[])

    def test_combine_signals_and_joints(self) -> None:
        """Merge disjoint signals with joint data without copying signal arrays."""
        enabled = SignalKey("enabled", wp.bool)
        velocity = SignalKey("velocity", wp.float32)
        spec = RobotSpec(joint_space=["wheel"], signals=[enabled, velocity])
        flag = wp.array([True], dtype=wp.bool, device="cpu")
        speed = wp.array([2.0], dtype=wp.float32, device="cpu")
        joints = JointState.from_name(spec.joint_space, positions=(["wheel"], speed))
        first = RobotState(spec, joints=joints, signals={enabled: flag})
        second = RobotState(spec, signals={velocity: speed})
        combined = combine_robot_states(first, second)
        self.assertIsNotNone(combined)
        self.assertIs(combined.robot_spec, spec)
        self.assertIs(combined.joints, joints)
        self.assertIs(combined.signals[enabled], flag)
        self.assertIs(combined.signals[velocity], speed)
        self.assertEqual(first.signals, {enabled: flag})
        self.assertEqual(second.signals, {velocity: speed})
        self.assertEqual(combine_robot_states(first, RobotState(spec)).signals, first.signals)

    def test_combine_rejects_overlap_and_different_specs(self) -> None:
        """Reject duplicate signals even when their arrays are identical."""
        key = SignalKey("enabled", wp.bool)
        values = wp.array([True], dtype=wp.bool, device="cpu")
        spec = RobotSpec(signals=[key])
        state = RobotState(spec, signals={key: values})
        self.assertIsNone(combine_robot_states(state, RobotState(spec, signals={key: values})))
        equivalent = SignalKey("enabled", wp.bool)
        self.assertIsNone(combine_robot_states(state, RobotState(spec, signals={equivalent: values})))
        other = RobotState(RobotSpec(signals=[SignalKey("enabled", wp.bool)]))
        self.assertIsNotNone(combine_robot_states(state, other))
        self.assertIsNone(combine_robot_states(state, RobotState(RobotSpec(signals=[SignalKey("enabled", wp.int32)]))))
