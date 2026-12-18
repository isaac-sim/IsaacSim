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

"""Signal binding metadata contracts, without Warp arrays or policy execution."""

from __future__ import annotations

from copy import deepcopy
from types import SimpleNamespace

import omni.kit.test
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _bind_signal_ports


class TestSignalBinding(omni.kit.test.AsyncTestCase):
    """Signal binding metadata contracts, without Warp arrays or policy execution."""

    def _create_tensor_description(self) -> dict:
        """Describe a batched RGB image with partially annotated axes."""
        return {
            "name": "camera",
            "type": "tensor",
            "dtype": "uint8",
            "kind": "image",
            "shape": [1, 48, 64, 3],
            "axes": [{"kind": "system"}, None, None, {"kind": "component", "names": ["r", "g", "b"]}],
        }

    def _create_signals(self) -> dict:
        """Supply the SignalKey metadata contract without importing Warp."""
        return {"camera": SimpleNamespace(name="camera", dtype=type("uint8", (), {}), shape=(48, 64, 3))}

    async def test_signal_layout(self) -> None:
        """Locate the system axis without reordering the RGB payload dimensions."""
        for system_axis in [None, 0, 1, 2, 3]:
            with self.subTest(system_axis=system_axis):
                tensor_description = self._create_tensor_description()
                signals = self._create_signals()
                shape, axes = [48, 64, 3], [None, None, {"kind": "component", "names": ["r", "g", "b"]}]
                if system_axis is not None:
                    shape.insert(system_axis, 1)
                    axes.insert(system_axis, {"kind": "system"})
                tensor_description.update(shape=shape, axes=axes)
                original = deepcopy(tensor_description)
                binding = _bind_signal_ports({"sensor/image": tensor_description}, {}, signals)["inputs"][
                    "sensor/image"
                ]
                self.assertEqual(
                    (binding.signal_name, binding.dtype, binding.shape, binding.system_axis),
                    (
                        "camera",
                        "uint8",
                        tuple(shape),
                        system_axis,
                    ),
                )
                self.assertIs(binding.is_setpoint, False)
                self.assertEqual(tensor_description, original)

    async def test_scalar_signal(self) -> None:
        """Accept rank-zero payloads for every supported scalar dtype."""
        for dtype in [
            "bool",
            "int8",
            "int16",
            "int32",
            "int64",
            "uint8",
            "uint16",
            "uint32",
            "uint64",
            "float16",
            "float32",
            "float64",
        ]:
            with self.subTest(dtype=dtype):
                declaration = SimpleNamespace(name="value", dtype=type(dtype, (), {}), shape=())
                description = {"name": "value", "type": "tensor", "dtype": dtype, "shape": []}
                binding = _bind_signal_ports({"node/value": description}, {}, {"value": declaration})["inputs"][
                    "node/value"
                ]
                self.assertTrue(binding.shape == () and binding.system_axis is None)

    async def test_signal_states_and_shared_inputs(self) -> None:
        """Allow shared input signals while distinguishing measured, setpoint, and desired states."""
        tensor_description = self._create_tensor_description()
        signals = self._create_signals()
        target = dict(tensor_description, is_setpoint=True)
        bindings = _bind_signal_ports(
            {"a/image": tensor_description, "b/image": target}, {"c/image": tensor_description}, signals
        )
        self.assertIs(bindings["inputs"]["a/image"].is_setpoint, False)
        self.assertIs(bindings["inputs"]["b/image"].is_setpoint, True)
        self.assertIs(bindings["outputs"]["c/image"].is_setpoint, False)

    async def test_generic_signal_kind(self) -> None:
        """Accept generic signal kinds without interpreting their values."""
        for kind in [None, "custom/embedding", "vector3d", "kp"]:
            with self.subTest(kind=kind):
                tensor_description = self._create_tensor_description()
                signals = self._create_signals()
                tensor_description["kind"] = kind
                self.assertTrue(_bind_signal_ports({"node/image": tensor_description}, {}, signals)["inputs"])

    async def test_invalid_signal_metadata(self) -> None:
        """Reject incompatible declarations and ambiguous or unsupported tensor layouts."""
        for updates, error in [
            ({"name": "missing"}, "unknown signal"),
            ({"dtype": "float32"}, "name/dtype"),
            ({"dtype": "complex64"}, "supported scalar dtype"),
            ({"type": "scalar"}, "expected a tensor"),
            ({"kind": "frame/acceleration"}, "signal kind"),
            ({"kind": "joint/position"}, "signal kind"),
            ({"is_setpoint": "true"}, "boolean"),
            ({"shape": [1, 64, 48, 3]}, "payload shape"),
            ({"shape": [True, 48, 64, 3]}, "positive integer"),
            ({"axes": None}, "payload shape"),
            ({"axes": []}, "tensor rank"),
            ({"axes": ["system", None, None, None]}, "mapping or null"),
            ({"axes": [{"kind": "time"}, None, None, None]}, "time axes"),
            ({"axes": [{"kind": "system"}, {"kind": "system"}, None, None]}, "singleton system"),
            ({"axes": [{"kind": "system", "names": []}, None, None, None]}, "label every entry"),
        ]:
            with self.subTest(updates=updates, error=error):
                tensor_description = self._create_tensor_description()
                signals = self._create_signals()
                tensor_description.update(updates)
                with self.assertRaisesRegex(ValueError, error):
                    _bind_signal_ports({"node/image": tensor_description}, {}, signals)

    async def test_duplicate_signal_outputs(self) -> None:
        """Reject two external outputs writing the same desired signal."""
        tensor_description = self._create_tensor_description()
        signals = self._create_signals()
        with self.assertRaisesRegex(ValueError, "overlapping signal outputs"):
            _bind_signal_ports({}, {"a/image": tensor_description, "b/image": tensor_description}, signals)

    async def test_signal_output_setpoint(self) -> None:
        """Reject setpoint annotations on desired-state outputs."""
        tensor_description = self._create_tensor_description()
        signals = self._create_signals()
        tensor_description["is_setpoint"] = True
        with self.assertRaisesRegex(ValueError, "outputs cannot be setpoints"):
            _bind_signal_ports({}, {"node/image": tensor_description}, signals)
