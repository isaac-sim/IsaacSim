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

"""Signal value transfer with declared SignalKeys and CPU Warp arrays."""

from __future__ import annotations

import numpy as np
import omni.kit.test
import torch
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation.impl.types import RobotSpec, RobotState, SignalKey
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _bind_signal_ports
from isaacsim.robot_motion.leapp_deploy.impl.leapp_transfer import _gather_signal_inputs, _scatter_signal_outputs


class TestSignalTransfer(omni.kit.test.AsyncTestCase):
    """Signal value transfer with declared SignalKeys and CPU Warp arrays."""

    async def test_image_transfer(self) -> None:
        """Preserve uint8 pixels and payload order with every supported system-axis position."""
        for system_axis in [None, 0, 1, 2, 3]:
            with self.subTest(system_axis=system_axis):
                signal = SignalKey("camera", wp.uint8, (2, 3, 4))
                spec = RobotSpec(signals=[signal])
                shape, axes = list(signal.shape), [None] * 3
                if system_axis is not None:
                    shape.insert(system_axis, 1)
                    axes.insert(system_axis, {"kind": "system"})
                description = {
                    "name": "camera",
                    "kind": "image",
                    "type": "tensor",
                    "dtype": "uint8",
                    "shape": shape,
                    "axes": axes,
                }
                bindings = _bind_signal_ports({"in/pixels": description}, {"out/pixels": description}, spec.signals)
                pixels = np.arange(24, dtype=np.uint8).reshape((1, *signal.shape))
                state = RobotState(spec, signals={signal: wp.array(pixels, dtype=wp.uint8, device="cpu")})
                tensors = _gather_signal_inputs(bindings["inputs"], spec, state, None)
                np.testing.assert_array_equal(tensors["in/pixels"], pixels.reshape(shape))

                # An unrelated output is ignored; returned signals use SignalKey keys and a leading robot axis.
                desired = _scatter_signal_outputs(
                    bindings["outputs"], {"out/pixels": tensors["in/pixels"], "other": None}, spec
                )
                RobotState(spec, signals=desired)
                self.assertEqual(desired[signal].dtype, wp.uint8)
                np.testing.assert_array_equal(desired[signal].numpy(), pixels)
                tensors["in/pixels"].fill_(0)
                np.testing.assert_array_equal(state.signals[signal].numpy(), pixels)
                np.testing.assert_array_equal(desired[signal].numpy(), pixels)

    async def test_scalar_setpoint_transfer(self) -> None:
        """Preserve each scalar dtype and allow setpoint-only inputs without estimated state."""
        for dtype in [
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
        ]:
            with self.subTest(dtype=dtype):
                signal = SignalKey("command", dtype)
                spec = RobotSpec(signals=[signal])
                description = {"name": "command", "type": "tensor", "dtype": dtype.__name__, "shape": []}
                bindings = _bind_signal_ports(
                    {"in/value": dict(description, is_setpoint=True)}, {"out/value": description}, spec.signals
                )
                state = RobotState(spec, signals={signal: wp.array([1], dtype=dtype, device="cpu")})
                tensors = _gather_signal_inputs(bindings["inputs"], spec, None, state)
                self.assertEqual(tensors["in/value"].shape, ())
                desired = _scatter_signal_outputs(bindings["outputs"], {"out/value": tensors["in/value"]}, spec)
                self.assertTrue(desired[signal].shape == (1,) and desired[signal].dtype == dtype)
                np.testing.assert_array_equal(desired[signal].numpy(), [1])

    def _create_setup(self) -> tuple:
        """Declare a required float32 vector signal for the failure cases."""
        spec = RobotSpec(signals=[SignalKey("value", wp.float32, (2,))])
        description = {"name": "value", "type": "tensor", "dtype": "float32", "shape": [2]}
        return spec, _bind_signal_ports({"in/value": description}, {"out/value": description}, spec.signals)

    async def test_missing_required_signal(self) -> None:
        """Reject a state without the signal required by its input binding."""
        setup = self._create_setup()
        spec, bindings = setup
        with self.assertRaisesRegex(ValueError, "missing signal 'value'"):
            _gather_signal_inputs(bindings["inputs"], spec, RobotState(spec), None)

    async def test_missing_required_signal_state(self) -> None:
        """Reject absent estimated state when a signal input requires it."""
        setup = self._create_setup()
        spec, bindings = setup
        with self.assertRaisesRegex(ValueError, "missing required signal state"):
            _gather_signal_inputs(bindings["inputs"], spec, None, None)

    async def test_signal_spec_mismatch(self) -> None:
        """Reject a state with signal declarations different from those used to bind the policy."""
        setup = self._create_setup()
        spec, bindings = setup
        with self.assertRaisesRegex(ValueError, "bound RobotSpec"):
            _gather_signal_inputs(bindings["inputs"], spec, RobotState(RobotSpec()), None)

    async def test_invalid_signal_output(self) -> None:
        """Reject missing values, lists, wrong shape, and wrong dtype for a declared float32 [2] output."""
        for values in [None, [1, 2], torch.ones(1, 2), torch.ones(2, dtype=torch.float64)]:
            with self.subTest(values=values):
                setup = self._create_setup()
                spec, bindings = setup
                with self.assertRaisesRegex(ValueError, "out/value"):
                    _scatter_signal_outputs(bindings["outputs"], {"out/value": values}, spec)

    async def test_empty_signal_transfer(self) -> None:
        """Allow absent states and tensors when no signal ports are bound."""
        setup = self._create_setup()
        spec, _ = setup
        self.assertEqual(_gather_signal_inputs({}, spec, None, None), {})
        self.assertEqual(_scatter_signal_outputs({}, {}, spec), {})

    async def test_unsigned_signal_range(self) -> None:
        """Preserve unsigned values above the signed range through Torch/Warp conversion."""
        for dtype in [wp.uint16, wp.uint32, wp.uint64]:
            with self.subTest(dtype=dtype):
                signal = SignalKey("counter", dtype, (2,))
                spec = RobotSpec(signals=[signal])
                description = {"name": "counter", "type": "tensor", "dtype": dtype.__name__, "shape": [2]}
                bindings = _bind_signal_ports({"in/count": description}, {"out/count": description}, spec.signals)
                maximum = np.iinfo(dtype.__name__).max
                output = torch.tensor([maximum, maximum - 1], dtype=getattr(torch, dtype.__name__))
                desired = _scatter_signal_outputs(bindings["outputs"], {"out/count": output}, spec)
                gathered = _gather_signal_inputs(bindings["inputs"], spec, RobotState(spec, signals=desired), None)
                self.assertEqual(gathered["in/count"].dtype, output.dtype)
                self.assertEqual(gathered["in/count"].tolist(), [maximum, maximum - 1])

    async def test_signal_device_and_ownership(self) -> None:
        """Preserve device and values for strided outputs without aliasing inference storage."""
        for device in ["cpu", "cuda"]:
            with self.subTest(device=device):
                setup = self._create_setup()
                if device == "cuda" and (not torch.cuda.is_available() or not wp.is_cuda_available()):
                    self.skipTest("CUDA requires both PyTorch and Warp support")
                spec, bindings = setup
                output = torch.tensor([1.0, -1.0, 2.0, -1.0], device=device)[::2].requires_grad_()
                desired = _scatter_signal_outputs(bindings["outputs"], {"out/value": output}, spec)
                stored = wp.to_torch(desired[spec.signals["value"]])
                self.assertTrue(stored.device == output.device and not stored.requires_grad)
                gathered = _gather_signal_inputs(bindings["inputs"], spec, RobotState(spec, signals=desired), None)[
                    "in/value"
                ]
                self.assertEqual(gathered.device, output.device)
                torch.testing.assert_close(gathered, torch.tensor([1.0, 2.0], device=device))
                gathered.fill_(99)
                with torch.no_grad():
                    output.fill_(99)
                torch.testing.assert_close(stored, torch.tensor([[1.0, 2.0]], device=device))
