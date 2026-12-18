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

"""Joint value transfer between PyTorch tensors and Warp-backed states."""

from __future__ import annotations

import numpy as np
import omni.kit.test
import torch
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation.impl.types import (
    JointState,
    RobotSpec,
    RobotState,
)
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _bind_joint_ports
from isaacsim.robot_motion.leapp_deploy.impl.leapp_transfer import (
    _gather_joint_inputs,
    _scatter_joint_outputs,
)


class TestJointTransfer(omni.kit.test.AsyncTestCase):
    """Joint value transfer between PyTorch tensors and Warp-backed states."""

    async def setUp(self) -> None:
        """Initialize Warp before tests construct arrays from PyTorch tensors."""
        wp.init()

    def _create_robot_spec(self) -> RobotSpec:
        """Declare an unused joint between two joints consumed by the policy."""
        return RobotSpec(joint_space=["left", "unused", "right"])

    def _create_tensor_description(self) -> dict:
        """Describe joint positions in exported right/left order; inputs default to estimated state."""
        return {
            "type": "tensor",
            "dtype": "float32",
            "kind": "joint/position",
            "shape": [1, 2],
            "axes": [{"kind": "system"}, {"kind": "element", "names": ["right", "left"]}],
        }

    async def test_joint_round_trip(self) -> None:
        """Gather compact subsets in exported order and scatter them back for every joint field/layout."""
        for field, kind in [("positions", "position"), ("velocities", "velocity"), ("efforts", "effort")]:
            with self.subTest(field=field, kind=kind):
                for shape, element_axis in [([2], 0), ([1, 2], 1), ([2, 1], 0)]:
                    with self.subTest(shape=shape, element_axis=element_axis):
                        robot_spec = self._create_robot_spec()
                        tensor_description = self._create_tensor_description()
                        tensor_description.update(kind=f"joint/{kind}", shape=shape)
                        axes = [{"kind": "system"}] if len(shape) == 2 else []
                        axes.insert(element_axis, {"kind": "element", "names": ["right", "left"]})
                        tensor_description["axes"] = axes
                        bindings = _bind_joint_ports(
                            {"in/q": tensor_description}, {"out/q": tensor_description}, robot_spec.joint_space
                        )
                        joints = JointState.from_name(
                            robot_spec.joint_space,
                            **{field: (["left", "right"], wp.array([10, 30], dtype=wp.float32, device="cpu"))},
                        )
                        state = RobotState(robot_spec, joints=joints)
                        tensors = _gather_joint_inputs(bindings["inputs"], robot_spec, state, None)
                        np.testing.assert_array_equal(
                            tensors["in/q"], np.array([30, 10], dtype=np.float32).reshape(shape)
                        )
                        self.assertEqual(tensors["in/q"].dtype, torch.float32)
                        desired = _scatter_joint_outputs(bindings["outputs"], {"out/q": tensors["in/q"]}, robot_spec)
                        np.testing.assert_array_equal(desired.data_array.numpy(), joints.data_array.numpy())
                        np.testing.assert_array_equal(desired.valid_array.numpy(), joints.valid_array.numpy())
                        tensors["in/q"].fill_(-1)
                        np.testing.assert_array_equal(getattr(state.joints, field).numpy(), [10, 30])
                        np.testing.assert_array_equal(getattr(desired, field).numpy(), [10, 30])

    async def test_setpoint_input(self) -> None:
        """Read joint positions from setpoint state when the input declares is_setpoint=True."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        bindings = _bind_joint_ports({"in/q": dict(tensor_description, is_setpoint=True)}, {}, robot_spec.joint_space)

        def state(value: float) -> RobotState:
            return RobotState(
                robot_spec,
                joints=JointState.from_name(
                    robot_spec.joint_space,
                    positions=(["left", "right"], wp.array([value, value], dtype=wp.float32, device="cpu")),
                ),
            )

        tensors = _gather_joint_inputs(bindings["inputs"], robot_spec, state(1), state(2))
        np.testing.assert_array_equal(tensors["in/q"], [[2, 2]])

        # A setpoint-only input does not require estimated state.
        tensors = _gather_joint_inputs(bindings["inputs"], robot_spec, None, state(2))
        np.testing.assert_array_equal(tensors["in/q"], [[2, 2]])

    async def test_missing_required_estimated_state(self) -> None:
        """Reject absent estimated state when a policy input requires estimated joint positions."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        bindings = _bind_joint_ports({"in/q": tensor_description}, {}, robot_spec.joint_space)

        with self.assertRaisesRegex(ValueError, "in/q: missing estimated_state joint state"):
            _gather_joint_inputs(bindings["inputs"], robot_spec, None, None)

    async def test_missing_joint_state(self) -> None:
        """Reject absent joint state when a policy input requires estimated joint positions."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        bindings = _bind_joint_ports({"in/q": tensor_description}, {}, robot_spec.joint_space)
        state = RobotState(robot_spec)

        with self.assertRaisesRegex(ValueError, "in/q: missing estimated_state joint state"):
            _gather_joint_inputs(bindings["inputs"], robot_spec, state, None)

    async def test_missing_joint_positions(self) -> None:
        """Reject velocity-only estimated state when a policy input requires joint positions."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        bindings = _bind_joint_ports({"in/q": tensor_description}, {}, robot_spec.joint_space)
        joints = JointState.from_name(
            robot_spec.joint_space,
            velocities=(["left", "right"], wp.array([1, 1], dtype=wp.float32, device="cpu")),
        )
        state = RobotState(robot_spec, joints=joints)

        with self.assertRaisesRegex(ValueError, r"in/q: missing position values for joints \['right', 'left'\]"):
            _gather_joint_inputs(bindings["inputs"], robot_spec, state, None)

    async def test_missing_required_joint(self) -> None:
        """Reject estimated positions missing the right joint required by a policy input."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        bindings = _bind_joint_ports({"in/q": tensor_description}, {}, robot_spec.joint_space)
        joints = JointState.from_name(
            robot_spec.joint_space,
            # The input requires both right and left positions; right is deliberately omitted.
            positions=(["left"], wp.array([1], dtype=wp.float32, device="cpu")),
        )
        state = RobotState(robot_spec, joints=joints)

        with self.assertRaisesRegex(ValueError, r"in/q: missing position values for joints \['right'\]"):
            _gather_joint_inputs(bindings["inputs"], robot_spec, state, None)

    async def test_mismatched_joint_space(self) -> None:
        """Reject estimated state with a different joint-space ordering when gathering required joint inputs."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        bindings = _bind_joint_ports({"in/q": tensor_description}, {}, robot_spec.joint_space)
        reordered_spec = RobotSpec(joint_space=["right", "unused", "left"])
        joints = JointState.from_name(
            reordered_spec.joint_space,
            positions=(["left", "right"], wp.array([1, 1], dtype=wp.float32, device="cpu")),
        )
        state = RobotState(reordered_spec, joints=joints)

        with self.assertRaisesRegex(ValueError, "in/q: state does not match the bound RobotSpec"):
            _gather_joint_inputs(bindings["inputs"], robot_spec, state, None)

    async def test_invalid_joint_outputs(self) -> None:
        """Reject a bound joint output whose tensor is absent or has the wrong array type, dtype, or shape."""
        for values in [
            None,
            [[1, 2]],
            np.ones((1, 2), dtype=np.float32),
            torch.ones(2),
            torch.ones(1, 2, dtype=torch.float64),
        ]:
            with self.subTest(values=values):
                robot_spec = self._create_robot_spec()
                tensor_description = self._create_tensor_description()
                bindings = _bind_joint_ports({}, {"out/q": tensor_description}, robot_spec.joint_space)
                with self.assertRaisesRegex(ValueError, "out/q"):
                    _scatter_joint_outputs(bindings["outputs"], {"out/q": values}, robot_spec)

    async def test_merge_joint_outputs(self) -> None:
        """Merge disjoint output ports while leaving uncommanded joints and fields invalid."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()

        # Each output describes one quantity for one joint, with no system axis.
        def description(name: str, kind: str) -> dict:
            return dict(tensor_description, kind=kind, shape=[1], axes=[{"kind": "element", "names": [name]}])

        # Two ports command positions; a third commands effort for the left joint.
        # The left joint appears twice, but in different fields, so there is no conflict.
        bindings = _bind_joint_ports(
            {},
            {
                "a/q": description("right", "joint/position"),
                "b/q": description("left", "joint/position"),
                "c/tau": description("left", "joint/effort"),
            },
            robot_spec.joint_space,
        )

        # Simulate inference results: right position = 3, left position = 1, left effort = 8.
        tensors = {
            "a/q": torch.tensor([3.0]),
            "b/q": torch.tensor([1.0]),
            "c/tau": torch.tensor([8.0]),
        }

        # Other output types may share this dictionary; joint scatter must ignore them.
        tensors["other/image"] = torch.zeros((2, 3), dtype=torch.uint8)
        desired = _scatter_joint_outputs(bindings["outputs"], tensors, robot_spec)

        # Rows are positions, velocities, efforts; columns are left, unused, right.
        # Values from separate ports land in one matrix in robot joint-space order.
        np.testing.assert_array_equal(desired.data_array.numpy(), [[1, 0, 3], [0, 0, 0], [8, 0, 0]])

        # Only the three commanded entries are valid. Other zeros are placeholders,
        # not commands to move unused joints or set their velocities/efforts to zero.
        np.testing.assert_array_equal(
            desired.valid_array.numpy(), [[True, False, True], [False] * 3, [True, False, False]]
        )

    async def test_empty_joint_bindings(self) -> None:
        """Allow absent states and output tensors when no joint ports are bound."""
        robot_spec = self._create_robot_spec()
        self.assertEqual(_gather_joint_inputs({}, robot_spec, None, None), {})
        self.assertIsNone(_scatter_joint_outputs({}, {}, robot_spec))

    async def test_joint_device_and_ownership(self) -> None:
        """Preserve the device and independent storage through Warp/PyTorch joint transfers."""
        for device in ["cpu", "cuda"]:
            with self.subTest(device=device):
                robot_spec = self._create_robot_spec()
                tensor_description = self._create_tensor_description()
                if device == "cuda" and (not torch.cuda.is_available() or not wp.is_cuda_available()):
                    self.skipTest("CUDA requires both PyTorch and Warp support")
                bindings = _bind_joint_ports(
                    {"in/q": tensor_description}, {"out/q": tensor_description}, robot_spec.joint_space
                )
                data = torch.tensor([[10, 0, 30], [0, 0, 0], [0, 0, 0]], dtype=torch.float32, device=device)
                valid = torch.tensor([[True, False, True], [False] * 3, [False] * 3], device=device)
                state = RobotState(
                    robot_spec, joints=JointState(robot_spec.joint_space, wp.from_torch(data), wp.from_torch(valid))
                )
                gathered = _gather_joint_inputs(bindings["inputs"], robot_spec, state, None)["in/q"]
                self.assertEqual(gathered.device, data.device)
                torch.testing.assert_close(gathered, torch.tensor([[30.0, 10.0]], device=device))

                # Scattering must detach from inference's autograd graph and own fresh storage.
                output = gathered.clone().requires_grad_()
                desired = _scatter_joint_outputs(bindings["outputs"], {"out/q": output}, robot_spec)
                desired_data = wp.to_torch(desired.data_array)
                self.assertEqual(desired_data.device, data.device)
                self.assertFalse(desired_data.requires_grad)
                torch.testing.assert_close(desired_data, data)
                torch.testing.assert_close(wp.to_torch(desired.valid_array), valid)
                gathered.fill_(-1)
                with torch.no_grad():
                    output.fill_(-2)
                self.assertEqual(data[0, 0].item(), 10)
                self.assertEqual(desired_data[0, 0].item(), 10)

    async def test_mixed_joint_output_devices(self) -> None:
        """Reject merging output ports on different devices instead of silently transferring values."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        effort = dict(tensor_description, kind="joint/effort")
        bindings = _bind_joint_ports({}, {"out/q": tensor_description, "out/tau": effort}, robot_spec.joint_space)

        # Meta tensors let this device-mismatch check run without a GPU.
        tensors = {"out/q": torch.ones(1, 2), "out/tau": torch.ones(1, 2, device="meta")}
        with self.assertRaisesRegex(ValueError, "out/tau: all joint outputs must share device"):
            _scatter_joint_outputs(bindings["outputs"], tensors, robot_spec)

    async def test_noncontiguous_joint_output(self) -> None:
        """Scatter and gather a strided output tensor while preserving exported joint order."""
        robot_spec = self._create_robot_spec()
        tensor_description = self._create_tensor_description()
        bindings = _bind_joint_ports(
            {"in/q": tensor_description}, {"out/q": tensor_description}, robot_spec.joint_space
        )

        # Every second column gives [30, 10], with gaps between values in underlying storage.
        output = torch.tensor([[30.0, -1.0, 10.0, -1.0]])[:, ::2]
        self.assertFalse(output.is_contiguous())
        desired = _scatter_joint_outputs(bindings["outputs"], {"out/q": output}, robot_spec)
        state = RobotState(robot_spec, joints=desired)
        gathered = _gather_joint_inputs(bindings["inputs"], robot_spec, state, None)
        torch.testing.assert_close(gathered["in/q"], torch.tensor([[30.0, 10.0]]))
