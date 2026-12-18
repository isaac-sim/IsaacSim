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

"""Spatial value transfer with real motion-generation states."""

from __future__ import annotations

from itertools import permutations

import numpy as np
import omni.kit.test
import torch
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation.impl.types import RobotSpec, RobotState, SpatialState
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _bind_spatial_ports
from isaacsim.robot_motion.leapp_deploy.impl.leapp_transfer import _gather_spatial_inputs, _scatter_spatial_outputs


class TestSpatialTransfer(omni.kit.test.AsyncTestCase):
    """Spatial value transfer with real motion-generation states."""

    def _create_spec(self) -> RobotSpec:
        """Put an unused site between the two sites consumed by the policy."""
        return RobotSpec(site_space=["left", "unused", "right"])

    def _create_pose(self) -> dict:
        """Export right/left poses with xyzw quaternions and a singleton system axis."""
        return {
            "type": "tensor",
            "dtype": "float32",
            "kind": "frame/pose",
            "shape": [1, 2, 7],
            "axes": [
                {"kind": "system"},
                {"kind": "element", "names": ["right", "left"]},
                {"kind": "component", "names": ["x", "y", "z", "qx", "qy", "qz", "qw"]},
            ],
        }

    def _create_state(self, spec: RobotSpec) -> RobotState:
        """Supply left/right poses in motion-gen's canonical wxyz orientation order."""
        sites = SpatialState.from_name(
            spec.site_space,
            positions=(["left", "right"], wp.array([[1, 2, 3], [4, 5, 6]], dtype=wp.float32, device="cpu")),
            orientations=(["left", "right"], wp.array([[1, 0, 0, 0], [0, 1, 0, 0]], dtype=wp.float32, device="cpu")),
        )
        return RobotState(spec, sites=sites)

    async def test_pose_transfer(self) -> None:
        """Reorder sites/quaternions for each axis layout and preserve validity on the return trip."""
        for axis_order in list(permutations(range(3))) + [(1, 2), (2, 1)]:
            with self.subTest(axis_order=axis_order):
                spec = self._create_spec()
                pose = self._create_pose()
                state = self._create_state(spec)
                pose["shape"] = [pose["shape"][i] for i in axis_order]
                pose["axes"] = [pose["axes"][i] for i in axis_order]
                bindings = _bind_spatial_ports({"in/pose": pose}, {"out/pose": pose}, spec.site_space)
                tensors = _gather_spatial_inputs(bindings["inputs"], spec, state, None)

                # Right comes first; its wxyz [0,1,0,0] becomes xyzw [1,0,0,0].
                expected = np.array([[[4, 5, 6, 1, 0, 0, 0], [1, 2, 3, 0, 0, 0, 1]]], dtype=np.float32)
                expected = (
                    expected.transpose(axis_order)
                    if len(axis_order) == 3
                    else expected[0].transpose([i - 1 for i in axis_order])
                )
                np.testing.assert_array_equal(tensors["in/pose"], expected)
                desired = _scatter_spatial_outputs(bindings["outputs"], {"out/pose": tensors["in/pose"]}, spec)
                np.testing.assert_array_equal(desired.position_data.numpy(), state.sites.position_data.numpy())
                np.testing.assert_array_equal(desired.orientation_data.numpy(), state.sites.orientation_data.numpy())
                np.testing.assert_array_equal(desired.valid_array.numpy(), state.sites.valid_array.numpy())

                # Mutating a gathered tensor must not change either state.
                tensors["in/pose"].fill_(99)
                np.testing.assert_array_equal(desired.positions.numpy(), [[1, 2, 3], [4, 5, 6]])
                np.testing.assert_array_equal(state.sites.positions.numpy(), [[1, 2, 3], [4, 5, 6]])

    async def test_spatial_setpoint(self) -> None:
        """Allow absent estimated state when the pose input requires only setpoint state."""
        spec = self._create_spec()
        pose = self._create_pose()
        state = self._create_state(spec)
        pose["is_setpoint"] = True
        bindings = _bind_spatial_ports({"in/pose": pose}, {}, spec.site_space)
        self.assertEqual(_gather_spatial_inputs(bindings["inputs"], spec, None, state)["in/pose"].shape, (1, 2, 7))

    async def test_missing_required_spatial_state(self) -> None:
        """Reject absent spatial state when an estimated pose input requires it."""
        spec = self._create_spec()
        pose = self._create_pose()
        bindings = _bind_spatial_ports({"in/pose": pose}, {}, spec.site_space)
        with self.assertRaisesRegex(ValueError, "missing required spatial state"):
            _gather_spatial_inputs(bindings["inputs"], spec, RobotState(spec), None)

    async def test_missing_required_orientation(self) -> None:
        """Reject position-only state when a pose input also requires orientations."""
        spec = self._create_spec()
        pose = self._create_pose()
        bindings = _bind_spatial_ports({"in/pose": pose}, {}, spec.site_space)

        # Both sites have positions, but neither has the orientation required by a pose.
        sites = SpatialState.from_name(
            spec.site_space, positions=(["left", "right"], wp.array(np.ones((2, 3)), dtype=wp.float32, device="cpu"))
        )
        with self.assertRaisesRegex(ValueError, "missing orientations"):
            _gather_spatial_inputs(bindings["inputs"], spec, RobotState(spec, sites=sites), None)

    async def test_missing_required_site(self) -> None:
        """Reject a pose input when the required right site has no valid position."""
        spec = self._create_spec()
        pose = self._create_pose()
        bindings = _bind_spatial_ports({"in/pose": pose}, {}, spec.site_space)
        sites = SpatialState.from_name(
            spec.site_space, positions=(["left"], wp.array([[1, 2, 3]], dtype=wp.float32, device="cpu"))
        )
        with self.assertRaisesRegex(ValueError, "missing positions.*right"):
            _gather_spatial_inputs(bindings["inputs"], spec, RobotState(spec, sites=sites), None)

    async def test_merge_spatial_quantities(self) -> None:
        """Split twist/wrench outputs and merge a separate force position without inventing other fields."""
        spec = self._create_spec()

        def description(kind: str, names: list[str], components: list[str]) -> dict:
            return {
                "type": "tensor",
                "dtype": "float32",
                "kind": kind,
                "shape": [len(names), len(components)],
                "axes": [{"kind": "element", "names": names}, {"kind": "component", "names": components}],
            }

        descriptions = {
            "out/twist": description("frame/twist", ["right"], ["angular_z", "angular_y", "angular_x", "z", "y", "x"]),
            "out/wrench": description("frame/wrench", ["left"], ["tz", "ty", "tx", "fz", "fy", "fx"]),
            "out/point": description("frame/force_application_position", ["right"], ["z", "y", "x"]),
        }
        bindings = _bind_spatial_ports(descriptions, descriptions, spec.site_space)
        tensors = {
            "out/twist": torch.tensor([[6, 5, 4, 3, 2, 1]], dtype=torch.float32),
            "out/wrench": torch.tensor([[12, 11, 10, 9, 8, 7]], dtype=torch.float32),
            "out/point": torch.tensor([[15, 14, 13]], dtype=torch.float32),
        }
        desired = _scatter_spatial_outputs(bindings["outputs"], tensors, spec)
        np.testing.assert_array_equal(desired.linear_velocities.numpy(), [[1, 2, 3]])
        np.testing.assert_array_equal(desired.angular_velocities.numpy(), [[4, 5, 6]])
        np.testing.assert_array_equal(desired.forces.numpy(), [[7, 8, 9]])
        np.testing.assert_array_equal(desired.moments.numpy(), [[10, 11, 12]])
        np.testing.assert_array_equal(desired.force_positions.numpy(), [[13, 14, 15]])

        # Validity columns: position, orientation, linear/angular velocity, force, moment, force position.
        np.testing.assert_array_equal(
            desired.valid_array.numpy(),
            [
                [False, False, False, False, True, True, False],
                [False] * 7,
                [False, False, True, True, False, False, True],
            ],
        )
        gathered = _gather_spatial_inputs(bindings["inputs"], spec, RobotState(spec, sites=desired), None)
        for key in tensors:
            np.testing.assert_array_equal(gathered[key], tensors[key])

    async def test_invalid_spatial_output(self) -> None:
        """Reject absent output, missing system dimension, and float64 in place of float32."""
        for values in [None, torch.zeros(2, 7), torch.zeros(1, 2, 7, dtype=torch.float64)]:
            with self.subTest(values=values):
                spec = self._create_spec()
                pose = self._create_pose()
                bindings = _bind_spatial_ports({}, {"out/pose": pose}, spec.site_space)
                with self.assertRaisesRegex(ValueError, "out/pose"):
                    _scatter_spatial_outputs(bindings["outputs"], {"out/pose": values}, spec)

    async def test_empty_spatial_transfer(self) -> None:
        """Allow absent states and tensors when no spatial ports are bound."""
        spec = self._create_spec()
        self.assertEqual(_gather_spatial_inputs({}, spec, None, None), {})
        self.assertIsNone(_scatter_spatial_outputs({}, {}, spec))

    async def test_merge_disjoint_site_positions(self) -> None:
        """Combine two position outputs for different sites without marking the unused site valid."""
        spec = self._create_spec()

        def description(site: str) -> dict:
            return {
                "type": "tensor",
                "dtype": "float32",
                "kind": "frame/position",
                "shape": [1, 3],
                "axes": [{"kind": "element", "names": [site]}, {"kind": "component", "names": ["x", "y", "z"]}],
            }

        bindings = _bind_spatial_ports({}, {"a/p": description("right"), "b/p": description("left")}, spec.site_space)
        tensors = {
            "a/p": torch.tensor([[4, 5, 6]], dtype=torch.float32),
            "b/p": torch.tensor([[1, 2, 3]], dtype=torch.float32),
        }
        desired = _scatter_spatial_outputs(bindings["outputs"], tensors, spec)

        # Ports arrive right-first; full storage is ordered left, unused, right.
        np.testing.assert_array_equal(desired.position_data.numpy(), [[1, 2, 3], [0, 0, 0], [4, 5, 6]])
        np.testing.assert_array_equal(desired.valid_array.numpy()[:, 0], [True, False, True])
        self.assertFalse(desired.valid_array.numpy()[:, 1:].any())

    async def test_spatial_spec_mismatch(self) -> None:
        """Reject spatial state whose site ordering differs from the bound robot spec."""
        spec = self._create_spec()
        pose = self._create_pose()
        state = self._create_state(spec)
        bindings = _bind_spatial_ports({"in/pose": pose}, {}, spec.site_space)
        reordered_spec = RobotSpec(site_space=["right", "unused", "left"])
        with self.assertRaisesRegex(ValueError, "bound RobotSpec"):
            _gather_spatial_inputs(bindings["inputs"], reordered_spec, state, None)

    async def test_spatial_device_and_ownership(self) -> None:
        """Preserve device, pose values, and independent storage for strided inference outputs."""
        for device in ["cpu", "cuda"]:
            with self.subTest(device=device):
                spec = self._create_spec()
                pose = self._create_pose()
                if device == "cuda" and (not torch.cuda.is_available() or not wp.is_cuda_available()):
                    self.skipTest("CUDA requires both PyTorch and Warp support")
                bindings = _bind_spatial_ports({"in/pose": pose}, {"out/pose": pose}, spec.site_space)
                output = (
                    torch.arange(28, dtype=torch.float32, device=device).reshape(1, 2, 14)[:, :, ::2].requires_grad_()
                )
                desired = _scatter_spatial_outputs(bindings["outputs"], {"out/pose": output}, spec)
                positions = wp.to_torch(desired.position_data)
                self.assertTrue(positions.device == output.device and not positions.requires_grad)
                gathered = _gather_spatial_inputs(bindings["inputs"], spec, RobotState(spec, sites=desired), None)[
                    "in/pose"
                ]
                self.assertEqual(gathered.device, output.device)
                torch.testing.assert_close(gathered, output.detach())
                gathered.fill_(99)
                with torch.no_grad():
                    output.fill_(99)
                torch.testing.assert_close(
                    positions, torch.tensor([[14, 16, 18], [0, 0, 0], [0, 2, 4]], dtype=torch.float32, device=device)
                )

    async def test_mixed_spatial_output_devices(self) -> None:
        """Reject merging spatial output ports from different devices into one state."""
        spec = self._create_spec()
        pose = self._create_pose()
        left = dict(
            pose, shape=[1, 1, 7], axes=[pose["axes"][0], {"kind": "element", "names": ["left"]}, pose["axes"][2]]
        )
        right = dict(left, axes=[pose["axes"][0], {"kind": "element", "names": ["right"]}, pose["axes"][2]])
        bindings = _bind_spatial_ports({}, {"out/left": left, "out/right": right}, spec.site_space)

        # CPU and meta are different devices; meta requires no GPU for this error case.
        tensors = {"out/left": torch.ones(1, 1, 7), "out/right": torch.ones(1, 1, 7, device="meta")}
        with self.assertRaisesRegex(ValueError, "out/right: all spatial outputs must share device"):
            _scatter_spatial_outputs(bindings["outputs"], tensors, spec)

    async def test_lab_single_frame_round_trip(self) -> None:
        """Verify lab single frame round trip."""
        for shape, axes in [
            ([1, 4], [{"kind": "system"}, {"kind": "component", "names": ["qx", "qy", "qz", "qw"]}]),
            ([4, 1], [{"kind": "component", "names": ["qx", "qy", "qz", "qw"]}, {"kind": "system"}]),
            ([4], [{"kind": "component", "names": ["qx", "qy", "qz", "qw"]}]),
        ]:
            with self.subTest(shape=shape, axes=axes):
                spec = RobotSpec(site_space=["robot"])
                sites = SpatialState.from_name(
                    spec.site_space,
                    orientations=(["robot"], wp.array([[0.5, 0.5, -0.5, -0.5]], dtype=wp.float32, device="cpu")),
                )
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": "frame/orientation",
                    "shape": shape,
                    "axes": axes,
                    "isaaclab_connection": "state:robot:root_quat_w",
                }
                bindings = _bind_spatial_ports({"in/q": description}, {"out/q": description}, spec.site_space)
                tensors = _gather_spatial_inputs(bindings["inputs"], spec, RobotState(spec, sites=sites), None)
                torch.testing.assert_close(tensors["in/q"], torch.tensor([0.5, -0.5, -0.5, 0.5]).reshape(shape))
                desired = _scatter_spatial_outputs(bindings["outputs"], {"out/q": tensors["in/q"]}, spec)
                np.testing.assert_array_equal(desired.orientation_data.numpy(), sites.orientation_data.numpy())

    async def test_lab_partial_velocity_command(self) -> None:
        """Verify lab partial velocity command."""
        spec = RobotSpec(site_space=["base_velocity"])
        sites = SpatialState.from_name(
            spec.site_space,
            linear_velocities=(["base_velocity"], wp.array([[1, 2, float("nan")]], dtype=wp.float32, device="cpu")),
            angular_velocities=(
                ["base_velocity"],
                wp.array([[float("nan"), float("nan"), 3]], dtype=wp.float32, device="cpu"),
            ),
        )
        description = {
            "type": "tensor",
            "dtype": "float32",
            "kind": "frame/twist",
            "shape": [1, 3],
            "axes": [{"kind": "system"}, {"kind": "component", "names": ["x", "y", "angular_z"]}],
            "isaaclab_connection": "command:base_velocity",
            "is_setpoint": True,
        }
        bindings = _bind_spatial_ports({"in/v": description}, {}, spec.site_space)
        result = _gather_spatial_inputs(bindings["inputs"], spec, None, RobotState(spec, sites=sites))
        torch.testing.assert_close(result["in/v"], torch.tensor([[1.0, 2.0, 3.0]]))

    async def test_partial_wrench_reads_only_required_field(self) -> None:
        """Verify partial wrench reads only required field."""
        for components, field, values in [
            (["fz", "fx"], "forces", [[7.0, 8.0, 9.0]]),
            (["tz", "tx"], "moments", [[10.0, 11.0, 12.0]]),
        ]:
            with self.subTest(components=components, field=field, values=values):
                spec = RobotSpec(site_space=["tool"])
                sites = SpatialState.from_name(
                    spec.site_space, **{field: (["tool"], wp.array(values, dtype=wp.float32, device="cpu"))}
                )
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": "frame/wrench",
                    "shape": [1, 2],
                    "axes": [{"kind": "element", "names": ["tool"]}, {"kind": "component", "names": components}],
                }
                bindings = _bind_spatial_ports({"in/f": description}, {}, spec.site_space)
                result = _gather_spatial_inputs(bindings["inputs"], spec, RobotState(spec, sites=sites), None)
                torch.testing.assert_close(result["in/f"], torch.tensor([[values[0][2], values[0][0]]]))

    async def test_distinct_lab_pose_commands_read_distinct_setpoints(self) -> None:
        """Verify distinct lab pose commands read distinct setpoints."""
        spec = RobotSpec(site_space=["left_target", "right_target"])
        sites = SpatialState.from_name(
            spec.site_space,
            positions=(spec.site_space, wp.array([[1, 2, 3], [4, 5, 6]], dtype=wp.float32, device="cpu")),
            orientations=(spec.site_space, wp.array([[1, 0, 0, 0], [0, 1, 0, 0]], dtype=wp.float32, device="cpu")),
        )
        ports = {
            f"in/{name}": {
                "type": "tensor",
                "dtype": "float32",
                "kind": "frame/pose",
                "shape": [1, 7],
                "axes": [{"kind": "system"}, {"kind": "component", "names": ["x", "y", "z", "qx", "qy", "qz", "qw"]}],
                "isaaclab_connection": f"command:{name}",
                "is_setpoint": True,
            }
            for name in spec.site_space
        }
        bindings = _bind_spatial_ports(ports, {}, spec.site_space)
        result = _gather_spatial_inputs(bindings["inputs"], spec, None, RobotState(spec, sites=sites))
        torch.testing.assert_close(result["in/left_target"], torch.tensor([[1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]]))
        torch.testing.assert_close(result["in/right_target"], torch.tensor([[4.0, 5.0, 6.0, 1.0, 0.0, 0.0, 0.0]]))
