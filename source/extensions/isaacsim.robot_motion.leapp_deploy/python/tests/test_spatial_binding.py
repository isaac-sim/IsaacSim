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

"""Spatial metadata binding contracts without simulator or policy execution."""

from __future__ import annotations

import tempfile
from copy import deepcopy
from itertools import permutations
from pathlib import Path

import omni.kit.test
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _bind_spatial_ports, _SpatialField


class TestSpatialBinding(omni.kit.test.AsyncTestCase):
    """Spatial metadata binding contracts without simulator or policy execution."""

    def _create_tensor_description(self) -> dict:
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

    async def test_pose_layout_and_component_mapping(self) -> None:
        """Resolve reordered sites and xyzw quaternions for each supported axis order."""
        for axis_order in list(permutations(range(3))) + [(1, 2), (2, 1)]:
            with self.subTest(axis_order=axis_order):
                tensor_description = self._create_tensor_description()
                tensor_description["shape"] = [tensor_description["shape"][i] for i in axis_order]
                tensor_description["axes"] = [tensor_description["axes"][i] for i in axis_order]
                original = deepcopy(tensor_description)
                binding = _bind_spatial_ports({"policy/pose": tensor_description}, {}, ["left", "base", "right"])[
                    "inputs"
                ]["policy/pose"]
                self.assertEqual(
                    (binding.is_setpoint, binding.site_names, binding.site_indices), (False, ("right", "left"), (2, 0))
                )
                self.assertEqual(
                    (binding.element_axis, binding.component_axis), (axis_order.index(1), axis_order.index(2))
                )
                self.assertEqual(binding.shape, tuple(tensor_description["shape"]))
                self.assertEqual(
                    binding.field_components,
                    (
                        (_SpatialField.POSITION, (0, 1, 2), (0, 1, 2)),
                        (_SpatialField.ORIENTATION, (0, 1, 2, 3), (6, 3, 4, 5)),
                    ),
                )
                self.assertEqual(tensor_description, original)

    async def test_spatial_quantities(self) -> None:
        """Split each supported quantity into its motion-gen fields in canonical component order."""
        for kind, components, expected in [
            ("position", ["z", "x", "y"], ((_SpatialField.POSITION, (1, 2, 0)),)),
            ("orientation", ["qw", "qx", "qy", "qz"], ((_SpatialField.ORIENTATION, (0, 1, 2, 3)),)),
            ("linear_velocity", ["z", "y", "x"], ((_SpatialField.LINEAR_VELOCITY, (2, 1, 0)),)),
            (
                "angular_velocity",
                ["angular_z", "angular_x", "angular_y"],
                ((_SpatialField.ANGULAR_VELOCITY, (1, 2, 0)),),
            ),
            (
                "twist",
                ["angular_x", "angular_y", "angular_z", "x", "y", "z"],
                ((_SpatialField.LINEAR_VELOCITY, (3, 4, 5)), (_SpatialField.ANGULAR_VELOCITY, (0, 1, 2))),
            ),
            (
                "wrench",
                ["tx", "ty", "tz", "fx", "fy", "fz"],
                ((_SpatialField.FORCE, (3, 4, 5)), (_SpatialField.MOMENT, (0, 1, 2))),
            ),
            ("force_application_position", ["x", "y", "z"], ((_SpatialField.FORCE_POSITION, (0, 1, 2)),)),
        ]:
            with self.subTest(kind=kind, components=components, expected=expected):
                tensor_description = self._create_tensor_description()
                tensor_description.update(kind=f"frame/{kind}", shape=[1, 2, len(components)])
                tensor_description["axes"][2]["names"] = components
                binding = _bind_spatial_ports({}, {"policy/result": tensor_description}, ["left", "right"])["outputs"][
                    "policy/result"
                ]
                self.assertIs(binding.is_setpoint, False)
                self.assertEqual(
                    binding.field_components,
                    tuple((field, tuple(range(len(indices))), indices) for field, indices in expected),
                )

    async def test_setpoint_and_ignored_spatial_metadata(self) -> None:
        """Route setpoints without interpreting or modifying frame-convention metadata."""
        tensor_description = self._create_tensor_description()
        tensor_description["is_setpoint"] = True
        expected = _bind_spatial_ports({"policy/pose": tensor_description}, {}, ["left", "right"])
        tensor_description.update(
            reference="base", expressed_in="world", spatial={"reference": "base", "expressed_in": {"selector": "self"}}
        )
        original = deepcopy(tensor_description)
        self.assertEqual(_bind_spatial_ports({"policy/pose": tensor_description}, {}, ["left", "right"]), expected)
        self.assertIs(expected["inputs"]["policy/pose"].is_setpoint, True)
        self.assertEqual(tensor_description, original)
        with self.assertRaisesRegex(ValueError, "is_setpoint"):
            _bind_spatial_ports({}, {"policy/pose": tensor_description}, ["left", "right"])

    async def test_invalid_spatial_layout(self) -> None:
        """Reject unsupported quantities, types, batching, and axis layouts."""
        for patch, message in [
            ({"kind": "frame/acceleration"}, "unsupported spatial kind"),
            ({"dtype": "float64"}, "float32 tensors"),
            ({"is_setpoint": "false"}, "is_setpoint"),
            ({"shape": [1, 2, True]}, "positive rank"),
            ({"shape": [2, 2, 7]}, "one system"),
            ({"axes": None}, "every tensor dimension"),
            ({"axes": [{"kind": "time"}, {"kind": "element"}, {"kind": "component"}]}, "expected axes"),
        ]:
            with self.subTest(patch=patch, message=message):
                tensor_description = self._create_tensor_description()
                tensor_description.update(patch)
                with self.assertRaisesRegex(ValueError, message):
                    _bind_spatial_ports({"policy/pose": tensor_description}, {}, ["left", "right"])

    async def test_invalid_spatial_names(self) -> None:
        """Reject ambiguous or missing labels and sites outside the robot spec."""
        for axis, names, message in [
            (1, ["left", "left"], "uniquely"),
            (1, ["left", "missing"], "unknown sites"),
            (2, ["x", "y", "z", "qx", "qy", "qz", "bad"], "permutation"),
            (2, None, "uniquely"),
            (0, [], "system names"),
        ]:
            with self.subTest(axis=axis, names=names, message=message):
                tensor_description = self._create_tensor_description()
                tensor_description["axes"][axis]["names"] = names
                with self.assertRaisesRegex(ValueError, message):
                    _bind_spatial_ports({"policy/pose": tensor_description}, {}, ["left", "right"])

    async def test_composite_output_conflicts(self) -> None:
        """Allow input reuse but reject pose and position outputs writing the same site field."""
        tensor_description = self._create_tensor_description()
        position = deepcopy(tensor_description)
        position.update(kind="frame/position", shape=[1, 2, 3])
        position["axes"][2]["names"] = ["x", "y", "z"]
        ports = {"policy/pose": tensor_description, "policy/position": position}
        self.assertEqual(len(_bind_spatial_ports(ports, {}, ["left", "right"])["inputs"]), 2)
        with self.assertRaisesRegex(ValueError, "overlapping spatial outputs"):
            _bind_spatial_ports({}, ports, ["left", "right"])

    async def test_empty_bindings_and_invalid_site_space(self) -> None:
        """Accept an empty interface and reject duplicate or invalid robot site names."""
        self.assertEqual(_bind_spatial_ports({}, {}, []), {"inputs": {}, "outputs": {}})
        for site_space in (["left", "left"], [None]):
            with self.assertRaisesRegex(ValueError, "site_space"):
                _bind_spatial_ports({}, {}, site_space)

    async def test_lab_single_frame(self) -> None:
        """Verify lab single frame."""
        for connection, site in [
            ("state:robot:root_quat_w", "robot"),
            ("state:camera_wrist:quat_w_world", "camera_wrist"),
            ("state:imu:quat_w", "imu"),
            ("state:tool_frames:source_quat_w", "tool_frames"),
        ]:
            with self.subTest(connection=connection, site=site):
                for batch_axis in [None, {"kind": "system"}]:
                    with self.subTest(batch_axis=batch_axis):
                        description = {
                            "type": "tensor",
                            "dtype": "float32",
                            "kind": "frame/orientation",
                            "shape": [1, 4],
                            "axes": [batch_axis, {"kind": "component", "names": ["qx", "qy", "qz", "qw"]}],
                            "isaaclab_connection": connection,
                        }
                        original = deepcopy(description)
                        if batch_axis is None:
                            with self.assertRaisesRegex(ValueError, "expected axes"):
                                _bind_spatial_ports({"in/q": description}, {}, [site])
                            self.assertEqual(description, original)
                            continue
                        bindings = _bind_spatial_ports({"in/q": description}, {"out/q": description}, [site])
                        for direction, key in (("inputs", "in/q"), ("outputs", "out/q")):
                            binding = bindings[direction][key]
                            self.assertEqual(binding.site_names, (site,))
                            self.assertIsNone(binding.element_axis)
                            self.assertEqual(binding.component_axis, 1)
                            self.assertEqual(binding.shape, (1, 4))
                        self.assertEqual(description, original)

    async def test_lab_input_property_collisions(self) -> None:
        """Reject distinct Lab quantities that would silently read the same state component."""
        for kind, properties in [
            ("frame/position", ("root_link_pos_w", "root_com_pos_w")),
            ("frame/linear_velocity", ("root_com_lin_vel_w", "root_com_lin_vel_b")),
        ]:
            with self.subTest(kind=kind):
                ports = {
                    prop: {
                        "type": "tensor",
                        "dtype": "float32",
                        "kind": kind,
                        "shape": [1, 3],
                        "axes": [{"kind": "system"}, {"kind": "component", "names": ["x", "y", "z"]}],
                        "isaaclab_connection": f"state:robot:{prop}",
                    }
                    for prop in properties
                }
                original = deepcopy(ports)
                for order in (ports, dict(reversed(list(ports.items())))):
                    with self.assertRaisesRegex(ValueError, "ambiguous Lab spatial inputs"):
                        _bind_spatial_ports(order, {}, ["robot"])
                self.assertEqual(ports, original)

                # Reading the same property at multiple graph inputs remains valid.
                duplicate = {"first": ports[properties[0]], "second": deepcopy(ports[properties[0]])}
                self.assertEqual(len(_bind_spatial_ports(duplicate, {}, ["robot"])["inputs"]), 2)

                # Estimated and setpoint values live in different RobotState objects.
                ports[properties[1]]["is_setpoint"] = True
                self.assertEqual(len(_bind_spatial_ports(ports, {}, ["robot"])["inputs"]), 2)

                # Explicit distinct frame names resolve the collision.
                for prop, description in ports.items():
                    description.pop("is_setpoint", None)
                    description["shape"].insert(1, 1)
                    description["axes"].insert(1, {"kind": "element", "names": [prop]})
                self.assertEqual(len(_bind_spatial_ports(ports, {}, list(properties))["inputs"]), 2)

    async def test_explicit_elements_override_lab_connection(self) -> None:
        """Verify explicit elements override lab connection."""
        tensor_description = self._create_tensor_description()
        tensor_description["isaaclab_connection"] = "state:robot:root_pose_w"
        binding = _bind_spatial_ports({"in/p": tensor_description}, {}, ["left", "right"])["inputs"]["in/p"]
        self.assertEqual(binding.site_names, ("right", "left"))

    async def test_no_ambiguous_lab_fallback(self) -> None:
        """Verify no ambiguous lab fallback."""
        for connection in [None, "state::pos_w", "state:camera", "command:pose", "write:robot:pose"]:
            with self.subTest(connection=connection):
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": "frame/position",
                    "shape": [1, 3],
                    "axes": [{"kind": "system"}, {"kind": "component", "names": ["x", "y", "z"]}],
                    "isaaclab_connection": connection,
                }
                with self.assertRaisesRegex(ValueError, "expected axes"):
                    _bind_spatial_ports({"in/p": description}, {}, ["root"])

    async def test_partial_spatial_inputs(self) -> None:
        """Verify partial spatial inputs."""
        for kind, names, expected in [
            (
                "twist",
                ["angular_z", "x", "y"],
                ((_SpatialField.LINEAR_VELOCITY, (0, 1), (1, 2)), (_SpatialField.ANGULAR_VELOCITY, (2,), (0,))),
            ),
            ("wrench", ["tz", "tx"], ((_SpatialField.MOMENT, (0, 2), (1, 0)),)),
            ("wrench", ["fx", "fy", "fz"], ((_SpatialField.FORCE, (0, 1, 2), (0, 1, 2)),)),
            ("linear_velocity", ["z", "x"], ((_SpatialField.LINEAR_VELOCITY, (0, 2), (1, 0)),)),
            ("angular_velocity", ["angular_y"], ((_SpatialField.ANGULAR_VELOCITY, (1,), (0,)),)),
        ]:
            with self.subTest(kind=kind, names=names, expected=expected):
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": "frame/" + kind,
                    "shape": [1, len(names)],
                    "axes": [{"kind": "element", "names": ["root"]}, {"kind": "component", "names": names}],
                }
                binding = _bind_spatial_ports({"in/p": description}, {}, ["root"])["inputs"]["in/p"]
                self.assertEqual(binding.field_components, expected)
                with self.assertRaisesRegex(ValueError, "components"):
                    _bind_spatial_ports({}, {"out/p": description}, ["root"])

    async def test_wrench_rejects_legacy_moment_labels(self) -> None:
        """Verify wrench rejects legacy moment labels."""
        description = {
            "type": "tensor",
            "dtype": "float32",
            "kind": "frame/wrench",
            "shape": [1, 2],
            "axes": [{"kind": "element", "names": ["root"]}, {"kind": "component", "names": ["tx", "mx"]}],
        }
        with self.assertRaisesRegex(ValueError, "components"):
            _bind_spatial_ports({"in/p": description}, {}, ["root"])

    async def test_minimal_spec_lab_frames_and_joint_acceleration(self) -> None:
        """Verify minimal spec lab frames and joint acceleration."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        import yaml
        from isaacsim.robot_motion.leapp_deploy import create_minimal_robot_spec

        def port(name: str, kind: str, components: list[str], connection: str) -> dict:
            return {
                "name": name,
                "type": "tensor",
                "dtype": "float32",
                "kind": kind,
                "shape": [1, len(components)],
                "axes": [{"kind": "system"}, {"kind": "component", "names": components}],
                "isaaclab_connection": connection,
            }

        ports = [
            port("q", "frame/orientation", ["qx", "qy", "qz", "qw"], "state:robot:root_quat_w"),
            port("camera", "frame/position", ["x", "y", "z"], "state:camera_wrist:pos_w"),
            port("velocity", "frame/twist", ["x", "y", "angular_z"], "command:base_velocity"),
            port("joint_acc", "state/joint/acceleration", ["j1", "j2"], "state:robot:joint_acc"),
        ]
        path = tmp_path / "policy.yaml"
        path.write_text(
            yaml.safe_dump(
                {
                    "models": {"policy": {"inputs": ports, "outputs": []}},
                    "pipeline": {"inputs": {"policy": [p["name"] for p in ports]}, "outputs": {}},
                }
            )
        )
        spec = create_minimal_robot_spec(path)
        self.assertEqual(spec.site_space, ["robot", "camera_wrist", "base_velocity"])
        self.assertEqual(spec.joint_space, [])
        self.assertEqual(spec.signals["joint_acc"].shape, (2,))

    async def test_lab_fallback_rejects_multiple_systems_or_unnamed_bodies(self) -> None:
        """Verify lab fallback rejects multiple systems or unnamed bodies."""
        for shape, axes in [
            ([2, 3], [None, {"kind": "component", "names": ["x", "y", "z"]}]),
            ([1, 2, 3], [None, None, {"kind": "component", "names": ["x", "y", "z"]}]),
        ]:
            with self.subTest(shape=shape, axes=axes):
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": "frame/position",
                    "shape": shape,
                    "axes": axes,
                    "isaaclab_connection": "state:robot:body_pos_w",
                }
                with self.assertRaises(ValueError):
                    _bind_spatial_ports({"in/p": description}, {}, ["robot"])

    async def test_lab_virtual_element_follows_system(self) -> None:
        """Verify lab virtual element follows system."""
        from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _normalize_lab_spatial_description

        description = {
            "kind": "frame/orientation",
            "shape": [1, 4],
            "axes": [{"kind": "system"}, {"kind": "component", "names": ["qx", "qy", "qz", "qw"]}],
            "isaaclab_connection": "state:robot:root_quat_w",
        }
        original = deepcopy(description)
        normalized = _normalize_lab_spatial_description(description)
        self.assertEqual(normalized["shape"], [1, 1, 4])
        self.assertEqual([axis["kind"] for axis in normalized["axes"]], ["system", "element", "component"])
        self.assertEqual(normalized["axes"][1]["names"], ["robot"])
        self.assertEqual(description, original)

    async def test_lab_pose_command(self) -> None:
        """Verify lab pose command."""
        for shape, axes, valid in [
            (
                [1, 7],
                [{"kind": "system"}, {"kind": "component", "names": ["x", "y", "z", "qx", "qy", "qz", "qw"]}],
                True,
            ),
            (
                [1, 2, 7],
                [{"kind": "system"}, None, {"kind": "component", "names": ["x", "y", "z", "qx", "qy", "qz", "qw"]}],
                False,
            ),
        ]:
            with self.subTest(shape=shape, axes=axes, valid=valid):
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": "frame/pose",
                    "shape": shape,
                    "axes": axes,
                    "isaaclab_connection": "command:target_pose",
                    "is_setpoint": True,
                }
                if not valid:
                    with self.assertRaises(ValueError):
                        _bind_spatial_ports({"in/pose": description}, {}, ["target_pose"])
                    return
                binding = _bind_spatial_ports({"in/pose": description}, {}, ["target_pose"])["inputs"]["in/pose"]
                self.assertEqual(binding.site_names, ("target_pose",))
                self.assertEqual(binding.shape, (1, 7))
                self.assertIsNone(binding.element_axis)
                self.assertTrue(binding.is_setpoint)

    async def test_twist_rejects_legacy_component_labels(self) -> None:
        """Verify twist rejects legacy component labels."""
        for component in ["vx", "vy", "vz", "wx", "wy", "wz"]:
            with self.subTest(component=component):
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": "frame/twist",
                    "shape": [1, 1],
                    "axes": [{"kind": "element", "names": ["command"]}, {"kind": "component", "names": [component]}],
                }
                with self.assertRaisesRegex(ValueError, "components"):
                    _bind_spatial_ports({"in/v": description}, {}, ["command"])

    async def test_lab_root_properties_keep_distinct_entities(self) -> None:
        """Verify lab root properties keep distinct entities."""
        ports = {
            f"in/{entity}": {
                "type": "tensor",
                "dtype": "float32",
                "kind": "frame/orientation",
                "shape": [1, 4],
                "axes": [{"kind": "system"}, {"kind": "component", "names": ["qx", "qy", "qz", "qw"]}],
                "isaaclab_connection": f"state:{entity}:root_quat_w",
            }
            for entity in ("robot", "object")
        }
        bindings = _bind_spatial_ports(ports, {}, ["object", "robot"])["inputs"]
        self.assertEqual(bindings["in/robot"].site_names, ("robot",))
        self.assertEqual(bindings["in/robot"].site_indices, (1,))
        self.assertEqual(bindings["in/object"].site_names, ("object",))
        self.assertEqual(bindings["in/object"].site_indices, (0,))

    async def test_standalone_velocity_rejects_old_labels(self) -> None:
        """Verify standalone velocity rejects old labels."""
        for kind, components in [("linear_velocity", ["vx", "vy", "vz"]), ("angular_velocity", ["wx", "wy", "wz"])]:
            with self.subTest(kind=kind, components=components):
                description = {
                    "type": "tensor",
                    "dtype": "float32",
                    "kind": f"frame/{kind}",
                    "shape": [1, 3],
                    "axes": [{"kind": "element", "names": ["robot"]}, {"kind": "component", "names": components}],
                }
                with self.assertRaisesRegex(ValueError, "components"):
                    _bind_spatial_ports({"in/v": description}, {}, ["robot"])
