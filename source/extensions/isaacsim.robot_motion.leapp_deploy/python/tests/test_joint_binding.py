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

"""Joint binding contracts, independent of model execution and simulator state."""

from __future__ import annotations

import tempfile
from copy import deepcopy
from pathlib import Path

import omni.kit.test
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _bind_joint_ports, _JointField, _read_external_ports


class TestJointBinding(omni.kit.test.AsyncTestCase):
    """Joint binding contracts, independent of model execution and simulator state."""

    def _create_tensor(self) -> dict:
        return {
            "name": "q",
            "type": "tensor",
            "dtype": "float32",
            "shape": [1, 2],
            "kind": "joint/position",
            "axes": [{"kind": "system"}, {"kind": "element", "names": ["elbow", "shoulder"]}],
        }

    async def test_yaml_to_joint_bindings(self) -> None:
        """Resolve YAML ports into state destinations, joint fields, and reordered joint indices."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        tensor = self._create_tensor()
        import yaml

        target = dict(tensor, name="target", is_setpoint=True)
        effort = dict(tensor, name="effort", kind="joint/effort")
        document = {
            "models": {"policy": {"inputs": [tensor, target], "outputs": [effort]}},
            "pipeline": {"inputs": {"policy": ["q", "target"]}, "outputs": {"policy": ["effort"]}},
        }
        path = tmp_path / "policy.yaml"
        path.write_text(yaml.safe_dump(document), encoding="utf-8")
        inputs, outputs = _read_external_ports(path)
        bindings = _bind_joint_ports(inputs, outputs, ["shoulder", "wrist", "elbow"])
        measured = bindings["inputs"]["policy/q"]
        self.assertEqual((measured.is_setpoint, measured.field), (False, _JointField.POSITION))
        self.assertEqual(measured.joint_names, ("elbow", "shoulder"))
        self.assertEqual(measured.joint_indices, (2, 0))
        self.assertIs(bindings["inputs"]["policy/target"].is_setpoint, True)
        desired = bindings["outputs"]["policy/effort"]
        self.assertEqual((desired.is_setpoint, desired.field), (False, _JointField.EFFORT))
        self.assertEqual((desired.shape, desired.element_axis), ((1, 2), 1))

    async def test_supported_layouts_and_fields(self) -> None:
        """Bind each supported joint quantity and axis order without changing its metadata."""
        for shape, axis_kinds in [([2], ["element"]), ([1, 2], ["system", "element"]), ([2, 1], ["element", "system"])]:
            with self.subTest(shape=shape, axis_kinds=axis_kinds):
                for kind, field in [
                    ("joint/position", _JointField.POSITION),
                    ("joint/velocity", _JointField.VELOCITY),
                    ("joint/effort", _JointField.EFFORT),
                ]:
                    with self.subTest(kind=kind, field=field):
                        tensor = self._create_tensor()
                        tensor.update(shape=shape, kind=kind)
                        tensor["axes"] = [
                            {"kind": k, "names": ["elbow", "shoulder"]} if k == "element" else {"kind": k}
                            for k in axis_kinds
                        ]
                        original = deepcopy(tensor)
                        binding = _bind_joint_ports({"policy/q": tensor}, {}, ["shoulder", "elbow"])["inputs"][
                            "policy/q"
                        ]
                        self.assertEqual(
                            (binding.shape, binding.element_axis, binding.field),
                            (tuple(shape), axis_kinds.index("element"), field),
                        )
                        self.assertEqual(tensor, original)

    async def test_invalid_joint_metadata(self) -> None:
        """Reject unsupported tensor kinds, dtypes, shapes, axes, and joint labels."""
        for patch, message in [
            ({"kind": "image"}, "unsupported joint kind"),
            ({"dtype": "float64"}, "float32 tensors"),
            ({"type": "scalar"}, "float32 tensors"),
            ({"is_setpoint": "false"}, "boolean"),
            ({"shape": [True, 2]}, "positive rank"),
            ({"shape": [2, 2]}, "one system"),
            ({"axes": None}, "every tensor dimension"),
            ({"axes": [{"kind": "time"}, {"kind": "element"}]}, "expected axes"),
            ({"axes": [{"kind": "element"}, {"kind": "element"}]}, "expected axes"),
            ({"axes": [{"kind": "system", "names": []}, {"kind": "element"}]}, "system names"),
            ({"axes": [{"kind": "system"}, {"kind": "element", "names": ["elbow"]}]}, "label every joint"),
            ({"axes": [{"kind": "system"}, {"kind": "element", "names": ["elbow", "elbow"]}]}, "duplicate joint"),
        ]:
            with self.subTest(patch=patch, message=message):
                tensor = self._create_tensor()
                tensor.update(patch)
                with self.assertRaisesRegex(ValueError, message):
                    _bind_joint_ports({"policy/q": tensor}, {}, ["shoulder", "elbow"])

    async def test_joint_space_validation(self) -> None:
        """Reject unknown exported joints and invalid robot joint-space names."""
        tensor = self._create_tensor()
        with self.assertRaisesRegex(ValueError, "unknown joints"):
            _bind_joint_ports({"policy/q": tensor}, {}, ["shoulder"])
        with self.assertRaisesRegex(ValueError, "duplicate names"):
            _bind_joint_ports({}, {}, ["shoulder", "shoulder"])
        with self.assertRaisesRegex(ValueError, "non-empty"):
            _bind_joint_ports({}, {}, [None])

    async def test_output_conflicts_and_input_reuse(self) -> None:
        """Allow repeated input reads and distinct output fields; reject conflicting outputs and output setpoints."""
        tensor = self._create_tensor()
        ports = {"a/q": tensor, "b/q": tensor}
        self.assertEqual(len(_bind_joint_ports(ports, {}, ["shoulder", "elbow"])["inputs"]), 2)
        with self.assertRaisesRegex(ValueError, "overlapping joint outputs"):
            _bind_joint_ports({}, ports, ["shoulder", "elbow"])
        ports["b/q"] = dict(tensor, kind="joint/velocity")
        self.assertEqual(len(_bind_joint_ports({}, ports, ["shoulder", "elbow"])["outputs"]), 2)
        tensor["is_setpoint"] = True
        with self.assertRaisesRegex(ValueError, "outputs cannot be setpoints"):
            _bind_joint_ports({}, {"a/q": tensor}, ["shoulder", "elbow"])

    async def test_empty_joint_bindings(self) -> None:
        """Return empty binding dictionaries when no external tensors are supplied."""
        self.assertEqual(_bind_joint_ports({}, {}, []), {"inputs": {}, "outputs": {}})
