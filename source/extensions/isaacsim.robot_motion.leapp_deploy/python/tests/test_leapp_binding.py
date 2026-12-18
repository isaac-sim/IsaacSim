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

"""External-port discovery tests; no LEAPP runtime or simulator is needed."""

from __future__ import annotations

import tempfile
from pathlib import Path

import omni.kit.test
import yaml
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import _read_external_ports


def _write_description(tmp_path: Path, description: dict) -> Path:
    path = tmp_path / "policy.yaml"
    path.write_text(yaml.safe_dump(description, sort_keys=False), encoding="utf-8")
    return path


class TestLeappBinding(omni.kit.test.AsyncTestCase):
    """External-port discovery tests; no LEAPP runtime or simulator is needed."""

    def _create_description(self) -> dict:
        return {
            "models": {
                "observation": {
                    "inputs": [{"name": "q", "kind": "joint/position"}, {"name": "memory"}],
                    "outputs": [{"name": "features"}],
                },
                "actor": {"inputs": [{"name": "features"}], "outputs": [{"name": "action"}, {"name": "memory"}]},
            },
            "pipeline": {
                "inputs": {"observation": ["q"]},
                "outputs": {"actor": ["action"]},
                "data_flow": {"observation/features": ["actor/features"]},
                "feedback_flow": {"actor/memory": ["observation/memory"]},
            },
        }

    async def test_only_external_ports(self) -> None:
        """Return only pipeline-exposed tensors, preserving their metadata."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        description = self._create_description()
        inputs, outputs = _read_external_ports(_write_description(tmp_path, description))
        self.assertEqual(inputs, {"observation/q": description["models"]["observation"]["inputs"][0]})
        self.assertEqual(outputs, {"actor/action": description["models"]["actor"]["outputs"][0]})

    async def test_declaration_order(self) -> None:
        """Preserve the tensor order declared in the pipeline inputs."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        description = self._create_description()
        description["pipeline"]["inputs"]["observation"] = ["memory", "q"]
        inputs, _ = _read_external_ports(_write_description(tmp_path, description))
        self.assertEqual(list(inputs), ["observation/memory", "observation/q"])

    async def test_empty_pipeline_ports(self) -> None:
        """Return empty dictionaries when the pipeline exposes no ports."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        path = _write_description(tmp_path, {"models": {}, "pipeline": {"inputs": {}, "outputs": {}}})
        self.assertEqual(_read_external_ports(path), ({}, {}))

    async def test_invalid_references(self) -> None:
        """Reject missing references, duplicate declarations, and invalid port names or lists."""
        for case, message in [
            ("missing_model", "models.observation must be a mapping"),
            ("missing_description", "has no input description"),
            ("duplicate_description", "Duplicate tensor description"),
            ("duplicate_port", "Duplicate external port"),
            ("invalid_names", "must be a list"),
            ("invalid_name", "non-empty name"),
        ]:
            with self.subTest(case=case, message=message):
                tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
                description = self._create_description()
                if case == "missing_model":
                    del description["models"]["observation"]
                elif case == "missing_description":
                    description["pipeline"]["inputs"]["observation"] = ["missing"]
                elif case == "duplicate_description":
                    description["models"]["observation"]["inputs"].append({"name": "q"})
                elif case == "duplicate_port":
                    description["pipeline"]["inputs"]["observation"] = ["q", "q"]
                elif case == "invalid_names":
                    description["pipeline"]["inputs"]["observation"] = "q"
                else:
                    description["pipeline"]["inputs"]["observation"] = ["bad/name"]
                with self.assertRaisesRegex(ValueError, message):
                    _read_external_ports(_write_description(tmp_path, description))

    async def test_invalid_yaml_or_structure(self) -> None:
        """Reject malformed YAML and missing or invalid document structure."""
        for document in ["[", "null", "[]", "models: {}"]:
            with self.subTest(document=document):
                tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
                path = tmp_path / "invalid.yaml"
                path.write_text(document, encoding="utf-8")
                with self.assertRaises(ValueError):
                    _read_external_ports(path)

    async def test_missing_file(self) -> None:
        """Propagate FileNotFoundError when the export path does not exist."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        with self.assertRaises(FileNotFoundError):
            _read_external_ports(tmp_path / "missing.yaml")
