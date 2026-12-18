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

"""Tests for run-spec schema validation and the published run-spec JSON schema."""

from __future__ import annotations

import dataclasses
import json
from pathlib import Path
from typing import Any

import omni.kit.test

from ..ingest.trajectory_segments import TelemetryChunkRunSpec
from ..run_spec import (
    NewtonSimulationRunSpec,
    OutputsRunSpec,
    ParameterRunSpec,
    ParameterSpaceRunSpec,
    ParametersRunSpec,
    ResidualsRunSpec,
    SamplingRunSpec,
    SimulationRunSpec,
    SolverRunSpec,
    StageRunSpec,
    SysIdRunSpec,
    TelemetryRunSpec,
    TimeWindowRunSpec,
)
from ..schema_validation import schema_error_issues, validate_sysid_run_spec_payload

_SCHEMA_DIR = Path(__file__).resolve().parents[1] / "resources" / "schemas"


def _load_schema(name: str) -> dict[str, Any]:
    return json.loads((_SCHEMA_DIR / name).read_text(encoding="utf-8"))


def _resolve(node: dict[str, Any], root: dict[str, Any]) -> dict[str, Any]:
    """Follow a local ``#/$defs`` reference or a reference to a sibling schema file.

    Args:
        node: Schema node that may be a reference.
        root: Schema document containing the node.

    Returns:
        The referenced schema node, or ``node`` when it is not a reference.
    """
    reference = node.get("$ref")
    if reference is None:
        return node
    if reference.startswith("#/"):
        target = root
        for part in reference[2:].split("/"):
            target = target[part]
        return target
    return _load_schema(reference)


class RunSpecSchemaFileTests(omni.kit.test.AsyncTestCase):
    """The published JSON schema lists exactly the fields the run-spec dataclasses carry."""

    def _sections(self) -> dict[str, tuple[type, dict[str, Any]]]:
        root = _load_schema("sysid_run_spec.schema.json")
        properties = root["properties"]

        def section(*path: str) -> dict[str, Any]:
            node = root
            for key in path:
                node = _resolve(node["properties"][key], root)
            return node

        return {
            "$": (SysIdRunSpec, root),
            "$.stage": (StageRunSpec, section("stage")),
            "$.telemetry": (TelemetryRunSpec, section("telemetry")),
            "$.telemetry.time_window": (TimeWindowRunSpec, section("telemetry", "time_window")),
            "$.telemetry.chunks[]": (
                TelemetryChunkRunSpec,
                _resolve(properties["telemetry"]["properties"]["chunks"]["items"], root),
            ),
            "$.simulation": (SimulationRunSpec, section("simulation")),
            "$.simulation.newton": (NewtonSimulationRunSpec, section("simulation", "newton")),
            "$.parameters": (ParametersRunSpec, section("parameters")),
            "$.parameters.space": (ParameterSpaceRunSpec, section("parameters", "space")),
            "$.parameters.selected[]": (
                ParameterRunSpec,
                _resolve(properties["parameters"]["properties"]["selected"]["items"], root),
            ),
            "$.solver": (SolverRunSpec, section("solver")),
            "$.residuals": (ResidualsRunSpec, section("residuals")),
            "$.outputs": (OutputsRunSpec, section("outputs")),
            "$.sampling": (SamplingRunSpec, section("sampling")),
        }

    async def test_schema_properties_match_the_dataclass_fields(self) -> None:
        for path, (dataclass_type, node) in self._sections().items():
            with self.subTest(section=path):
                field_names = {item.name for item in dataclasses.fields(dataclass_type)}
                self.assertEqual(
                    set(node["properties"]),
                    field_names,
                    f"{path} in sysid_run_spec.schema.json does not list the fields of {dataclass_type.__name__}.",
                )

    async def test_schema_defaults_match_the_dataclass_defaults(self) -> None:
        for path, (dataclass_type, node) in self._sections().items():
            for item in dataclasses.fields(dataclass_type):
                declared = node["properties"].get(item.name, {})
                if "default" not in declared or item.default is dataclasses.MISSING:
                    continue
                with self.subTest(field=f"{path}.{item.name}"):
                    self.assertEqual(declared["default"], item.default)

    async def test_every_dataclass_section_is_compared(self) -> None:
        """A nested dataclass added to the run spec must be added to the comparison above."""
        compared = {dataclass_type for dataclass_type, _node in self._sections().values()}
        pending = [SysIdRunSpec]
        reachable: set[type] = set()
        while pending:
            dataclass_type = pending.pop()
            if dataclass_type in reachable:
                continue
            reachable.add(dataclass_type)
            for item in dataclasses.fields(dataclass_type):
                if item.default_factory is not dataclasses.MISSING and dataclasses.is_dataclass(item.default_factory):
                    pending.append(item.default_factory)
        self.assertLessEqual(reachable, compared)


class RunSpecPayloadValidationTests(omni.kit.test.AsyncTestCase):
    """Malformed run-spec values are reported as schema errors."""

    @staticmethod
    def _error_paths(payload: dict[str, Any]) -> list[str]:
        return [issue.path for issue in schema_error_issues(validate_sysid_run_spec_payload(payload))]

    async def test_default_run_spec_has_no_schema_errors(self) -> None:
        self.assertEqual(self._error_paths(SysIdRunSpec().to_dict()), [])

    async def test_solver_values_of_the_wrong_type_or_range_are_errors(self) -> None:
        invalid = {
            "bo_initial_samples": (None, "8", True, 0, 2.5),
            "bo_candidate_count": (None, "8", 0),
            "bo_batch_size": (None, "8", 0),
            "gd_num_restarts": (None, "2", 0),
            "gd_learning_rate": (None, "0.1", True, 0, -0.5),
            "cma_sigma": (None, "0.3", 0),
            "cma_population_size": ("8", True, 0, 2.5),
            "cma_batch_size": ("8", 0),
            "use_analytical_jacobian": ("false", 1, None),
            "use_analytical_presolve": ("true", 0),
        }
        for key, values in invalid.items():
            for value in values:
                with self.subTest(key=key, value=value):
                    self.assertEqual(
                        self._error_paths({"schema_version": 2, "solver": {key: value}}), [f"$.solver.{key}"]
                    )

    async def test_unset_cma_sizes_select_the_optimizer_default(self) -> None:
        payload = {"schema_version": 2, "solver": {"cma_population_size": None, "cma_batch_size": None}}
        self.assertEqual(self._error_paths(payload), [])
        payload = {"schema_version": 2, "solver": {"cma_population_size": 16, "cma_batch_size": 4}}
        self.assertEqual(self._error_paths(payload), [])

    async def test_parameter_indices_must_be_integers(self) -> None:
        row = {"param_type": "joint_friction", "dof_index": "0", "link_index": None, "component_index": 1.5}
        self.assertEqual(
            self._error_paths({"schema_version": 2, "parameters": {"selected": [row]}}),
            [
                "$.parameters.selected[0].dof_index",
                "$.parameters.selected[0].link_index",
                "$.parameters.selected[0].component_index",
            ],
        )
        row = {"param_type": "joint_friction", "dof_index": 0, "link_index": -1, "component_index": 0}
        self.assertEqual(self._error_paths({"schema_version": 2, "parameters": {"selected": [row]}}), [])
