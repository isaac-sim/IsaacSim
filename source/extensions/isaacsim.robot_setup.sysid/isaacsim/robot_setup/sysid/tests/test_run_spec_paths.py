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

"""Tests for resolving the filesystem paths carried by a run specification."""

from __future__ import annotations

import tempfile
from pathlib import Path, PureWindowsPath

import omni.kit.test

from ..run_spec import SysIdRunSpec
from ..run_spec_paths import (
    RUN_SPEC_LOCAL_PATH_FIELDS,
    RUN_SPEC_LOCAL_PATH_KEYS,
    default_provenance_path,
    is_run_spec_non_local_path,
    resolve_run_spec_local_path,
    resolve_run_spec_local_paths,
)


class RunSpecPathTests(omni.kit.test.AsyncTestCase):
    """Run-spec paths resolve against the run-spec directory and leave non-local values alone."""

    async def test_relative_paths_resolve_against_the_run_spec_directory(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder).resolve()
            self.assertEqual(resolve_run_spec_local_path("data/run.csv", base), str(base / "data" / "run.csv"))
            self.assertEqual(resolve_run_spec_local_path("../run.csv", base / "specs"), str(base / "run.csv"))
            absolute = base / "elsewhere" / "robot.usd"
            self.assertEqual(resolve_run_spec_local_path(str(absolute), base / "specs"), str(absolute))

    async def test_home_directory_is_expanded(self) -> None:
        resolved = resolve_run_spec_local_path("~/sysid/run.csv", Path("/unused"))
        self.assertEqual(resolved, str((Path.home() / "sysid" / "run.csv").resolve()))

    async def test_empty_and_non_local_values_are_returned_unchanged(self) -> None:
        base = Path("/specs")
        for value in ("", "omniverse://server/robots/arm.usd", "https://example.com/arm.usd", "anon:0x1234:tmp.usda"):
            with self.subTest(value=value):
                self.assertEqual(resolve_run_spec_local_path(value, base), value)
        self.assertTrue(is_run_spec_non_local_path("omniverse://server/arm.usd"))
        self.assertTrue(is_run_spec_non_local_path("anon:0x1234"))
        self.assertFalse(is_run_spec_non_local_path("file:///data/arm.usd"))
        self.assertFalse(is_run_spec_non_local_path("FILE:///data/arm.usd"))
        self.assertFalse(is_run_spec_non_local_path("data/arm.usd"))

    async def test_file_urls_become_local_paths(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder).resolve() / "my robot.usd"
            self.assertEqual(resolve_run_spec_local_path(target.as_uri(), Path("/unused")), str(target))

    async def test_file_url_with_a_host_keeps_the_host(self) -> None:
        """``file://host/share/...`` names a network share, not a path below the run-spec directory."""
        base = Path("/specs").resolve()
        resolved = resolve_run_spec_local_path("file://fileserver/share/run.csv", base)

        self.assertEqual(resolved, str(Path("//fileserver/share/run.csv").resolve()))
        self.assertIn("fileserver", resolved)
        self.assertFalse(resolved.startswith(str(base)))

    async def test_windows_absolute_paths_are_not_rebased(self) -> None:
        """A drive or UNC path stays intact when the run spec is read on another platform."""
        base = Path("/specs").resolve()
        for value in ("C:\\data\\run.csv", "C:/data/run.csv", "\\\\server\\share\\run.csv"):
            with self.subTest(value=value):
                resolved = resolve_run_spec_local_path(value, base)
                self.assertEqual(PureWindowsPath(resolved), PureWindowsPath(value))
                self.assertFalse(resolved.startswith(str(base)))

    async def test_every_local_path_field_is_resolved_and_prim_paths_are_not(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder).resolve()
            spec = SysIdRunSpec()
            for owner_name, field_name in RUN_SPEC_LOCAL_PATH_FIELDS:
                setattr(getattr(spec, owner_name), field_name, f"{owner_name}/{field_name}.dat")
            spec.simulation.robot_prim_path = "/World/Robot"
            spec.simulation.source_env_path = "/World/envs/env_0"

            resolve_run_spec_local_paths(spec, base)

            for owner_name, field_name in RUN_SPEC_LOCAL_PATH_FIELDS:
                with self.subTest(field=f"{owner_name}.{field_name}"):
                    self.assertEqual(
                        getattr(getattr(spec, owner_name), field_name),
                        str(base / owner_name / f"{field_name}.dat"),
                    )
            self.assertEqual(spec.simulation.robot_prim_path, "/World/Robot")
            self.assertEqual(spec.simulation.source_env_path, "/World/envs/env_0")

    async def test_unset_fields_stay_empty(self) -> None:
        spec = SysIdRunSpec()
        resolve_run_spec_local_paths(spec, Path("/specs"))
        for owner_name, field_name in RUN_SPEC_LOCAL_PATH_FIELDS:
            self.assertEqual(getattr(getattr(spec, owner_name), field_name), "")
        self.assertEqual(RUN_SPEC_LOCAL_PATH_KEYS, {field_name for _, field_name in RUN_SPEC_LOCAL_PATH_FIELDS})

    async def test_default_provenance_path_sits_next_to_the_telemetry_or_the_stage(self) -> None:
        spec = SysIdRunSpec()
        self.assertEqual(default_provenance_path(spec), Path("sysid_provenance.json"))
        self.assertEqual(default_provenance_path(spec, "anon:0x1234:tmp.usda"), Path("sysid_provenance.json"))
        self.assertEqual(default_provenance_path(spec, "omniverse://server/arm.usd"), Path("sysid_provenance.json"))
        self.assertEqual(default_provenance_path(spec, "/stages/arm.usd"), Path("/stages/arm_sysid_provenance.json"))
        spec.telemetry.source_path = "/data/run_01.csv"
        self.assertEqual(default_provenance_path(spec, "/stages/arm.usd"), Path("/data/run_01_sysid_provenance.json"))
        spec.telemetry.source_path = "file:///data/run_02.csv"
        self.assertEqual(default_provenance_path(spec), Path("/data/run_02_sysid_provenance.json"))
