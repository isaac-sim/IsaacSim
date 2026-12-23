# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check installed-process timing, fixture isolation, and lifecycle failures."""

from __future__ import annotations

import json
import os
import subprocess
import tempfile
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import Mock, patch

import main
from isaacsim.performance.benchmarking import benchmark


class WorkloadTests(unittest.TestCase):
    def workload(self, root: Path, scenario: str = "ready-run") -> main.Workload:
        workload = main.Workload(scenario=scenario, cli="/installed/isaacsim-cli", python="/installed/python")
        workload.root = root
        workload.workspace = root / "workspace"
        workload.env = main._environment(workload.python, root)
        workload.command = [str(workload.cli), "run"]
        workload.expected = "7.0"
        workload.ready_state = b'{"ready": true}'
        return workload

    def test_process_region_excludes_validation(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            workload = self.workload(Path(directory))
            events = []

            @contextmanager
            def measure(name):
                self.assertEqual(name, "process")
                events.append("start")
                yield
                events.append("end")

            def state(_):
                self.assertEqual(events, ["start", "end"])
                return workload.ready_state

            with (
                patch.object(benchmark, "measure", measure),
                patch.object(
                    main.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "Run\nVALUE 42\n", "")
                ) as run,
                patch.object(main, "_state", side_effect=state),
            ):
                workload.run()
            self.assertTrue(run.call_args.kwargs["capture_output"])
            self.assertTrue(run.call_args.kwargs["check"])
            self.assertEqual(run.call_args.kwargs["timeout"], 300)

    def test_rejects_invalid_output_and_changed_state(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            workload = self.workload(Path(directory))
            for output, state in (("wrong", workload.ready_state), ("Run\nVALUE 42\n", b"changed")):
                with (
                    self.subTest(output=output, state=state),
                    patch.object(main.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, output, "")),
                    patch.object(main, "_state", return_value=state),
                    self.assertRaises(RuntimeError),
                ):
                    workload.run()

    def test_startup_requires_exact_version_output(self) -> None:
        """Reject a different version that contains the installed version."""
        workload = self.workload(Path("/fixture"), "startup")
        result = subprocess.CompletedProcess([], 0, "isaacsim-cli 7.0\n", "")
        with patch.object(workload, "_call", return_value=result):
            workload.run()
            result.stdout = "isaacsim-cli 17.0\n"
            with self.assertRaisesRegex(RuntimeError, "Unexpected CLI version"):
                workload.run()

    def test_fixture_contains_only_the_measured_example(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            packaging = root / "packaging-23.2-py3-none-any.whl"
            packaging.write_bytes(b"fixture")
            release = json.loads(main._release(root, packaging).read_text())
            self.assertEqual([item["id"] for item in release["examples"]], ["alpha"])
            self.assertEqual(release["index_url"], (root / "index").as_uri())
            self.assertFalse(release.get("extra_index_urls"))

    def test_first_use_prepares_distinct_workspaces(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            workload = self.workload(Path(directory), "first-use")
            workload._download = Mock()
            workload.prepare_sample()
            first = workload.workspace
            workload.prepare_sample()
            self.assertNotEqual(first, workload.workspace)
            (workload.workspace / ".isaacsim").mkdir(parents=True)
            (workload.workspace / ".isaacsim/active.json").write_text("{}")
            workload.number -= 1
            with self.assertRaisesRegex(RuntimeError, "already has an environment"):
                workload.prepare_sample()

    def test_child_environment_does_not_inherit_harness_paths(self) -> None:
        with patch.dict(os.environ, {"PIP_INDEX_URL": "https://not-used.invalid"}):
            env = main._environment(Path("/installed/python"), Path("/fixture"))
        self.assertNotIn("PIP_INDEX_URL", env)
        self.assertEqual(env["PIP_CONFIG_FILE"], os.devnull)
        self.assertEqual(env["HOME"], "/fixture")

    def test_failed_command_includes_stderr(self) -> None:
        workload = self.workload(Path("/fixture"))
        error = subprocess.CalledProcessError(1, workload.command, stderr="fixture command failed")
        with patch.object(main.subprocess, "run", side_effect=error):
            with self.assertRaisesRegex(RuntimeError, "fixture command failed"):
                workload.run()

    def test_failed_setup_cleans_temporary_directory(self) -> None:
        workload = main.Workload(cli="/missing/cli")
        with self.assertRaises(FileNotFoundError):
            workload.setup()
        root = workload.root
        workload.teardown()
        self.assertFalse(root.exists())

    def test_empty_launcher_reports_interpreter_error(self) -> None:
        """Report the launcher contract error when the shebang is missing."""
        with tempfile.TemporaryDirectory() as directory:
            launcher = Path(directory) / "isaacsim-cli"
            launcher.touch()
            workload = main.Workload(scenario="startup", cli=str(launcher), python="/installed/python")
            self.addCleanup(workload.teardown)
            with self.assertRaisesRegex(RuntimeError, "must use the specified installed interpreter"):
                workload.setup()

    def test_state_requires_ready(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            (workspace / ".isaacsim").mkdir()
            state = workspace / ".isaacsim/active.json"
            state.write_text(json.dumps({"ready": False}))
            with self.assertRaisesRegex(RuntimeError, "not ready"):
                main._state(workspace)
            state.write_text(json.dumps({"ready": True}))
            self.assertEqual(main._state(workspace), state.read_bytes())


if __name__ == "__main__":
    unittest.main()
