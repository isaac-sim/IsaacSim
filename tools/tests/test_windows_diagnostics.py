# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify Windows path diagnostics, redaction, and failure isolation."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from source.libraries import windows_diagnostics as diagnostics


class WindowsDiagnosticsTests(unittest.TestCase):
    """Check path evidence, credential redaction, and diagnostic failures."""

    def test_snapshot_preserves_search_order_and_reports_quote_forms(self) -> None:
        """Retain inherited quotes even when the effective PATH has been normalized."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            tools = root / "tools"
            tools.mkdir()
            (tools / "cl.exe").touch()
            inherited = {"CI_JOB_ID": "123", "Path": f'{tools};"C:\\Program Files (x86)\\Microsoft;;%MISSING%'}
            effective = {"PATH": str(tools), "WindowsSdkDir": str(root / "sdk")}
            with contextlib.redirect_stdout(io.StringIO()):
                diagnostics.log_windows_diagnostics(root, "before", effective, inherited=inherited)
            report = json.loads(next((root / "_build/ci/timings/123").glob("*.json")).read_text())
            paths = report["environments"]["inherited"]["path"]
            self.assertEqual([entry["index"] for entry in paths], [0, 1, 2, 3])
            self.assertIn("unmatched quote", paths[1]["issues"])
            self.assertIn("empty entry searches the current directory", paths[2]["issues"])
            self.assertIn("unexpanded variable", paths[3]["issues"])
            self.assertTrue(paths[0]["directory_exists"])
            self.assertEqual(
                report["environments"]["effective"]["tool_candidates_in_path_order"]["cl.exe"],
                [str(tools / "cl.exe")],
            )
            self.assertEqual(
                report["environments"]["effective"]["variables"]["WindowsSdkDir"], effective["WindowsSdkDir"]
            )

    def test_redacts_credentials_from_paths_context_and_artifacts(self) -> None:
        """Never expose tokens or arbitrary environment variables in reports or stdout."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            environment = {
                "PATH": "C:\\secret-value;https://user:password@host/private?auth=hidden",
                "GITLAB_AUTH_TOKEN": "secret-value",
                "UNRELATED_PRIVATE_DATA": "do-not-log",
            }
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                diagnostics.log_windows_diagnostics(
                    root,
                    "failed",
                    environment,
                    inherited=environment,
                    context={"stderr": "bad secret-value"},
                    force=True,
                )
            text = output.getvalue() + next((root / "_build/ci/timings/local").glob("*.json")).read_text()
            for value in ("secret-value", "password", "auth=hidden", "do-not-log", "GITLAB_AUTH_TOKEN"):
                self.assertNotIn(value, text)
            self.assertIn("<redacted>", text)
            self.assertIn("<redacted-url>", text)

    def test_local_success_is_quiet_and_artifact_failure_is_nonfatal(self) -> None:
        """Logging is optional locally and cannot replace the original build failure."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                diagnostics.log_windows_diagnostics(root, "before", {}, inherited={})
            self.assertEqual(output.getvalue(), "")
            self.assertFalse((root / "_build/ci/timings").exists())
            with (
                mock.patch.object(Path, "write_text", side_effect=OSError("sensitive-error")),
                contextlib.redirect_stdout(output),
                contextlib.redirect_stderr(output),
            ):
                diagnostics.log_windows_diagnostics(root, "failed", {}, inherited={}, force=True)
            self.assertIn("Windows diagnostics unavailable (OSError)", output.getvalue())
            self.assertNotIn("sensitive-error", output.getvalue())

    def test_generated_assignments_are_inspected_without_running_commands(self) -> None:
        """Show dependency-added paths without copying secrets or executing batch files."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            script = root / ".pixi/bld/recipe/hash/work/build_env.bat"
            script.parent.mkdir(parents=True)
            script.write_text(
                '@SET "PREFIX=C:\\prefix"\n@SET "Path=%PREFIX%\\bin;%Path%"\n'
                '@SET "SECRET_PAYLOAD=do-not-log"\n@CALL malicious-command\n',
                encoding="utf-8",
            )
            with contextlib.redirect_stdout(io.StringIO()):
                diagnostics.log_dependency_activation(root, {"PATH": "C:\\original"}, since=0)
            report_text = next((root / "_build/ci/timings/local").glob("*.json")).read_text()
            report = json.loads(report_text)
            self.assertEqual(
                [entry["value"] for entry in report["environments"]["effective"]["path"]],
                ["C:\\prefix\\bin", "C:\\original"],
            )
            self.assertIn(str(script), report["context"]["script"])
            self.assertNotIn("do-not-log", report_text)
            self.assertNotIn("malicious-command", report_text)


if __name__ == "__main__":
    unittest.main()
