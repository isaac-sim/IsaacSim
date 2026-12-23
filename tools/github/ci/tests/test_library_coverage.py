# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate coverage accounting, source identities, and real collector integration."""

from __future__ import annotations

import configparser
import contextlib
import importlib.util
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

from tools.github.ci import library_coverage as coverage_tool

HAS_COLLECTORS = all(importlib.util.find_spec(name) for name in ("coverage", "gcovr"))
STARTUP = coverage_tool.ROOT / "source/libraries/testing/coverage"


class CoverageSummaryTests(unittest.TestCase):
    """Keep unlike metrics separate and avoid inflated coverage percentages."""

    def test_negative_native_line_counts_are_reported_and_normalized(self) -> None:
        """Keep GCC's inconsistent counters from producing an unreadable gcovr trace."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/libraries/isaacsim/common/demo/src/demo.cpp"
            source.parent.mkdir(parents=True)
            source.write_text("int demo() { return 0; }\nint other() { return 1; }\n")
            build = root / "build"
            build.mkdir()
            (build / "demo.gcno").touch()
            (build / "demo.gcda").touch()
            (build / "artifact-state.json").write_text(json.dumps({"repository_root": str(root)}))
            trace = root / "native.json"
            document = {
                "format_version": "1",
                "current_working_directory": str(root),
                "files": [
                    {
                        "file": str(source.relative_to(root)),
                        "lines": [
                            {"line_number": 1, "count": -7, "branches": []},
                            {"line_number": 2, "count": 12, "branches": []},
                        ],
                        "functions": [],
                    }
                ],
            }
            diagnostics = io.StringIO()
            with (
                mock.patch.object(coverage_tool, "ROOT", root),
                mock.patch.object(coverage_tool, "read_gcov_documents", return_value=iter([document])),
                contextlib.redirect_stderr(diagnostics),
            ):
                coverage_tool.collect_relocated_native(build, trace, Path("gcov"), {})
            lines = json.loads(trace.read_text())["files"][0]["lines"]
            self.assertEqual([line["count"] for line in lines], [0, 12])
            self.assertIn(f"Negative GCC line counter in {source.relative_to(root)}:1", diagnostics.getvalue())
            if HAS_COLLECTORS:
                with mock.patch.object(coverage_tool, "ROOT", root):
                    report = coverage_tool.write_native_report(
                        Path(sys.executable), [trace], root / "report", os.environ.copy()
                    )
                self.assertEqual([line["count"] for line in report["files"][0]["lines"]], [0, 12])
                self.assertTrue((root / "report/coverage.xml").is_file())
                self.assertTrue((root / "report/index.html").is_file())

    def test_native_premerge_matches_serial_merge(self) -> None:
        """Merging traces in parallel groups must publish exactly what one serial gcovr merge publishes."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/libraries/isaacsim/common/demo/src/demo.cpp"
            source.parent.mkdir(parents=True)
            source.write_text("".join(f"int f{number}();\n" for number in range(1, 7)))
            traces = []
            for index in range(7):
                trace = root / f"trace-{index}.json"
                trace.write_text(
                    json.dumps(
                        {
                            "gcovr/format_version": "0.14",
                            "files": [
                                {
                                    "file": str(source.relative_to(root)),
                                    "functions": [
                                        {
                                            "name": "_Z2f1v",
                                            "demangled_name": "f1()",
                                            "lineno": 1,
                                            "execution_count": index % 3,
                                            "blocks_percent": 50.0,
                                        }
                                    ],
                                    "lines": [
                                        {
                                            "line_number": number,
                                            "count": (index + number) % 3,
                                            "conditions": [
                                                {
                                                    "conditionno": 0,
                                                    "count": 2,
                                                    "covered": 2 * ((index + number) % 2),
                                                    "not_covered_true": [] if (index + number) % 2 else [0],
                                                    "not_covered_false": [] if (index + number) % 2 else [1],
                                                }
                                            ],
                                            "branches": [
                                                {
                                                    "branchno": 0,
                                                    "count": (index * number) % 2,
                                                    "fallthrough": True,
                                                    "throw": False,
                                                }
                                            ],
                                        }
                                        for number in range(1, 7)
                                    ],
                                }
                            ],
                        }
                    )
                )
                traces.append(trace)
            env = os.environ.copy()
            with mock.patch.object(coverage_tool, "ROOT", root):
                with mock.patch.object(coverage_tool, "PREMERGE_MIN_GROUP_SIZE", len(traces) + 1):
                    serial = coverage_tool.write_native_report(Path(sys.executable), traces, root / "serial", env)
                with mock.patch.object(coverage_tool, "PREMERGE_MIN_GROUP_SIZE", 2):
                    with mock.patch.object(coverage_tool, "run", wraps=coverage_tool.run) as run:
                        parallel = coverage_tool.write_native_report(
                            Path(sys.executable), traces, root / "parallel", env
                        )
                # Three partial merges plus the final report prove the parallel path ran.
                self.assertEqual(run.call_count, 4)
            self.assertEqual(parallel, serial)
            self.assertEqual(
                sorted(path.name for path in (root / "parallel").iterdir()),
                sorted(path.name for path in (root / "serial").iterdir()),
            )

    def test_native_premerge_failure_propagates_and_cleans_up(self) -> None:
        """A failing partial merge must fail the report and leave no scratch files behind."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            traces = [root / f"trace-{index}.json" for index in range(6)]
            scratch_roots: list[Path] = []
            real_premerge = coverage_tool.premerge_traces

            def failing(python: Path, traces: list[Path], scratch: Path, env: dict[str, str]) -> list[Path]:
                scratch_roots.append(scratch)
                with mock.patch.object(coverage_tool, "run", side_effect=subprocess.CalledProcessError(1, "gcovr")):
                    return real_premerge(python, traces, scratch, env)

            with (
                mock.patch.object(coverage_tool, "ROOT", root),
                mock.patch.object(coverage_tool, "premerge_traces", failing),
            ):
                with self.assertRaises(subprocess.CalledProcessError):
                    coverage_tool.write_native_report(Path(sys.executable), traces, root / "report", {})
            self.assertEqual(len(scratch_roots), 1)
            self.assertFalse(scratch_roots[0].exists())
            self.assertFalse((root / "report/coverage.json").exists())

    def test_native_collection_is_bounded_parallel_and_ordered(self) -> None:
        """Overlap two collectors while keeping deterministic output across batches."""
        barrier = threading.Barrier(2, timeout=5)
        active = 0
        maximum = 0
        lock = threading.Lock()

        def collect(command: list[str], **kwargs: object) -> subprocess.CompletedProcess:
            nonlocal active, maximum
            with lock:
                active += 1
                maximum = max(maximum, active)
            barrier.wait()
            with lock:
                active -= 1
            return subprocess.CompletedProcess(command, 0, stdout=json.dumps({"note": command[-1]}), stderr="")

        notes = [Path(f"{number}.gcno") for number in range(6)]
        with mock.patch.object(coverage_tool.subprocess, "run", side_effect=collect):
            documents = list(
                coverage_tool.read_gcov_documents(notes, Path("build"), Path("gcov"), {"ISAACSIM_COVERAGE_JOBS": "2"})
            )
        self.assertEqual(maximum, 2)
        self.assertEqual(documents, [{"note": str(note)} for note in notes])

    def test_native_collection_propagates_worker_failure(self) -> None:
        """Fail collection instead of silently dropping a translation unit."""
        with mock.patch.object(coverage_tool.subprocess, "run", side_effect=subprocess.CalledProcessError(1, ["gcov"])):
            with self.assertRaises(subprocess.CalledProcessError):
                list(coverage_tool.read_gcov_documents([Path("demo.gcno")], Path("build"), Path("gcov"), {}))

    def test_source_commit_prefers_ci_without_requiring_git(self) -> None:
        """CI artifacts retain the pipeline's commit even when a checkout is unavailable."""
        with mock.patch.dict(os.environ, {"CI_COMMIT_SHA": "a" * 40}):
            with mock.patch.object(coverage_tool.subprocess, "run") as run:
                self.assertEqual(coverage_tool.get_source_commit(), "a" * 40)
                run.assert_not_called()

    def test_source_commit_uses_git_for_unset_or_empty_ci_variable(self) -> None:
        """Local runs use HEAD instead of tagging or comparing artifacts with an empty string."""
        for value in (None, "", " "):
            with self.subTest(value=value), mock.patch.dict(os.environ):
                os.environ.pop("CI_COMMIT_SHA", None)
                if value is not None:
                    os.environ["CI_COMMIT_SHA"] = value
                result = subprocess.CompletedProcess([], 0, stdout="b" * 40 + "\n")
                with mock.patch.object(coverage_tool.subprocess, "run", return_value=result) as run:
                    self.assertEqual(coverage_tool.get_source_commit(), "b" * 40)
                    self.assertEqual(run.call_args.kwargs["cwd"], coverage_tool.ROOT)
                    self.assertEqual(run.call_args.args[0], ["git", "rev-parse", "--verify", "HEAD"])

    def test_source_commit_fails_when_git_identity_is_unavailable(self) -> None:
        """Missing Git or HEAD must not silently disable artifact provenance checks."""
        for error in (FileNotFoundError("git"), subprocess.CalledProcessError(128, ["git"])):
            with self.subTest(error=error), mock.patch.dict(os.environ, {"CI_COMMIT_SHA": ""}):
                with mock.patch.object(coverage_tool.subprocess, "run", side_effect=error):
                    with self.assertRaisesRegex(RuntimeError, "Cannot determine the coverage commit"):
                        coverage_tool.get_source_commit()

    def test_native_profiles_union_lines_without_merging_branch_ids(self) -> None:
        """Two profiles cover opposite paths; overlapping source lines count once."""
        first = {
            "gcovr/format_version": "0.14",
            "files": [
                {
                    "file": "demo.cpp",
                    "functions": [],
                    "lines": [
                        {"line_number": 3, "count": 1, "branches": [{"branchno": 0, "count": 1}]},
                        {"line_number": 4, "count": 0, "branches": []},
                    ],
                }
            ],
        }
        second = {
            "gcovr/format_version": "0.14",
            "files": [
                {
                    "file": "demo.cpp",
                    "functions": [],
                    "lines": [
                        {"line_number": 3, "count": 0, "branches": [{"branchno": 0, "count": 0}]},
                        {"line_number": 4, "count": 1, "branches": []},
                    ],
                }
            ],
        }
        merged = coverage_tool.merge_native_lines([first, second])
        self.assertEqual([line["count"] for line in merged["files"][0]["lines"]], [1, 1])
        self.assertTrue(all(not line["branches"] for line in merged["files"][0]["lines"]))
        self.assertEqual(first["files"][0]["lines"][1]["count"], 0)

    def test_summary_uses_statement_counts_not_branch_combined_percent(self) -> None:
        """Excluded traced lines and branch percentages must not inflate line coverage."""
        python_report = {
            "files": {
                "source/libraries/isaacsim/common/demo/python/main.py": {
                    "executed_lines": [1, 2, 3],
                    "summary": {"covered_lines": 2, "num_statements": 4, "percent_covered": 40},
                },
                "source/libraries/isaacsim/common/unimported/python/main.py": {
                    "executed_lines": [],
                    "summary": {"covered_lines": 0, "num_statements": 6},
                },
            }
        }
        native_report = {
            "files": [
                {
                    "file": "source/libraries/isaacsim/common/demo/src/demo.cpp",
                    "lines": [
                        {"line_number": 1, "count": 1},
                        {"line_number": 2, "count": 0},
                    ],
                }
            ]
        }
        summary = coverage_tool.build_summary(python_report, native_report, {"standard": 8, "cpp-tests": 0})
        self.assertEqual(summary["totals"]["python"], {"covered": 2, "total": 10, "percent": 20.0})
        self.assertEqual(summary["totals"]["native"]["percent"], 50)
        self.assertFalse(summary["tests_passed"])
        self.assertEqual(summary["modules"][1]["python"]["percent"], 0)
        self.assertNotIn("native", summary["modules"][1])
        with tempfile.TemporaryDirectory() as directory:
            coverage_tool.write_dashboard(summary, Path(directory))
            html = (Path(directory) / "index.html").read_text()
            self.assertIn("Tests failed", html)
            self.assertIn("20.00%", html)
            self.assertNotIn("__ROWS__", html)

    def test_empty_collector_is_a_report_failure(self) -> None:
        """Missing data must not be reported as zero or complete coverage."""
        with self.assertRaisesRegex(RuntimeError, "no executable"):
            coverage_tool.build_summary({"files": {}}, {"files": []}, {"standard": 0})

    def test_compatibility_modules_use_their_own_source_identity(self) -> None:
        """Legacy import names must not merge compatibility wrappers with current APIs."""
        self.assertEqual(
            coverage_tool.module_for_file(
                "source/libraries/isaacsim_deprecated/core/experimental/prims/python/impl/xform_prim.py"
            ),
            "isaacsim.deprecated.core.experimental.prims",
        )

    def test_sensors_groups_map_to_their_sensors_modules(self) -> None:
        """The sensors groups own their modules under isaacsim.sensors, whichever group a module is in."""
        for source, module in (
            (
                "source/libraries/isaacsim/sensors/participant/python/__init__.py",
                "isaacsim.sensors.participant",
            ),
            (
                "source/libraries/isaacsim/sensors/participant/bindings/python/Bindings.cpp",
                "isaacsim.sensors.participant",
            ),
            (
                "source/libraries/isaacsim/sensors/physics/sensor/src/imu/ImuSensor.cpp",
                "isaacsim.sensors.physics.sensor",
            ),
            ("source/libraries/isaacsim/sensors/models/src/imu/ImuModel.cpp", "isaacsim.sensors.models"),
            (
                "source/libraries/isaacsim_usd_schemas/sensors/isaacsim/sensors/schema/__init__.py",
                "isaacsim.sensors.schema",
            ),
            (
                "source/libraries/isaacsim_usd_schemas/sensors/isaacsim/sensors/schema/impl/__init__.py",
                "isaacsim.sensors.schema",
            ),
            (
                "source/libraries/isaacsim/sensors/physics/providers/include/isaacsim/sensors/physics/providers/PhysicsProvider.hpp",
                "isaacsim.sensors.physics.providers",
            ),
        ):
            with self.subTest(source=source):
                self.assertEqual(coverage_tool.module_for_file(source), module)

    def test_private_headers_belong_to_their_module(self) -> None:
        """Headers a module keeps out of its public include tree are still its sources."""
        source = "source/libraries/isaacsim/server/simulation/private/isaacsim/server/simulation/ParticipantRouter.hpp"
        self.assertTrue((Path(__file__).resolve().parents[4] / source).is_file())
        self.assertEqual(coverage_tool.module_for_file(source), "isaacsim.server.simulation")

    def test_texture_bridge_is_owned_by_the_runtime_module(self) -> None:
        """Coverage for the CMake-built Electron bridge belongs to its registered module."""
        source = "source/libraries/isaacsim/application_runtime/runtime/src/TextureTransport.cpp"
        self.assertTrue((Path(__file__).resolve().parents[4] / source).is_file())
        self.assertEqual(coverage_tool.module_for_file(source), "isaacsim.application_runtime.runtime")

    def test_report_rejects_missing_job_artifacts(self) -> None:
        """Missing inputs must preserve the previous dashboard and avoid tool installation."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dashboard = root / "output/index.html"
            dashboard.parent.mkdir()
            dashboard.write_text("Previous dashboard")
            with mock.patch.multiple(coverage_tool, ROOT=root, OUTPUT=root / "output", INPUTS=root / "inputs"):
                with mock.patch.object(coverage_tool, "install_tools") as install:
                    with self.assertRaisesRegex(
                        RuntimeError,
                        "Missing coverage artifacts from unit-native, unit-python, examples-asset, examples-simulation, examples-robot_motion",
                    ):
                        coverage_tool.aggregate()
                    install.assert_not_called()
            self.assertEqual(dashboard.read_text(), "Previous dashboard")

    def test_report_preserves_dashboard_when_later_suite_has_no_python_data(self) -> None:
        """Validate all inputs before replacing output, even when early suites are complete."""
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(os.environ, {"CI_COMMIT_SHA": "a" * 40}):
            root = Path(directory)
            dashboard = root / "output/index.html"
            dashboard.parent.mkdir()
            dashboard.write_text("Previous dashboard")
            for suite in coverage_tool.SUITES:
                source = root / "inputs" / suite
                (source / "raw").mkdir(parents=True)
                (source / "native.json").write_text("{}")
                metadata = {
                    "commit": os.environ.get("CI_COMMIT_SHA", ""),
                    "statuses": {suite: 0},
                    "paths": [],
                    "profile": "cpp-tests" if suite == "cpp-tests" else "standard",
                }
                (source / "metadata.json").write_text(json.dumps(metadata))
                if suite.startswith("unit-"):
                    (source / "raw/.coverage.unit").write_text("Placeholder")
            with mock.patch.multiple(coverage_tool, ROOT=root, OUTPUT=root / "output", INPUTS=root / "inputs"):
                with mock.patch.object(coverage_tool, "install_tools") as install:
                    with self.assertRaisesRegex(RuntimeError, "Missing Python coverage artifacts from examples-asset"):
                        coverage_tool.aggregate()
                    install.assert_not_called()
            self.assertEqual(dashboard.read_text(), "Previous dashboard")

    def prepare_build(self, root: Path, *, configured: bool) -> list[list[str]]:
        """Run prepare_build against a temporary tree whose build writes its metrics like build.py does.

        Args:
            root: Temporary build root.
            configured: Whether the standard tree already maps its Python sources.

        Returns:
            The commands prepare_build ran.
        """
        build = root / coverage_tool.PROFILES["standard"]
        build.mkdir()
        if configured:
            (build / "coverage-paths").mkdir()
        (build / "stale.gcda").touch()
        wheels = root / "coverage-wheels"
        wheels.mkdir()
        (wheels / "stale.whl").touch()
        commands = []

        def run(command: list[object], **kwargs: object) -> int:
            commands.append([str(part) for part in command])
            if "--generate" in commands[-1]:
                (build / "coverage-paths").mkdir()
            else:
                self.assertTrue((build / "coverage-paths").is_dir())
                self.assertFalse(wheels.exists())
                (build / "source-build-metrics.json").write_text('{"coverage": true}')
            return 0

        with (
            mock.patch.object(coverage_tool, "coverage_enabled", return_value=True),
            mock.patch.object(coverage_tool, "BUILD_ROOT", root),
            mock.patch.object(coverage_tool, "WHEELS", wheels),
            mock.patch.object(coverage_tool, "install_tools", return_value=(Path("python"), Path("gcov"), {})),
            mock.patch.object(coverage_tool, "read_python_paths", return_value=[]),
            mock.patch.object(coverage_tool, "write_python_config"),
            mock.patch.object(coverage_tool, "run", side_effect=run),
        ):
            self.assertEqual(coverage_tool.prepare_build(), 0)
        # Consumers extract this tree beside the release build's metrics, so it must not carry its own.
        self.assertFalse((build / "source-build-metrics.json").exists())
        self.assertFalse((build / "stale.gcda").exists())
        return commands

    def test_prepare_build_configures_an_empty_tree_then_builds_instrumented_wheels(self) -> None:
        """A standalone coverage job configures to map Python sources, then rebuilds with coverage."""
        with tempfile.TemporaryDirectory() as directory:
            configure, build = self.prepare_build(Path(directory), configured=False)
        self.assertIn("--generate", configure)
        self.assertNotIn("--coverage", configure)
        for flag in ("--coverage", "--rebuild", "--wheel", "--skip-developer-environment"):
            self.assertIn(flag, build)

    def test_prepare_build_reuses_a_configured_tree(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            (build,) = self.prepare_build(Path(directory), configured=True)
        self.assertIn("--coverage", build)

    def test_prepare_build_refuses_to_run_without_coverage(self) -> None:
        """An uninstrumented upload from the coverage job would silently replace the test tree."""
        with (
            mock.patch.object(coverage_tool, "coverage_enabled", return_value=False),
            mock.patch.object(coverage_tool, "run") as run,
            self.assertRaisesRegex(RuntimeError, "Coverage is disabled"),
        ):
            coverage_tool.prepare_build()
        run.assert_not_called()

    def test_disabled_coverage_runs_the_existing_command_once(self) -> None:
        """Turning off coverage must not bootstrap reporting tools or change test execution."""
        with mock.patch.dict(os.environ, {"RUN_LIBRARY_COVERAGE": "false"}):
            for suite in coverage_tool.SUITES:
                with self.subTest(suite=suite), mock.patch.object(coverage_tool, "run", return_value=7) as run:
                    self.assertEqual(coverage_tool.run_suite(suite, ["test-command"]), 7)
                    run.assert_called_once_with(["test-command"], env=os.environ.copy(), check=False)

    def test_disabled_coverage_probe_runs_the_command_without_bootstrap(self) -> None:
        """The dedicated probe retains ordinary command behavior when its build is not instrumented."""
        with (
            mock.patch.object(coverage_tool, "coverage_enabled", return_value=False),
            mock.patch.object(coverage_tool, "install_tools") as install,
            mock.patch.object(coverage_tool, "run", return_value=7) as run,
        ):
            self.assertEqual(coverage_tool.run_python_probe(["probe-command"]), 7)
            run.assert_called_once_with(["probe-command"], env=os.environ.copy(), check=False)
            install.assert_not_called()

    def test_python_probe_preserves_failures_and_requires_python_counters(self) -> None:
        """Python-only probes retain instrumentation without pretending to execute native product code."""
        for status, counters in ((0, True), (7, True), (0, False)):
            with self.subTest(status=status, counters=counters), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                (root / "python-probe/raw").mkdir(parents=True)
                (root / "python-probe/raw/.coverage.stale").touch()

                def execute(command: list[str], **kwargs: object) -> int:
                    self.assertEqual(command, ["probe-command"])
                    self.assertIn("COVERAGE_PROCESS_START", kwargs["env"])
                    self.assertFalse((root / "python-probe/raw/.coverage.stale").exists())
                    if counters:
                        (root / "python-probe/raw/.coverage.worker").touch()
                    return status

                with (
                    mock.patch.object(coverage_tool, "coverage_enabled", return_value=True),
                    mock.patch.object(coverage_tool, "INPUTS", root),
                    mock.patch.object(coverage_tool, "install_tools", return_value=(Path("python"), Path("gcov"), {})),
                    mock.patch.object(coverage_tool, "read_python_paths", return_value=[]),
                    mock.patch.object(coverage_tool, "write_python_config", return_value=root / "coverage.rc"),
                    mock.patch.object(coverage_tool, "collect_relocated_native") as native,
                    mock.patch.object(coverage_tool, "run", side_effect=execute),
                ):
                    if counters:
                        self.assertEqual(coverage_tool.run_python_probe(["probe-command"]), status)
                    else:
                        with self.assertRaisesRegex(RuntimeError, "No Python coverage"):
                            coverage_tool.run_python_probe(["probe-command"])
                    native.assert_not_called()

    def test_native_tools_restore_dependencies_before_bootstrapping_pixi(self) -> None:
        """Coverage must reuse the build bundle before its earlier Pixi install, including a cold fallback."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for restored in (4, 0):
                with self.subTest(restored_packages=restored):
                    calls = mock.Mock()
                    calls.restore_cache.return_value = restored
                    calls.ensure_pixi.return_value = root / "pixi"
                    calls.run.return_value = 0
                    with (
                        mock.patch.multiple(coverage_tool, ROOT=root, TOOLS=root / "coverage-tools"),
                        mock.patch.object(sys, "path", list(sys.path)),
                        mock.patch.dict(
                            sys.modules,
                            {
                                "ci.pixi_dependency_cache": mock.Mock(restore_cache=calls.restore_cache),
                                "pixi_run": mock.Mock(ensure_pixi=calls.ensure_pixi),
                            },
                        ),
                        mock.patch.object(coverage_tool, "run", calls.run),
                    ):
                        python, _, _ = coverage_tool.install_tools()
                    self.assertEqual(python, root / ".pixi/envs/build-driver/bin/python")
                    self.assertEqual(
                        [call[0] for call in calls.mock_calls],
                        ["restore_cache", "ensure_pixi", "run", "run"],
                    )
                    calls.restore_cache.assert_called_once_with(root)
                    install = calls.run.call_args_list[0].args[0]
                    self.assertEqual(
                        install,
                        [
                            root / "pixi",
                            "install",
                            "--manifest-path",
                            root / "pixi.toml",
                            "--locked",
                            "--environment",
                            "build-driver",
                        ],
                    )

    def test_python_only_tools_do_not_restore_native_dependencies(self) -> None:
        """Report-only setup must not import the native cache helper or invoke Pixi."""
        with tempfile.TemporaryDirectory() as directory:
            with (
                mock.patch.object(coverage_tool, "TOOLS", Path(directory) / "coverage-tools"),
                mock.patch.object(sys, "path", list(sys.path)),
                mock.patch.dict(sys.modules, {"ci.pixi_dependency_cache": None, "pixi_run": mock.Mock()}),
                mock.patch.object(coverage_tool, "run", return_value=0) as run,
            ):
                python, _, _ = coverage_tool.install_tools(native=False)
            self.assertEqual(python, Path(sys.executable))
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args.args[0][:4], [Path(sys.executable), "-m", "pip", "install"])


class PythonConfigTests(unittest.TestCase):
    """Select the Python coverage measurement mode for a pipeline."""

    def test_branch_measurement_follows_the_pipeline_switch(self) -> None:
        """Branch data keeps the default core; line-only data uses sys.monitoring."""
        cases = {None: ("true", None), "true": ("true", None), "false": ("false", "sysmon")}
        for value, (branch, core) in cases.items():
            with (
                self.subTest(value=value),
                tempfile.TemporaryDirectory() as directory,
                mock.patch.dict(os.environ),
            ):
                os.environ.pop("ISAACSIM_PYTHON_BRANCH_COVERAGE", None)
                if value is not None:
                    os.environ["ISAACSIM_PYTHON_BRANCH_COVERAGE"] = value
                root = Path(directory)
                with mock.patch.object(coverage_tool, "ROOT", root):
                    for capture in (True, False):
                        config = configparser.ConfigParser(interpolation=None)
                        config.read(coverage_tool.write_python_config(root, root / "output", [], capture=capture))
                        self.assertEqual(config["run"]["branch"], branch)
                        self.assertEqual(config["run"].get("core"), core)


@unittest.skipUnless(
    HAS_COLLECTORS, "Install tools/github/ci/requirements-coverage.txt for collector integration tests"
)
class CollectorIntegrationTests(unittest.TestCase):
    """Exercise the actual coverage engines against small isolated programs."""

    def test_invalid_startup_config_fails_the_test_process(self) -> None:
        """A collector startup error must not silently leave an unmeasured passing test."""
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "coverage.rc"
            config.write_text("not a coverage configuration")
            env = os.environ | {"PYTHONPATH": str(STARTUP), "COVERAGE_PROCESS_START": str(config)}
            result = subprocess.run(
                [sys.executable, "-c", "print('test ran')"], env=env, capture_output=True, text=True
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertNotIn("test ran", result.stdout)

    @unittest.skipUnless(shutil.which("cmake") and importlib.util.find_spec("pytest"), "Requires CMake and pytest")
    def test_ctest_configures_the_python_startup_environment(self) -> None:
        """Exercise the actual CMake test helper, including its cleared PYTHONPATH."""
        import coverage

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/libraries/isaacsim/common/demo/python"
            build = root / "build"
            stage = build / "python/demo"
            tools = root / "tools"
            output = root / "output"
            tests = build / "python-tests/isaacsim/common/demo"
            for path in (source, stage, tools, tests, output / "raw", root / "tests/python"):
                path.mkdir(parents=True)
            (source / "__init__.py").write_text("def answer():\n    return 42\n")
            shutil.copy2(source / "__init__.py", stage / "__init__.py")
            (tools / "coverage").symlink_to(Path(coverage.__file__).parent, target_is_directory=True)
            (tests / "test_demo.py").write_text("def test_answer():\n    import demo\n    assert demo.answer() == 42\n")
            with mock.patch.object(coverage_tool, "ROOT", root):
                coverage_tool.write_python_config(tools, output, [(source, stage)], capture=True)
            library_root = STARTUP.parents[1]
            cmake = f"""cmake_minimum_required(VERSION 3.26)
project(coverage_fixture NONE)
enable_testing()
set(BUILD_TESTING ON)
set(ISAACSIM_ENABLE_PYTHON ON)
set(ISAACSIM_LIBRARIES_DIR "{library_root.as_posix()}")
set(ISAACSIM_PYTHON_COVERAGE_DIR "{tools.as_posix()}")
set(Python_EXECUTABLE "{Path(sys.executable).as_posix()}")
include("{library_root.as_posix()}/cmake/IsaacSimModuleCore.cmake")
function(isaacsim_get_module_names name target alias path output)
    set(${{target}} isaacsim-common-demo PARENT_SCOPE)
    set(${{alias}} isaacsim::common::demo PARENT_SCOPE)
    set(${{path}} isaacsim/common/demo PARENT_SCOPE)
    set(${{output}} "${{CMAKE_BINARY_DIR}}/module" PARENT_SCOPE)
endfunction()
function(isaacsim_get_python_stage_dir output)
    set(${{output}} "${{CMAKE_BINARY_DIR}}/python" PARENT_SCOPE)
endfunction()
add_custom_target(stage-isaacsim-common-demo-python-package)
set_target_properties(stage-isaacsim-common-demo-python-package PROPERTIES ISAACSIM_PYTHON_STAGE_STAMP dummy)
include("{library_root.as_posix()}/cmake/IsaacSimTesting.cmake")
isaacsim_add_python_tests(MODULE isaacsim.common.demo)
"""
            (root / "CMakeLists.txt").write_text(cmake)
            subprocess.run(["cmake", "-S", root, "-B", build], check=True, capture_output=True, text=True)
            subprocess.run(
                ["ctest", "--test-dir", build, "--output-on-failure", "--no-tests=error"],
                check=True,
                capture_output=True,
                text=True,
            )
            self.assertTrue(list((output / "raw").glob(".coverage.*")))

    def test_python_subprocesses_staged_files_and_unimported_modules(self) -> None:
        """Collect child interpreters and map copied source files to unique repository paths."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/libraries/isaacsim/common/demo/python"
            unused = root / "source/libraries/isaacsim/common/unused/python"
            stage = root / "build/python/demo"
            tools = root / "tools"
            output = root / "output"
            for path in (source, unused, stage, tools, output / "raw"):
                path.mkdir(parents=True)
            (source / "__init__.py").write_text("def choose(value):\n    if value:\n        return 1\n    return 0\n")
            (source / "child.py").write_text("value = 42\n")
            (source / "early_exit.py").write_text("value = 7\n")
            (source / "worker.py").write_text("def work():\n    return 17\n")
            (source / "threaded.py").write_text("def work():\n    return 23\n")
            (unused / "never.py").write_text("def never_called():\n    return 3\n")
            (unused / "kernels.py").write_text("@wp.kernel\ndef gpu_only():\n    value = 42\n")
            for path in source.glob("*.py"):
                shutil.copy2(path, stage / path.name)
            paths = [(source, stage), (unused, root / "build/python/unused")]
            # Merge request pipelines collect line-only data; the wheel import test covers branch mode.
            with (
                mock.patch.object(coverage_tool, "ROOT", root),
                mock.patch.dict(os.environ, {"ISAACSIM_PYTHON_BRANCH_COVERAGE": "false"}),
            ):
                capture = coverage_tool.write_python_config(tools, output, paths, capture=True)
                report = coverage_tool.write_python_config(tools, output, paths, capture=False)
                env = os.environ.copy()
                env.update(
                    PYTHONPATH=os.pathsep.join([str(stage.parent), str(STARTUP)]), COVERAGE_PROCESS_START=str(capture)
                )
                script = root / "run.py"
                script.write_text(
                    "import demo, demo.threaded, demo.worker, subprocess, sys, multiprocessing, threading\n"
                    "assert demo.choose(True) == 1\n"
                    "thread = threading.Thread(target=demo.threaded.work)\n"
                    "thread.start()\n"
                    "thread.join()\n"
                    "subprocess.run([sys.executable, '-c', 'import demo.child; assert demo.child.value == 42'], check=True)\n"
                    "subprocess.run([sys.executable, '-c', 'import demo.early_exit; import os; os._exit(0)'], check=True)\n"
                    "if __name__ == '__main__':\n"
                    "    worker = multiprocessing.get_context('spawn').Process(target=demo.worker.work)\n"
                    "    worker.start()\n"
                    "    worker.join()\n"
                    "    assert worker.exitcode == 0\n"
                )
                subprocess.run([sys.executable, script], env=env, check=True)
                report_env = os.environ.copy()
                report_env.pop("COVERAGE_PROCESS_START", None)
                report_env.pop("PYTHONPATH", None)
                for args in (
                    ("combine", "--keep"),
                    ("json", "-o", str(output / "coverage.json")),
                    ("xml", "-o", str(output / "coverage.xml")),
                    ("html", "-d", str(output / "html")),
                ):
                    subprocess.run(
                        [sys.executable, "-m", "coverage", args[0], f"--rcfile={report}", *args[1:]],
                        cwd=root,
                        env=report_env,
                        check=True,
                        capture_output=True,
                        text=True,
                    )
                    if args[0] == "combine":
                        coverage_tool.seed_python_sources(Path(sys.executable), report, report_env)
                coverage_tool.normalize_python_xml(output / "coverage.xml")
            result = json.loads((output / "coverage.json").read_text())
            files = result["files"]
            prefix = "source/libraries/isaacsim/common/"
            self.assertEqual(files[prefix + "demo/python/child.py"]["summary"]["covered_lines"], 1)
            self.assertEqual(files[prefix + "demo/python/early_exit.py"]["summary"]["covered_lines"], 1)
            self.assertEqual(files[prefix + "demo/python/worker.py"]["summary"]["covered_lines"], 2)
            self.assertEqual(files[prefix + "demo/python/threaded.py"]["missing_lines"], [])
            self.assertEqual(files[prefix + "unused/python/never.py"]["summary"]["covered_lines"], 0)
            self.assertEqual(files[prefix + "unused/python/kernels.py"]["summary"]["num_statements"], 0)
            self.assertEqual(files[prefix + "demo/python/__init__.py"]["missing_lines"], [4])
            self.assertFalse(result["meta"]["branch_coverage"])
            self.assertFalse(any(name.startswith("build/") for name in files))
            xml_files = {entry.attrib["filename"] for entry in ET.parse(output / "coverage.xml").findall(".//class")}
            self.assertEqual(xml_files, set(files))
            self.assertTrue((output / "html/index.html").is_file())

    @unittest.skipUnless(
        sys.platform == "linux" and shutil.which("g++") and shutil.which("gcov"),
        "Requires Linux, GCC and matching gcov",
    )
    def test_native_real_reports_merge_and_generate_html_xml(self) -> None:
        """Compile two profiles with opposite executed paths and process real gcov data."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/libraries/isaacsim/common/demo/src/demo.cpp"
            source.parent.mkdir(parents=True)
            source.write_text(
                "int choose(int value) {\n    if (value) {\n        return 1;\n    }\n    return 0;\n}\n"
                'extern "C" void _exit(int);\nextern "C" int atexit(void (*)());\n'
                "int main(int argc, char**) {\n    atexit([] { _exit(0); });\n    return choose(argc > 1) == 2;\n}\n"
            )
            reports = []
            env = os.environ.copy()
            helper = coverage_tool.build_native_exit_helper(Path(shutil.which("g++")), root, env)
            version = subprocess.check_output(["g++", "-dumpversion"], text=True).strip().split(".")[0]
            gcov = shutil.which(f"gcov-{version}") or shutil.which("gcov")
            with mock.patch.object(coverage_tool, "ROOT", root):
                for profile in ("standard", "cpp-tests"):
                    build = root / profile
                    build.mkdir()
                    subprocess.run(
                        ["g++", "--coverage", "-Wl,--dynamic-list-data", "-O0", "-g", source, "-o", build / "demo"],
                        cwd=build,
                        check=True,
                    )
                    subprocess.run(
                        [str(build / "demo"), *(["yes"] if profile == "standard" else [])],
                        cwd=build,
                        env=env | {"LD_PRELOAD": str(helper)},
                        check=True,
                    )
                    (build / "artifact-state.json").write_text(json.dumps({"repository_root": str(root)}))
                    trace = build / "native.json"
                    coverage_tool.collect_relocated_native(build, trace, Path(gcov), env)
                    reports.append(
                        coverage_tool.write_native_report(
                            Path(sys.executable), [trace], root / "reports" / profile, env
                        )
                    )
                merged = coverage_tool.merge_native_lines(reports)
                trace = root / "merged.json"
                trace.write_text(json.dumps(merged))
                coverage_tool.run(
                    [
                        sys.executable,
                        "-m",
                        "gcovr",
                        "--root",
                        root,
                        "--add-tracefile",
                        trace,
                        "--xml",
                        root / "coverage.xml",
                        "--html-details",
                        root / "index.html",
                    ],
                    env=env,
                )
            lines = merged["files"][0]["lines"]
            self.assertTrue(all(line["count"] > 0 for line in lines if line["line_number"] in (3, 5)))
            self.assertTrue((root / "index.html").is_file())
            self.assertEqual(
                ET.parse(root / "coverage.xml").find(".//class").attrib["filename"],
                "source/libraries/isaacsim/common/demo/src/demo.cpp",
            )

    @unittest.skipUnless(shutil.which("g++") and shutil.which("gcov"), "Requires GCC and gcov")
    def test_native_artifacts_relocate_and_merge_test_suites(self) -> None:
        """Exercise GCC JSON v1 and v2 when both compilers are available locally."""
        for compiler in dict.fromkeys(filter(None, (shutil.which("g++"), shutil.which("g++-13")))):
            with self.subTest(compiler=compiler):
                self._assert_relocated_native_collection(compiler)

    def _assert_relocated_native_collection(self, compiler: str) -> None:
        """A moved build collects opposite branches without needing its original checkout."""
        with tempfile.TemporaryDirectory() as directory:
            producer = Path(directory) / "producer"
            consumer = Path(directory) / "consumer"
            source = producer / "source/libraries/isaacsim/common/demo/src/demo.cpp"
            source.parent.mkdir(parents=True)
            source.write_text("int main(int argc, char**) {\n  if (argc > 1) {\n    return 0;\n  }\n  return 0;\n}\n")
            build = producer / "build"
            build.mkdir()
            subprocess.run([compiler, "--coverage", "-O0", source, "-o", build / "demo"], cwd=build, check=True)
            (build / "artifact-state.json").write_text(json.dumps({"repository_root": str(producer)}))
            shutil.copytree(producer, consumer)
            shutil.rmtree(producer)
            build = consumer / "build"
            env = os.environ | {"GCOV_PREFIX": str(consumer), "GCOV_PREFIX_STRIP": str(len(producer.parts) - 1)}
            traces = []
            version = subprocess.check_output([compiler, "-dumpversion"], text=True).strip().split(".")[0]
            gcov = Path(shutil.which(f"gcov-{version}") or shutil.which("gcov"))
            with mock.patch.object(coverage_tool, "ROOT", consumer):
                for suite, args in (("unit", []), ("examples", ["yes"])):
                    for data in build.rglob("*.gcda"):
                        data.unlink()
                    subprocess.run([str(build / "demo"), *args], env=env, check=True)
                    trace = consumer / f"{suite}.json"
                    coverage_tool.collect_relocated_native(build, trace, gcov, env)
                    traces.append(trace)
                report = coverage_tool.write_native_report(Path(sys.executable), traces, consumer / "report", env)
            entry = report["files"][0]
            self.assertEqual(entry["file"], "source/libraries/isaacsim/common/demo/src/demo.cpp")
            self.assertTrue(all(line["count"] > 0 for line in entry["lines"]))
            branches = [branch for line in entry["lines"] for branch in line["branches"]]
            self.assertEqual(len(branches), 2)
            self.assertTrue(all(branch["count"] > 0 for branch in branches))
            self.assertTrue((consumer / "report/index.html").is_file())

    def test_wheel_coverage_tools_do_not_supply_product_dependencies(self) -> None:
        """Reject a dependency present only beside the coverage collector."""
        import runpy

        import coverage

        validator = runpy.run_path(str(coverage_tool.ROOT / "source/libraries/packaging/validate_wheelhouse.py"))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            installed = root / "installed"
            tools = root / "tools"
            installed.mkdir()
            tools.mkdir()
            (tools / "coverage").symlink_to(Path(coverage.__file__).parent, target_is_directory=True)
            (tools / "unpackaged_dependency.py").write_text("value = 42\n")
            (installed / "demo.py").write_text("import unpackaged_dependency\n")
            result = subprocess.run(
                [sys.executable, "-I", "-c", validator["_IMPORT_MODULE_CODE"], str(installed), "demo"],
                env=os.environ | {"ISAACSIM_PYTHON_COVERAGE_DIR": str(tools), "COVERAGE_PROCESS_START": ""},
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("No module named 'unpackaged_dependency'", result.stderr)

    def test_wheel_import_coverage_maps_installed_files_to_sources(self) -> None:
        """The real wheel import probe records installed code and maps it after deletion."""
        import runpy

        import coverage

        validator = runpy.run_path(str(coverage_tool.ROOT / "source/libraries/packaging/validate_wheelhouse.py"))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/libraries/isaacsim/common/demo/python"
            installed = root / "temporary-install/isaacsim/common/demo"
            stage = root / "build/python/isaacsim/common/demo"
            tools = root / "tools"
            output = root / "output"
            for path in (source, installed, tools, output / "raw"):
                path.mkdir(parents=True)
            source.joinpath("__init__.py").write_text("value = 42\n")
            shutil.copy2(source / "__init__.py", installed / "__init__.py")
            (tools / "coverage").symlink_to(Path(coverage.__file__).parent, target_is_directory=True)
            # Protected-branch pipelines measure branches; the subprocess test covers the line-only mode.
            with (
                mock.patch.object(coverage_tool, "ROOT", root),
                mock.patch.dict(os.environ, {"ISAACSIM_PYTHON_BRANCH_COVERAGE": "true"}),
            ):
                capture = coverage_tool.write_python_config(tools, output, [(source, stage)], capture=True)
                report = coverage_tool.write_python_config(tools, output, [(source, stage)], capture=False)
            env = os.environ | {"COVERAGE_PROCESS_START": str(capture), "ISAACSIM_PYTHON_COVERAGE_DIR": str(tools)}
            subprocess.run(
                [
                    sys.executable,
                    "-s",
                    "-c",
                    validator["_IMPORT_MODULE_CODE"],
                    str(root / "temporary-install"),
                    "isaacsim.common.demo",
                ],
                cwd=installed,
                env=env,
                check=True,
            )
            shutil.rmtree(root / "temporary-install")
            for args in (("combine", "--keep"), ("json", "-o", str(output / "coverage.json"))):
                subprocess.run(
                    [sys.executable, "-m", "coverage", args[0], f"--rcfile={report}", *args[1:]],
                    cwd=root,
                    check=True,
                    capture_output=True,
                    text=True,
                )
            result = json.loads((output / "coverage.json").read_text())
            self.assertTrue(result["meta"]["branch_coverage"])
            files = result["files"]
            self.assertEqual(list(files), ["source/libraries/isaacsim/common/demo/python/__init__.py"])
            self.assertEqual(next(iter(files.values()))["summary"]["covered_lines"], 1)

    def test_example_environment_keeps_subprocess_coverage(self) -> None:
        """The installed example environment includes only the explicit coverage hook/tools."""
        import argparse
        import runpy

        import coverage

        runner = runpy.run_path(str(coverage_tool.ROOT / "source/libraries/testing/examples/run_examples_test.py"))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source/libraries/isaacsim/common/demo/python"
            installed = root / "installed/isaacsim/common/demo"
            tools = root / "tools"
            output = root / "output"
            for path in (source, installed, tools, output / "raw"):
                path.mkdir(parents=True)
            (source / "__init__.py").write_text("value = 42\n")
            shutil.copy2(source / "__init__.py", installed / "__init__.py")
            (tools / "coverage").symlink_to(Path(coverage.__file__).parent, target_is_directory=True)
            with mock.patch.object(coverage_tool, "ROOT", root):
                config = coverage_tool.write_python_config(tools, output, [(source, installed)], capture=True)
            args = argparse.Namespace(
                python=Path(sys.executable), python_install_dir=".", python_runtime_deps_dir=root / "dependencies"
            )
            with mock.patch.dict(
                os.environ, {"ISAACSIM_PYTHON_COVERAGE_DIR": str(tools), "COVERAGE_PROCESS_START": str(config)}
            ):
                env = runner["_runtime_environment"](args, root / "sdk", root / "installed")
            subprocess.run(
                [
                    sys.executable,
                    "-c",
                    "import isaacsim.common.demo; import subprocess, sys; "
                    "subprocess.run([sys.executable, '-c', 'import isaacsim.common.demo'], check=True)",
                ],
                env=env,
                check=True,
            )
            self.assertEqual(len(list((output / "raw").glob(".coverage.*"))), 2)

    def test_report_merges_all_jobs_and_preserves_test_failure(self) -> None:
        """Regenerate CI artifacts locally using HEAD, rejecting another commit before replacing output."""
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(os.environ):
            os.environ.pop("CI_COMMIT_SHA", None)
            root = Path(directory)
            subprocess.run(["git", "init", "--quiet", str(root)], check=True)
            subprocess.run(
                [
                    "git",
                    "-c",
                    "user.name=Coverage Test",
                    "-c",
                    "user.email=coverage@example.invalid",
                    "-c",
                    "commit.gpgsign=false",
                    "-c",
                    "core.hooksPath=/dev/null",
                    "commit",
                    "--quiet",
                    "--allow-empty",
                    "-m",
                    "Coverage fixture",
                ],
                cwd=root,
                check=True,
            )
            commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
            source = root / "source/libraries/isaacsim/common/demo/python"
            native = root / "source/libraries/isaacsim/common/demo/src/main.cpp"
            stage = root / "build/python/isaacsim/common/demo"
            tools = root / "tools"
            inputs = root / "inputs"
            source.mkdir(parents=True)
            native.parent.mkdir(parents=True)
            native.write_text("int main() {\n    return 0;\n}\n")
            (source / "__init__.py").write_text("value = 42\n")
            (source / "unused.py").write_text("unused = 1\n")
            tools.mkdir()
            base = commit
            subprocess.run(["git", "add", "source"], cwd=root, check=True)
            subprocess.run(
                [
                    "git",
                    "-c",
                    "user.name=Coverage Test",
                    "-c",
                    "user.email=coverage@example.invalid",
                    "-c",
                    "commit.gpgsign=false",
                    "-c",
                    "core.hooksPath=/dev/null",
                    "commit",
                    "--quiet",
                    "-m",
                    "Library sources",
                ],
                cwd=root,
                check=True,
            )
            commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
            env = os.environ | {
                "CI_MERGE_REQUEST_IID": "42",
                "CI_MERGE_REQUEST_DIFF_BASE_SHA": base,
                "CI_MERGE_REQUEST_EVENT_TYPE": "detached",
                "CI_COMMIT_SHA": commit,
            }
            with mock.patch.multiple(coverage_tool, ROOT=root, OUTPUT=root / "output", INPUTS=inputs, TOOLS=tools):
                for suite in coverage_tool.SUITES:
                    output = inputs / suite
                    (output / "raw").mkdir(parents=True)
                    config = coverage_tool.write_python_config(tools, output, [(source, stage)], capture=True)
                    if suite != "cpp-tests":
                        subprocess.run(
                            [sys.executable, "-m", "coverage", "run", f"--rcfile={config}", source / "__init__.py"],
                            check=True,
                            env=env,
                        )
                    metadata = {
                        "commit": commit,
                        "statuses": {suite: 1 if suite == "examples-asset" else 0},
                        "profile": "cpp-tests" if suite == "cpp-tests" else "standard",
                        "paths": [[str(source.relative_to(root)), str(stage.relative_to(root))]],
                    }
                    (output / "metadata.json").write_text(json.dumps(metadata))
                    trace = {
                        "gcovr/format_version": "0.14",
                        "files": [
                            {
                                "file": str(native.relative_to(root)),
                                "functions": [],
                                "lines": [{"line_number": 2, "count": 1, "branches": []}],
                            }
                        ],
                    }
                    (output / "native.json").write_text(json.dumps(trace))
                with mock.patch.object(
                    coverage_tool, "install_tools", return_value=(Path(sys.executable), Path("gcov"), env)
                ):
                    log = io.StringIO()
                    with contextlib.redirect_stdout(log):
                        self.assertEqual(coverage_tool.aggregate(), 1)
                self.assertIn("PYTHON LINE COVERAGE: 50.00% (1/2)", log.getvalue())
                self.assertIn("NATIVE LINE COVERAGE: 100.00% (1/1)", log.getvalue())
                self.assertIn("COMBINED LINE COVERAGE: 66.67% (2/3)", log.getvalue())
                dashboard = (root / "output/index.html").read_text()
                metadata_path = inputs / "wheels/metadata.json"
                metadata = json.loads(metadata_path.read_text())
                metadata["commit"] = "0" * 40
                metadata_path.write_text(json.dumps(metadata))
                with mock.patch.object(coverage_tool, "install_tools") as install:
                    with self.assertRaisesRegex(RuntimeError, "Coverage artifact from another commit: wheels"):
                        coverage_tool.aggregate()
                    install.assert_not_called()
                self.assertEqual((root / "output/index.html").read_text(), dashboard)
            summary = json.loads((root / "output/summary.json").read_text())
            self.assertEqual(summary["totals"]["python"]["percent"], 50)
            self.assertEqual(summary["totals"]["native"]["percent"], 100)
            self.assertEqual(set(summary["test_exit_codes"]), set(coverage_tool.SUITES))
            self.assertFalse(summary["tests_passed"])
            self.assertEqual(summary["commit"], commit)
            self.assertIn("Tests failed", (root / "output/index.html").read_text())
            patch_report = json.loads((root / "output/mr-coverage.json").read_text())
            self.assertEqual(patch_report["status"], "partial")
            self.assertEqual((patch_report["covered"], patch_report["total"]), (2, 3))
            self.assertEqual(patch_report["base_commit"], base)
            self.assertNotIn("mr_coverage_percent", (root / "output/mr-coverage.txt").read_text())

    @unittest.skipUnless(sys.platform == "linux" and shutil.which("g++"), "Requires Linux and GCC")
    def test_native_python_loaded_library_flushes_before_vendor_exit(self) -> None:
        """A local dlopen library must retain gcov data when its shutdown calls _exit."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "plugin.cpp"
            source.write_text(
                '#include <cstdlib>\n#include <unistd.h>\nextern "C" int run() {\n'
                "    std::atexit([] { _exit(0); });\n    return 42;\n}\n"
            )
            compiler = Path(shutil.which("g++"))
            env = os.environ.copy()
            helper = coverage_tool.build_native_exit_helper(compiler, root, env)
            subprocess.run(
                [compiler, "--coverage", "-shared", "-fPIC", source, "-o", root / "plugin.so"],
                cwd=root,
                check=True,
            )
            subprocess.run(
                [sys.executable, "-c", "import ctypes; assert ctypes.CDLL('./plugin.so').run() == 42"],
                cwd=root,
                env=env | {"LD_PRELOAD": str(helper)},
                check=True,
            )
            self.assertTrue(list(root.glob("*.gcda")), "Vendor shutdown discarded the native coverage data")


if __name__ == "__main__":
    unittest.main()
