# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test selection of maintained source files for repository code checks."""

from __future__ import annotations

import argparse
import io
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

CHECKS_DIR = Path(__file__).resolve().parents[1]
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import run_cpp_linting  # noqa: E402
import run_linting  # noqa: E402
import run_python_linting  # noqa: E402
import source_scope  # noqa: E402
from repo_helpers import REPO_ROOT  # noqa: E402

LIBRARY_CLIENT = REPO_ROOT / "source/libraries/isaacsim/application/client"
APPLICATION_CLIENT = REPO_ROOT / "source/applications/apps/sim_viewer/client"


class SourceScopeTests(unittest.TestCase):
    """Cover Python, C/C++, and JavaScript/TypeScript scope decisions."""

    def test_client_sources_of_every_web_suffix_are_in_scope(self) -> None:
        """Select TypeScript and JavaScript sources in library and application client roots."""
        for root in (
            LIBRARY_CLIENT / "renderer",
            APPLICATION_CLIENT,
            LIBRARY_CLIENT / "tests",
            REPO_ROOT / "tools/checks",
        ):
            for suffix in sorted(source_scope.WEB_SUFFIXES):
                with self.subTest(root=root, suffix=suffix):
                    self.assertTrue(source_scope.is_source(root / f"module{suffix}"))

    def test_existing_client_files_are_in_scope(self) -> None:
        """Select real client, test, and build-script files that the repository tracks."""
        for path in (
            LIBRARY_CLIENT / "renderer/api-contracts.ts",
            LIBRARY_CLIENT / "tests/browser/custom-panel.test.mjs",
            APPLICATION_CLIENT / "main-manifest.cts",
            REPO_ROOT / "tools/build-clients.mjs",
        ):
            with self.subTest(path=path):
                self.assertTrue(path.is_file())
                self.assertTrue(source_scope.is_source(path))

    def test_generated_and_installed_javascript_is_out_of_scope(self) -> None:
        """Skip client build outputs and npm dependencies inside maintained roots."""
        for directory in ("dist", ".client-build", "node_modules/electron/lib"):
            for root in (LIBRARY_CLIENT, APPLICATION_CLIENT):
                for name in ("main.js", "gyp.py", "binding.cpp"):
                    with self.subTest(root=root, directory=directory, name=name):
                        self.assertFalse(source_scope.is_source(root / directory / name))

    def test_application_and_benchmark_python_is_in_scope(self) -> None:
        """Include application host sources alongside their clients, and benchmark sources."""
        self.assertIn(REPO_ROOT / "source/applications", source_scope.default_targets())
        self.assertIn(REPO_ROOT / "source/benchmarks", source_scope.default_targets())
        self.assertTrue(source_scope.is_source(REPO_ROOT / "source/applications/apps/sim_viewer/host/host.py"))

    def test_tooling_scripts_are_individual_targets(self) -> None:
        """Select top-level tooling scripts by suffix and keep dependency bootstrap tools out."""
        targets = source_scope.default_targets()
        self.assertIn(REPO_ROOT / "tools/build-clients.mjs", targets)
        self.assertIn(REPO_ROOT / "tools/pixi_run.py", targets)
        self.assertNotIn(REPO_ROOT / "tools/packman", targets)
        self.assertNotIn(REPO_ROOT / "tools/pixi-bootstrap.json", targets)

    def test_unknown_suffixes_and_external_paths_are_out_of_scope(self) -> None:
        """Reject non-code files and anything outside the repository."""
        self.assertFalse(source_scope.is_source(LIBRARY_CLIENT / "package.json"))
        self.assertFalse(source_scope.is_source(LIBRARY_CLIENT / "renderer/styles.css"))
        self.assertFalse(source_scope.is_source(REPO_ROOT.parent / "elsewhere/module.ts"))

    def test_language_suffix_sets_do_not_overlap(self) -> None:
        """Keep web files away from Python and C/C++ tools that filter by suffix."""
        self.assertFalse(source_scope.WEB_SUFFIXES & source_scope.PYTHON_SUFFIXES)
        self.assertFalse(source_scope.WEB_SUFFIXES & source_scope.CPP_SUFFIXES)
        self.assertFalse(source_scope.WEB_SUFFIXES & run_cpp_linting.CPP_SUFFIXES)

    def test_changed_web_files_are_not_forwarded_to_python_or_cpp_linters(self) -> None:
        """Lint only the Python and C/C++ files from a change set that also edits client code."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            changed = [root / name for name in ("client.ts", "loader.mjs", "tool.py", "Plugin.cpp")]
            for path in changed:
                path.touch()
            with (
                mock.patch.object(run_linting, "get_uncommitted_files", return_value=changed),
                mock.patch.object(run_linting.run_python_linting, "run", return_value=0) as python_run,
                mock.patch.object(run_linting.run_cpp_linting, "run", return_value=0) as cpp_run,
            ):
                self.assertEqual(run_linting.main(["--ruff", "--cpp", "--diff-only", "--path", str(root)]), 0)
        self.assertEqual(python_run.call_args.args[0].path, [root / "tool.py"])
        self.assertEqual(cpp_run.call_args.args[0], [root / "Plugin.cpp"])

    def test_excluded_tree_files_reach_no_linter_even_when_named(self) -> None:
        """Changed or named files in an excluded tree reach neither linter; files beside it still do."""
        module = REPO_ROOT / "source/libraries/isaacsim/rendering/lite/vk"
        upstream_python = module / "source/tools/embed_spirv.py"
        upstream_cpp = module / "source/src/provider/api.cpp"
        maintained = module / "tests/python/test_lite_vk.py"
        changed = [upstream_python, upstream_cpp, maintained]
        with (
            mock.patch.object(run_linting, "get_uncommitted_files", return_value=changed),
            mock.patch.object(run_linting.run_python_linting, "run", return_value=0) as python_run,
            mock.patch.object(run_linting.run_cpp_linting, "run", return_value=0) as cpp_run,
        ):
            self.assertEqual(run_linting.main(["--ruff", "--cpp", "--diff-only", "--path", str(module)]), 0)
            self.assertEqual(python_run.call_args.args[0].path, [maintained.resolve()])
            cpp_run.assert_not_called()
            python_run.reset_mock()
            # Named files and directories in the upstream tree or in an excluded directory are skipped, and reported.
            # Exclusion applies to repository paths, so the vendored file lives in a temporary directory of the module.
            vendored = Path(self.enterContext(tempfile.TemporaryDirectory(dir=module))) / "_vendor" / "lib.cpp"
            vendored.parent.mkdir()
            vendored.touch()
            named = [upstream_python, upstream_cpp, module / "source", vendored]
            with mock.patch("sys.stderr", new_callable=io.StringIO) as stderr:
                self.assertEqual(run_linting.main(["--ruff", "--cpp", "--path", *map(str, named)]), 0)
            python_run.assert_not_called()
            cpp_run.assert_not_called()
            for path in named:
                self.assertIn(f"Skipping {path.resolve()}", stderr.getvalue())
        # The Python runner applies the same rule to its own path and change selections.
        parser = argparse.ArgumentParser()
        run_python_linting.add_arguments(parser)

        def skipped(target: Path, **_: object) -> run_python_linting.TargetResult:
            return run_python_linting.TargetResult(name=target.name, path=str(target), skipped=True)

        with (
            mock.patch.object(run_python_linting, "get_uncommitted_files", return_value=changed),
            mock.patch.object(run_python_linting, "run_tools_on_directory", side_effect=skipped) as lint_target,
        ):
            run_python_linting.run(parser.parse_args(["--ruff", "--path", str(upstream_python)]))
            lint_target.assert_not_called()
            run_python_linting.run(parser.parse_args(["--ruff", "--diff-only", "--path", str(module)]))
            self.assertEqual([call.kwargs["target"] for call in lint_target.call_args_list], [maintained.resolve()])

    def test_changed_client_files_in_default_scope_reach_no_linter(self) -> None:
        """Without explicit paths, scope selection keeps in-scope client files away from Python and C/C++ tools."""
        python = next((REPO_ROOT / "source/libraries").rglob("*.py"))
        changed = [LIBRARY_CLIENT / "renderer/api-contracts.ts", APPLICATION_CLIENT / "main-manifest.cts", python]
        with (
            mock.patch.object(run_linting, "get_uncommitted_files", return_value=changed),
            mock.patch.object(run_linting.run_python_linting, "run", return_value=0) as python_run,
            mock.patch.object(run_linting.run_cpp_linting, "run", return_value=0) as cpp_run,
        ):
            self.assertEqual(run_linting.main(["--ruff", "--cpp", "--diff-only"]), 0)
        self.assertEqual(python_run.call_args.args[0].path, [python.resolve()])
        cpp_run.assert_not_called()

    def test_cpp_inside_excluded_directories_does_not_select_a_root_for_clang_tidy(self) -> None:
        """Do not send a root to clang-tidy when its only C/C++ files are installed or generated."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            installed = root / "client/node_modules/addon/src/binding.cc"
            installed.parent.mkdir(parents=True)
            installed.touch()
            with mock.patch.object(run_linting.run_cpp_linting, "run", return_value=0) as cpp_run:
                self.assertEqual(run_linting.main(["--cpp-only", "--path", str(root / "client")]), 0)
            cpp_run.assert_not_called()
            native = root / "client/native/Plugin.cpp"
            native.parent.mkdir(parents=True)
            native.touch()
            with mock.patch.object(run_linting.run_cpp_linting, "run", return_value=0) as cpp_run:
                self.assertEqual(run_linting.main(["--cpp-only", "--path", str(root / "client")]), 0)
            self.assertEqual(cpp_run.call_args.args[0], [root / "client"])


if __name__ == "__main__":
    unittest.main()
