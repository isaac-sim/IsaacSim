# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify formatter selection and read-only check behavior without Repo."""

import re
import subprocess
import sys
import tempfile
import tomllib
import unittest
from pathlib import Path
from unittest import mock

CHECKS_DIR = Path(__file__).resolve().parents[1]
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import format_code  # noqa: E402
import pre_merge_validate  # noqa: E402
import source_scope  # noqa: E402


class FormatCodeTests(unittest.TestCase):
    def test_default_selection_and_explicit_override(self) -> None:
        """Keep the lint source scope and allow explicit new or excluded files."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            names = [
                "source/libraries/module/a.py",
                "source/examples/demo/a.cpp",
                "source/applications/app/host.py",
                "source/benchmarks/bench/run.py",
                "source/cli/sdk.py",
                "tools/helper.py",
                "tools/scripts/check.py",
                "tools/packman/vendor.py",
                "source/libraries/module/_vendor/lib.py",
                "source/applications/app/client/node_modules/addon/binding.cc",
                "other/old/a.py",
                "other.py",
            ]
            for name in names + ["tools/new.py"]:
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.touch()
            subprocess.run(["git", "init", "-q", str(root)], check=True)
            subprocess.run(["git", "add", "-f", *names], cwd=root, check=True)
            self.assertEqual(format_code.select_files([], root=root), sorted(root / name for name in names[:7]))
            self.assertEqual(format_code.select_files(["tools/new.py"], root=root), [root / "tools/new.py"])
            self.assertEqual(
                format_code.select_files(["tools/packman/vendor.py"], root=root), [root / "tools/packman/vendor.py"]
            )
            with self.assertRaisesRegex(ValueError, "do not exist"):
                format_code.select_files(["missing.py"], root=root)

    def test_vulkan_renderer_source_is_neither_formatted_nor_linted(self) -> None:
        """Excluded trees are neither formatted nor linted in default, modified, and pre-merge runs."""
        paths = [
            format_code.REPO_ROOT / "source/libraries/isaacsim/rendering/lite/vk/source" / name
            for name in ("src/interop/cuda/output.cpp", "tools/embed_spirv.py")
        ]
        names = [path.relative_to(format_code.REPO_ROOT).as_posix() for path in paths]
        with mock.patch.object(format_code.subprocess, "check_output", return_value="\0".join(names).encode()):
            self.assertEqual(format_code.select_files([]), [])
            self.assertEqual(format_code.select_files([], modified=True), [])
        self.assertEqual(format_code.select_files([str(paths[0])]), [paths[0]])
        for path in paths:
            self.assertFalse(source_scope.is_source(path))
            self.assertTrue(re.search(format_code.BLACK_EXCLUDE, path.as_posix()))
        with (
            mock.patch.object(pre_merge_validate, "get_uncommitted_files", return_value=paths),
            mock.patch.object(pre_merge_validate, "check_format_paths", return_value=0) as formatting,
            mock.patch.object(pre_merge_validate, "check_lint_paths", return_value=0) as linting,
            mock.patch.object(pre_merge_validate, "validate_library_changes", return_value=0),
        ):
            self.assertEqual(pre_merge_validate._run(pre_merge_validate.build_parser().parse_args(["--modified"])), 0)
        formatting.assert_not_called()
        linting.assert_not_called()

    def test_excluded_trees_match_their_own_paths_only(self) -> None:
        """Skip paths inside an excluded tree, but not siblings or same-named directories elsewhere."""
        tree = "source/libraries/isaacsim/rendering/lite/vk/source"
        self.assertTrue(source_scope.is_excluded(Path(tree)))
        self.assertTrue(source_scope.is_excluded(Path(tree) / "src/provider/api.cpp"))
        for path in (
            "source/libraries/isaacsim/rendering/lite/vk/src/VkConfig.cpp",
            "source/libraries/isaacsim/rendering/lite/vk/sources/a.cpp",
            "source/libraries/isaacsim/rendering/lite/gl/source/a.cpp",
            "source/libraries/isaacsim/rendering/lite/gl/src/adapter/SceneMirror.cpp",
        ):
            with self.subTest(path=path):
                self.assertFalse(source_scope.is_excluded(Path(path)))

    def test_modified_selection_skips_excluded_directories(self) -> None:
        """Modified runs format changed files outside the source roots, but never excluded directories."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            selected = ["other/changed.py", "source/libraries/isaacsim/rendering/lite/vk/python/a.py"]
            skipped = [
                "source/libraries/isaacsim/rendering/lite/vk/source/a.cpp",
                "source/libraries/module/_vendor/lib.py",
                "tools/packman/vendor.py",
            ]
            for name in selected + skipped:
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).touch()
            changed = "\0".join(selected + skipped).encode()
            with mock.patch.object(format_code.subprocess, "check_output", return_value=changed):
                self.assertEqual(
                    format_code.select_files([], modified=True, root=root), sorted(root / name for name in selected)
                )

    def test_modified_selection_includes_staged_and_unstaged_but_not_deleted(self) -> None:
        """Git selection must cover both parts of a developer's pending changes."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            subprocess.run(["git", "init", "-q", str(root)], check=True)
            for name in ("changed.py", "deleted.py"):
                (root / name).write_text("# original\n")
            subprocess.run(["git", "add", "."], cwd=root, check=True)
            subprocess.run(
                [
                    "git",
                    "-c",
                    "user.name=Test",
                    "-c",
                    "user.email=test@example.invalid",
                    "-c",
                    "commit.gpgsign=false",
                    "commit",
                    "-qm",
                    "baseline",
                ],
                cwd=root,
                check=True,
            )
            (root / "changed.py").write_text("# modified\n")
            (root / "deleted.py").unlink()
            (root / "added.py").touch()
            subprocess.run(["git", "add", "added.py"], cwd=root, check=True)
            self.assertEqual(
                format_code.select_files([], modified=True, root=root), [root / "added.py", root / "changed.py"]
            )

    def test_verify_does_not_request_writes_and_propagates_failure(self) -> None:
        """Check mode must use read-only flags for every formatter."""
        paths = [Path("a.py"), Path("a.cpp")]
        with (
            mock.patch.object(format_code, "select_files", return_value=paths),
            mock.patch.object(format_code.subprocess, "run", return_value=mock.Mock(returncode=1)) as run,
        ):
            self.assertEqual(format_code.main(["--verify", "--modified"]), 1)
        commands = [call.args[0] for call in run.call_args_list]
        self.assertIn("--check", commands[0])
        self.assertEqual(commands[0][commands[0].index("--config") + 1], str(format_code.PYPROJECT))
        self.assertIn("--check-only", commands[1])
        self.assertEqual(commands[1][commands[1].index("--settings-path") + 1], str(format_code.PYPROJECT))
        self.assertEqual(commands[2], ["clang-format", "--dry-run", "--Werror", "a.cpp"])

    def test_full_python_run_uses_one_recursive_invocation_per_formatter(self) -> None:
        """Check that full runs pass directories in one invocation per formatter."""
        paths = [Path(f"tools/file_{index}.py") for index in range(45)]
        with (
            mock.patch.object(format_code, "select_files", return_value=paths),
            mock.patch.object(format_code.subprocess, "run", return_value=mock.Mock(returncode=0)) as run,
        ):
            self.assertEqual(format_code.main(["--python-only", "--verify"]), 0)
        black, isort = [call.args[0] for call in run.call_args_list]
        targets = format_code.python_targets()
        self.assertEqual(black[-len(targets) :], targets)
        self.assertEqual(black[black.index("--extend-exclude") + 1], format_code.BLACK_EXCLUDE)
        self.assertIn("--check", black)
        self.assertEqual(isort[-len(targets) :], targets)
        skipped = [isort[index + 1] for index, flag in enumerate(isort) if flag == "--extend-skip"]
        self.assertEqual(skipped, sorted(source_scope.EXCLUDED_PARTS))
        globs = [isort[index + 1] for index, flag in enumerate(isort) if flag == "--extend-skip-glob"]
        self.assertEqual(globs, ["*/lite/vk/source/*"])
        self.assertIn("--gitignore", isort)
        self.assertIn("--check-only", isort)

    def test_repository_config_sets_black_and_isort_style(self) -> None:
        """Keep the Black line length and the isort profile and line length that formatting has always used."""
        config = tomllib.loads(format_code.PYPROJECT.read_text(encoding="utf-8"))["tool"]
        self.assertEqual(format_code.PYPROJECT, format_code.REPO_ROOT / "pyproject.toml")
        self.assertEqual(config["black"], {"line-length": 120, "target-version": ["py312"]})
        self.assertEqual(config["isort"], {"profile": "black", "line_length": 120})

    def test_python_targets_follow_the_lint_scope(self) -> None:
        """Traverse the same roots as lint, keeping only directories and Python files."""
        targets = format_code.python_targets()
        for root in ("source/libraries", "source/applications", "source/cli", "tools/checks", "tools/packaging"):
            self.assertIn(root, targets)
        self.assertIn("tools/pixi_run.py", targets)
        self.assertNotIn("tools/packman", targets)
        self.assertNotIn("tools/build-clients.mjs", targets)
        self.assertNotIn("tools/pixi-bootstrap.json", targets)

    def test_black_exclude_matches_excluded_directories_only(self) -> None:
        """Exclude each excluded directory name without excluding look-alike names."""
        pattern = re.compile(format_code.BLACK_EXCLUDE)
        for part in source_scope.EXCLUDED_PARTS:
            with self.subTest(part=part):
                self.assertTrue(pattern.search(f"/source/libraries/module/{part}/lib.py"))
        self.assertTrue(pattern.search("/isaacsim/rendering/lite/vk/source/tools/embed_spirv.py"))
        for path in (
            "/source/libraries/module/my_build/a.py",
            "/tools/distribution/a.py",
            "/tools/xdist.py",
            "/isaacsim/rendering/lite/vk/python/source/a.py",
        ):
            with self.subTest(path=path):
                self.assertFalse(pattern.search(path))

    def test_explicit_python_files_keep_batched_selection(self) -> None:
        """Check that explicit files use batches and bypass directory exclusions."""
        paths = [Path(f"tools/scripts/file_{index}.py") for index in range(21)]
        with (
            mock.patch.object(format_code, "select_files", return_value=paths),
            mock.patch.object(format_code.subprocess, "run", return_value=mock.Mock(returncode=0)) as run,
        ):
            self.assertEqual(format_code.main([str(path) for path in paths]), 0)
        commands = [call.args[0] for call in run.call_args_list]
        self.assertEqual(len(commands), 4)
        self.assertEqual(commands[0][-20:], [str(path) for path in paths[:20]])
        self.assertEqual(commands[2][-1], str(paths[-1]))
        self.assertNotIn("--extend-exclude", commands[0])
        self.assertNotIn("--gitignore", commands[1])

    def test_list_does_not_launch_formatters(self) -> None:
        """Listing is informational, even for an explicitly selected file."""
        with (
            mock.patch.object(format_code, "select_files", return_value=[]),
            mock.patch.object(format_code.subprocess, "run") as run,
        ):
            self.assertEqual(format_code.main(["--list"]), 0)
        run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
