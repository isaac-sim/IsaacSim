# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the Ruff and pydoclint command lines built by the Python lint runner."""

import re
import shutil
import subprocess
import sys
import tempfile
import textwrap
import tomllib
import unittest
from collections.abc import Callable
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_python_linting as lint


class RuffCommandTests(unittest.TestCase):
    def setUp(self) -> None:
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def _run_ruff(self, tool: lint.ToolInfo) -> lint.ToolResult:
        return lint.run_ruff(self.root, None, tool, cwd=self.root)

    def test_ruff_reads_the_repository_config(self) -> None:
        tool = lint.ToolInfo("ruff", binary_path="ruff", available=True)
        completed = subprocess.CompletedProcess([], 0, stdout="", stderr="")
        with mock.patch.object(lint.subprocess, "run", return_value=completed) as run:
            self._run_ruff(tool)
        cmd = run.call_args.args[0]
        self.assertIn(f"--config={lint.PYPROJECT}", cmd)
        self.assertEqual(lint.PYPROJECT, lint.REPO_ROOT / "pyproject.toml")
        config = tomllib.loads(lint.PYPROJECT.read_text(encoding="utf-8"))["tool"]["ruff"]["lint"]
        self.assertIn("--select={}".format(",".join(sorted(set(config["select"])))), cmd)
        self.assertIn("--ignore={}".format(",".join(config["ignore"])), cmd)

    @unittest.skipUnless(shutil.which("ruff"), "ruff is not installed")
    def test_ruff_applies_configured_and_per_file_ignores(self) -> None:
        """Run ruff to confirm the command-line selection keeps the configured ignores and test relaxations."""
        (self.root / "module.py").write_text(
            '"""Module."""\n\n\ndef public() -> int:\n    """Return a value.\n\n    Returns:\n\n        One.\n    """\n'
            "    return 1\n\n\ndef undocumented() -> None:\n    pass\n"
        )
        (self.root / "tests").mkdir()
        (self.root / "tests" / "test_module.py").write_text("def test_value(value):\n    assert value\n")
        tool = lint.ToolInfo("ruff", binary_path=shutil.which("ruff"), available=True)
        messages = self._run_ruff(tool).messages
        codes = {message.split()[1] for message in messages}
        self.assertIn("D103", codes)
        self.assertNotIn("D412", codes)
        self.assertFalse(any("test_module.py" in message for message in messages))

    def test_pydoclint_receives_one_combined_exclude(self) -> None:
        tool = lint.ToolInfo("pydoclint", binary_path="pydoclint", available=True)
        completed = subprocess.CompletedProcess([], 0, stdout="", stderr="")
        with mock.patch.object(lint.subprocess, "run", return_value=completed) as run:
            lint.run_pydoclint(self.root, None, tool, cwd=self.root)
        cmd = run.call_args.args[0]
        self.assertEqual(cmd.count("--exclude"), 1)
        pattern = re.compile(cmd[cmd.index("--exclude") + 1])
        self.assertTrue(pattern.search("pkg/_vendor/module.py"))
        self.assertTrue(
            pattern.search("isaacsim_deprecated/core/experimental/prims/python/impl/_scalar_first_poses.py")
        )
        self.assertFalse(pattern.search("isaacsim_deprecated/core/experimental/prims/python/impl/xform_prim.py"))

    def _write_excluded_tree(self) -> tuple[list[str], list[str]]:
        """Create kept sources and copies inside every excluded directory, both directly and nested."""
        kept = ["pkg/module.py", "pkg/dist_utils/module.py", "distance.py", "xdist/module.py", "pkg/my_build/module.py"]
        skipped = [
            relative
            for part in sorted(lint.EXCLUDED_PARTS)
            for relative in (f"{part}/module.py", f"pkg/{part}/nested/module.py")
        ]
        for relative in (*kept, *skipped):
            path = self.root / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('"""Module."""\n\n\ndef helper():\n    pass\n')
        return kept, skipped

    def _command(self, name: str, runner: Callable[..., lint.ToolResult]) -> list[str]:
        completed = subprocess.CompletedProcess([], 0, stdout="", stderr="")
        with mock.patch.object(lint.subprocess, "run", return_value=completed) as run:
            runner(self.root, None, lint.ToolInfo(name, binary_path=name, available=True), cwd=self.root)
        cmd = run.call_args.args[0]
        return [cmd[index + 1] for index, arg in enumerate(cmd) if arg == "--exclude"]

    def test_directory_walks_skip_excluded_source_directories(self) -> None:
        """Python-side walks, pydoclint, ruff, and mypy skip excluded trees but keep look-alike names."""
        kept, skipped = self._write_excluded_tree()
        self.assertEqual(lint.count_python_files(self.root), len(kept))
        pydoclint = re.compile(self._command("pydoclint", lint.run_pydoclint)[0])
        ruff = set(self._command("ruff", lint.run_ruff))
        mypy = re.compile(lint._read_mypy_exclude(Path(lint.__file__).with_name(".mypy.ini")))
        for relative in skipped:
            with self.subTest(path=relative):
                self.assertTrue(pydoclint.search((self.root / relative).as_posix()))
                self.assertTrue(ruff & set(Path(relative).parts))
                # mypy matches paths relative to its working directory as well as absolute file paths.
                self.assertTrue(mypy.search(relative))
                self.assertTrue(mypy.search((self.root / relative).as_posix()))
        for relative in kept:
            with self.subTest(path=relative):
                self.assertFalse(pydoclint.search((self.root / relative).as_posix()))
                self.assertFalse(ruff & set(Path(relative).parts))
                self.assertFalse(mypy.search(relative))

    def test_walks_and_patterns_skip_excluded_trees_only(self) -> None:
        """Every tool skips an excluded tree, from its parent and from the repository root alike."""
        module = lint.REPO_ROOT / "source/libraries/isaacsim/rendering/lite/vk"
        tree = module / "source"
        self.assertTrue(list(tree.rglob("*.py")), "the excluded tree should hold upstream Python files")
        self.assertFalse([path for path in lint.list_python_files(module) if tree in path.parents])
        self.assertTrue(lint.list_python_files(module), "files beside the excluded tree stay in scope")
        inside = (tree / "tools/embed_spirv.py").as_posix()
        beside = (module / "python/impl/api.py").as_posix()
        pydoclint = re.compile(self._command("pydoclint", lint.run_pydoclint)[0])
        mypy = re.compile(lint._read_mypy_exclude(Path(lint.__file__).with_name(".mypy.ini")))
        for pattern in (pydoclint, mypy):
            with self.subTest(pattern=pattern.pattern):
                self.assertTrue(pattern.search(inside))
                self.assertFalse(pattern.search(beside))
        self.assertIn(str(lint.REPO_ROOT / lint.EXCLUDED_TREES[0]), self._command("ruff", lint.run_ruff))

    @unittest.skipUnless(shutil.which("ruff"), "ruff is not installed")
    def test_ruff_skips_the_excluded_tree_from_its_parent(self) -> None:
        """Run ruff from the module that contains the upstream tree, whose own files break the repository rules."""
        module = lint.REPO_ROOT / "source/libraries/isaacsim/rendering/lite/vk"
        tool = lint.ToolInfo("ruff", binary_path=shutil.which("ruff"), available=True)
        messages = lint.run_ruff(module, None, tool, cwd=module).messages
        self.assertFalse([message for message in messages if message.startswith("source/")], messages)

    @unittest.skipUnless(shutil.which("interrogate"), "interrogate is not installed")
    def test_interrogate_skips_excluded_directories(self) -> None:
        """Run the real interrogate, whose exclude matching differs from the other tools."""
        kept, _ = self._write_excluded_tree()
        excludes = self._command("interrogate", lint.run_interrogate)
        cmd = [shutil.which("interrogate"), "-vv", "--fail-under=0"]
        for exclude in excludes:
            cmd.extend(["--exclude", exclude])
        output = subprocess.run([*cmd, str(self.root)], capture_output=True, text=True, cwd=self.root).stdout
        reported = {Path(relative).as_posix() for relative in re.findall(r"\S+\.py", output)}
        self.assertEqual(reported, set(kept))

    @unittest.skipUnless(shutil.which("ruff"), "ruff is not installed")
    def test_test_files_skip_docstring_and_annotation_rules(self) -> None:
        body = "def helper(value):\n    return value\n"
        for relative in ("pkg/module.py", "pkg/tests/helpers.py", "pkg/test_module.py", "pkg/conftest.py"):
            path = self.root / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('"""Module."""\n\n' + body)
        tool = lint.ToolInfo("ruff", binary_path=shutil.which("ruff"), available=True)

        result = self._run_ruff(tool)

        root = self.root.resolve()
        flagged = {(root / message.split(":")[0]).resolve().relative_to(root) for message in result.messages}
        self.assertEqual(flagged, {Path("pkg/module.py")})
        codes = {message.split()[1] for message in result.messages}
        self.assertEqual(codes, {"D103", "ANN001", "ANN201"})


class RuleGroupTests(unittest.TestCase):
    def test_group_matches_its_own_codes_only(self) -> None:
        self.assertTrue(lint._rule_in_group("D", "D"))
        self.assertTrue(lint._rule_in_group("D417", "D"))
        self.assertFalse(lint._rule_in_group("DOC501", "D"))
        self.assertTrue(lint._rule_in_group("DOC501", "DOC"))
        self.assertTrue(lint._rule_in_group("C4", "C"))
        self.assertFalse(lint._rule_in_group("D", "DOC"))

    def test_ruff_select_d_and_doc_choose_disjoint_rules(self) -> None:
        root = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, root)
        tool = lint.ToolInfo("ruff", binary_path="ruff", available=True)
        completed = subprocess.CompletedProcess([], 0, stdout="", stderr="")
        selected = {}
        for group in ("D", "DOC"):
            with mock.patch.object(lint.subprocess, "run", return_value=completed) as run:
                lint.run_ruff(root, None, tool, cwd=root, ruff_select=[group])
            [select] = [arg for arg in run.call_args.args[0] if arg.startswith("--select=")]
            selected[group] = set(select.removeprefix("--select=").split(","))
        self.assertIn("D", selected["D"])
        self.assertNotIn("DOC501", selected["D"])
        self.assertEqual(selected["DOC"], {"DOC501"})


class RuffRaisesTests(unittest.TestCase):
    """Check the Ruff DOC501 configuration against the real Ruff."""

    def setUp(self) -> None:
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    @unittest.skipUnless(shutil.which("ruff"), "ruff is not installed")
    def test_undocumented_raises_fail_outside_tests_and_noqa_suppresses(self) -> None:
        body = textwrap.dedent('''
            """Module."""


            def undocumented(value: int) -> int:
                """Return the value.

                Args:
                    value: Input.

                Returns:
                    The value.
                """
                if value < 0:
                    raise ValueError("negative")
                return value


            def documented(value: int) -> int:
                """Return the value.

                Args:
                    value: Input.

                Returns:
                    The value.

                Raises:
                    ValueError: If the value is negative.
                """
                if value < 0:
                    raise ValueError("negative")
                return value


            def handled(value: int) -> int:
                """Return the value or zero.

                Args:
                    value: Input.

                Returns:
                    The value, or zero if it is negative.
                """  # noqa: DOC501
                try:
                    if value < 0:
                        raise ValueError("negative")
                except ValueError:
                    return 0
                return value
            ''')
        (self.root / "module.py").write_text(body)
        for relative in ("tests/helpers.py", "pkg/test_module.py", "pkg/conftest.py"):
            path = self.root / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(body)
        tool = lint.ToolInfo("ruff", binary_path=shutil.which("ruff"), available=True)

        messages = lint.run_ruff(self.root, None, tool, cwd=self.root).messages

        doc501 = [message for message in messages if "DOC501" in message]
        self.assertEqual(len(doc501), 1, messages)
        self.assertIn("module.py:6:", doc501[0])


if __name__ == "__main__":
    unittest.main()
