# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test compilation database selection and language dispatch."""

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pre_merge_validate as premerge
import run_cpp_linting as cpp
import run_linting as lint


class CppLintTests(unittest.TestCase):
    def setUp(self) -> None:
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.scratch = self.root / "scratch"
        self.source = self.root / "source file.cpp"
        self.source.write_text("int main() { return 0; }\n")
        self.database = self.root / "compile_commands.json"
        self.database.write_text(
            json.dumps(
                [
                    {
                        "directory": str(self.root),
                        "file": self.source.name,
                        "arguments": ["clang++", "-c", self.source.name],
                    }
                ]
            )
        )

    def test_relative_source_and_directory_selection(self) -> None:
        expected = [(self.source, self.database)]
        self.assertEqual(cpp.select_commands([self.source], [self.database], scratch=self.scratch), expected)
        self.assertEqual(cpp.select_commands([self.root], [self.database], scratch=self.scratch), expected)

    def test_header_selects_real_translation_units(self) -> None:
        header = self.root / "Shared.hpp"
        header.touch()
        self.assertEqual(
            cpp.select_commands([header], [self.database], scratch=self.scratch), [(self.source, self.database)]
        )

    def test_excluded_directories_are_not_linted(self) -> None:
        vendored = self.root / "source/libraries/isaacsim/rendering/lite/vk/source/src/vendored.cpp"
        vendored.parent.mkdir(parents=True)
        vendored.write_text("int vendored() { return 0; }\n")
        entries = json.loads(self.database.read_text())
        entries.append(
            {"directory": str(self.root), "file": str(vendored), "arguments": ["clang++", "-c", str(vendored)]}
        )
        self.database.write_text(json.dumps(entries))
        header = self.root / "Shared.hpp"
        header.touch()
        with mock.patch.object(cpp, "ROOT", self.root):
            # Neither a changed header nor the directory selects the vendored translation unit.
            self.assertEqual(
                cpp.select_commands([header], [self.database], scratch=self.scratch), [(self.source, self.database)]
            )
            with self.assertRaisesRegex(ValueError, "No C/C\\+\\+ translation units"):
                cpp.select_commands([vendored.parent], [self.database], scratch=self.scratch)

    def test_missing_source_command_is_an_error(self) -> None:
        source = self.root / "missing.cpp"
        source.touch()
        with self.assertRaisesRegex(ValueError, "No compilation command"):
            cpp.select_commands([source], [self.database], scratch=self.scratch)

    def _borrow(self, name: str = "Platform.cpp") -> Path:
        """Map a new source with no compilation command to the fixture source's command.

        Args:
            name: File name of the source to create.

        Returns:
            The created source.
        """
        source = self.root / name
        source.write_text("int platform = 0;\n")
        borrowed = {source.name: self.source.name}
        patches = (mock.patch.object(cpp, "ROOT", self.root), mock.patch.object(cpp, "BORROWED_COMMANDS", borrowed))
        for patch in patches:
            patch.start()
            self.addCleanup(patch.stop)
        return source

    def test_borrowed_source_uses_reference_command(self) -> None:
        """Check a source that no build compiles with its reference source's command."""
        source = self._borrow()
        borrowed_database = self.scratch / "0" / "compile_commands.json"
        expected = [(source, borrowed_database), (self.source, self.database)]
        self.assertEqual(cpp.select_commands([self.root], [self.database], scratch=self.scratch), expected)
        self.assertEqual(
            cpp.select_commands([source], [self.database], scratch=self.scratch), [(source, borrowed_database)]
        )
        entries = json.loads(borrowed_database.read_text())
        self.assertEqual(
            entries,
            [{"directory": str(self.root), "file": str(source), "arguments": ["clang++", "-c", str(source)]}],
        )

    def test_borrowed_source_converts_command_strings(self) -> None:
        """Split a reference ``command`` string and replace its source argument."""
        source = self._borrow()
        self.database.write_text(
            json.dumps(
                [
                    {
                        "directory": str(self.root),
                        "file": str(self.source),
                        "command": f"clang++ -DVALUE=1 -c '{self.source}' -o out.o",
                    }
                ]
            )
        )
        cpp.select_commands([source], [self.database], scratch=self.scratch)
        entries = json.loads((self.scratch / "0" / "compile_commands.json").read_text())
        self.assertEqual(entries[0]["arguments"], ["clang++", "-DVALUE=1", "-c", str(source), "-o", "out.o"])

    def test_compiled_source_does_not_borrow(self) -> None:
        """Use a source's own command when a database compiles it."""
        source = self._borrow()
        self.database.write_text(
            json.dumps(
                [
                    {"directory": str(self.root), "file": name, "arguments": ["clang++", "-c", name]}
                    for name in (self.source.name, source.name)
                ]
            )
        )
        self.assertEqual(
            cpp.select_commands([self.root], [self.database], scratch=self.scratch),
            [(source, self.database), (self.source, self.database)],
        )
        self.assertFalse(self.scratch.exists())

    def test_borrowed_source_needs_compiled_reference(self) -> None:
        """Report an explicit borrowed source whose reference no database compiles."""
        source = self._borrow()
        self.database.write_text("[]")
        with self.assertRaisesRegex(ValueError, "No compilation command"):
            cpp.select_commands([source], [self.database], scratch=self.scratch)

    def test_stale_borrowed_path_is_an_error(self) -> None:
        """Reject a ``BORROWED_COMMANDS`` entry whose source or reference was removed."""
        source = self._borrow()
        source.unlink()
        with self.assertRaisesRegex(ValueError, "Update BORROWED_COMMANDS"):
            cpp.select_commands([self.root], [self.database], scratch=self.scratch)

    def test_borrowed_commands_skip_windows(self) -> None:
        """Skip borrowed sources on Windows, including explicit ones, instead of failing."""
        source = self._borrow()
        with mock.patch.object(cpp, "_IS_WINDOWS", True), mock.patch("builtins.print") as printed:
            self.assertEqual(
                cpp.select_commands([self.root], [self.database], scratch=self.scratch), [(self.source, self.database)]
            )
            self.assertEqual(
                cpp.select_commands([source, self.source], [self.database], scratch=self.scratch),
                [(self.source, self.database)],
            )
        self.assertIn("checked on Linux", printed.call_args.args[0])

    def test_borrowed_databases_follow_their_references(self) -> None:
        """Write one borrowed database for each database that compiles a reference."""
        first = self._borrow("First.cpp")
        second = self.root / "nested/Second.cpp"
        second.parent.mkdir()
        second.write_text("int second = 0;\n")
        reference = self.root / "nested/Reference.cpp"
        reference.write_text("int reference = 0;\n")
        other = self.root / "nested/compile_commands.json"
        other.write_text(
            json.dumps([{"directory": str(other.parent), "file": reference.name, "arguments": ["cc", reference.name]}])
        )
        borrowed = {first.name: self.source.name, "nested/Second.cpp": "nested/Reference.cpp"}
        with mock.patch.object(cpp, "BORROWED_COMMANDS", borrowed):
            selected = dict(cpp.select_commands([first, second], [self.database, other], scratch=self.scratch))
        self.assertNotEqual(selected[first], selected[second])
        for source, arguments in ((first, ["clang++", "-c", str(first)]), (second, ["cc", str(second)])):
            self.assertEqual(json.loads(selected[source].read_text())[0]["arguments"], arguments)

    def test_repository_borrowed_commands_exist(self) -> None:
        """Keep every repository ``BORROWED_COMMANDS`` path present."""
        for name, reference in cpp.BORROWED_COMMANDS.items():
            for path in (name, reference):
                with self.subTest(path=path):
                    self.assertTrue((cpp.ROOT / path).is_file())

    def test_missing_database_is_an_error(self) -> None:
        with self.assertRaisesRegex(ValueError, "not found"):
            cpp.database_paths([self.root / "absent.json"], "Release")

    def test_empty_database_is_an_error(self) -> None:
        self.database.write_text("[]")
        with self.assertRaisesRegex(ValueError, "No compilation command"):
            cpp.select_commands([self.source], [self.database], scratch=self.scratch)

    def test_reports_diagnostics_and_only_fixes_when_requested(self) -> None:
        for fix in (False, True):
            with (
                self.subTest(fix=fix),
                mock.patch.object(cpp.shutil, "which", return_value="clang-tidy"),
                mock.patch.object(
                    cpp.subprocess,
                    "run",
                    side_effect=[mock.Mock(returncode=0), mock.Mock(returncode=1, stdout="")],
                ) as run,
                mock.patch("builtins.print"),
            ):
                self.assertEqual(cpp.run([self.source], [self.database], "Release", fix=fix), 1)
                command = run.call_args.args[0]
                self.assertIn("--warnings-as-errors=*", command)
                self.assertEqual("--fix" in command, fix)
                self.assertIn(str(self.source), command)

    def test_explicit_python_tool_does_not_invoke_cpp(self) -> None:
        with (
            mock.patch.object(lint.run_python_linting, "add_arguments", wraps=lint.run_python_linting.add_arguments),
            mock.patch.object(cpp, "run") as run,
        ):
            self.assertEqual(lint.main(["--ruff", "--path", str(self.source)]), 0)
            run.assert_not_called()

    def test_every_explicit_python_tool_skips_cpp(self) -> None:
        """Treat each Python tool flag, including the attribute comment check, as a Python-only selection."""
        for flag in ("--ruff", "--pydoclint", "--mypy", "--interrogate", "--attribute-comments"):
            with (
                self.subTest(flag=flag),
                mock.patch.object(lint.run_python_linting, "run", return_value=0),
                mock.patch.object(cpp, "run") as run,
            ):
                self.assertEqual(lint.main([flag, "--path", str(self.source)]), 0)
                run.assert_not_called()

    def test_ruff_select_does_not_implicitly_enable_cpp(self) -> None:
        """Treat a Ruff rule selection as an explicit Python-tool selection."""
        with mock.patch.object(cpp, "run") as run:
            self.assertEqual(lint.main(["--ruff-select", "D", "--path", str(self.source)]), 0)
        run.assert_not_called()

    def test_cpp_only_dispatch(self) -> None:
        with mock.patch.object(cpp, "run", return_value=1) as run:
            self.assertEqual(
                lint.main(["--cpp-only", "--path", str(self.source), "--compile-commands", str(self.database)]), 1
            )
        run.assert_called_once_with([self.source], [self.database], "Release", fix=False, jobs=None, remaps=[])

    def test_compile_commands_and_remaps_are_forwarded(self) -> None:
        """Accept several databases per option and forward parsed ``COPY=ORIGINAL`` pairs."""
        other = self.root / "other" / "compile_commands.json"
        argv = [
            "--cpp-only",
            "--path",
            str(self.source),
            "--compile-commands",
            str(self.database),
            str(other),
            "--remap-source",
            "copy=original",
        ]
        with mock.patch.object(cpp, "run", return_value=0) as run:
            self.assertEqual(lint.main(argv), 0)
        self.assertEqual(run.call_args.args[1], [self.database, other])
        self.assertEqual(run.call_args.kwargs["remaps"], [(Path("copy"), Path("original"))])

    def test_remap_source_rejects_malformed_pairs(self) -> None:
        """Require both sides of ``COPY=ORIGINAL``."""
        for value in ("copy", "=original", "copy="):
            with (
                self.subTest(value=value),
                mock.patch.object(cpp, "run") as run,
                mock.patch("sys.stderr"),
                self.assertRaises(SystemExit),
            ):
                lint.main(["--cpp-only", "--path", str(self.source), "--remap-source", value])
            run.assert_not_called()

    def test_remapped_database_checks_original_sources(self) -> None:
        """Select the original source when the database compiles a byte-identical copy."""
        copy_root = self.root / "materialized"
        copy_root.mkdir()
        copied = copy_root / self.source.name
        copied.write_text(self.source.read_text())
        build = self.root / "build"
        build.mkdir()
        database = build / "compile_commands.json"
        database.write_text(
            json.dumps(
                [
                    {
                        "directory": str(build),
                        "file": f"../materialized/{self.source.name}",
                        "arguments": ["clang++", f"-I{copy_root}/include", "-c", str(copied)],
                    }
                ]
            )
        )

        (remapped,) = cpp.remap_databases([database], [(copy_root, self.root)], self.scratch)

        entry = json.loads(remapped.read_text())[0]
        self.assertEqual(Path(entry["file"]).resolve(), self.source.resolve())
        self.assertEqual(entry["arguments"][1], f"-I{self.root.resolve().as_posix()}/include")
        self.assertEqual(entry["arguments"][3], self.source.resolve().as_posix())
        self.assertEqual(
            cpp.select_commands([self.source], [remapped], scratch=self.scratch), [(self.source, remapped)]
        )

    def _copy_database(self, entry: dict) -> tuple[Path, Path]:
        """Copy the fixture source and write a database entry under ``build``.

        Args:
            entry: Database entry; ``COPY`` in its strings is replaced with the copy directory.

        Returns:
            The copy directory and the database path.
        """
        copy_root = self.root / "materialized"
        copy_root.mkdir()
        (copy_root / self.source.name).write_text(self.source.read_text())
        build = self.root / "build"
        build.mkdir()
        database = build / "compile_commands.json"
        database.write_text(json.dumps([entry]).replace("COPY", copy_root.as_posix()))
        return copy_root, database

    def test_remap_handles_relative_directories_and_command_strings(self) -> None:
        """Make relative directories absolute and rewrite shell-quoted command strings."""
        copy_root, database = self._copy_database(
            {"directory": ".", "file": "COPY/source file.cpp", "command": "clang++ -c 'COPY/source file.cpp'"}
        )

        (remapped,) = cpp.remap_databases([database], [(copy_root, self.root)], self.scratch)

        entry = json.loads(remapped.read_text())[0]
        self.assertEqual(Path(entry["directory"]), database.parent.resolve())
        self.assertEqual(entry["arguments"], ["clang++", "-c", self.source.resolve().as_posix()])
        self.assertEqual(
            cpp.select_commands([self.source], [remapped], scratch=self.scratch), [(self.source, remapped)]
        )

    def test_remap_rewrites_arguments_relative_to_the_entry_directory(self) -> None:
        """Rewrite include and source arguments that reach the copy through ``..``."""
        copy_root, database = self._copy_database(
            {
                "directory": "COPY/../build",
                "file": "../materialized/source file.cpp",
                "arguments": ["clang++", "-I../materialized/include", "-c", "../materialized/source file.cpp"],
            }
        )

        (remapped,) = cpp.remap_databases([database], [(copy_root, self.root)], self.scratch)

        original = self.root.resolve().as_posix()
        entry = json.loads(remapped.read_text())[0]
        self.assertEqual(entry["arguments"][1:], [f"-I{original}/include", "-c", f"{original}/source file.cpp"])

    def test_remap_rejects_windows(self) -> None:
        """Refuse to remap on Windows, where command strings are not POSIX-quoted."""
        _, database = self._copy_database({"directory": str(self.root), "file": "a.cpp", "arguments": ["cc"]})
        with (
            mock.patch.object(cpp, "_IS_WINDOWS", True),
            self.assertRaisesRegex(ValueError, "not supported on Windows"),
        ):
            cpp.remap_databases([database], [(self.root, self.root)], self.scratch)

    def test_remap_matches_copies_spelled_through_symlinks(self) -> None:
        """Rewrite entries that name the copy through a symlink as well as its real path."""
        copy_root, database = self._copy_database(
            {"directory": str(self.root), "file": "LINK/source file.cpp", "arguments": ["clang++", "-c", "x"]}
        )
        link = self.root / "link"
        link.symlink_to(copy_root)
        database.write_text(database.read_text().replace("LINK", link.as_posix()))

        (remapped,) = cpp.remap_databases([database], [(link, self.root)], self.scratch)

        self.assertEqual(Path(json.loads(remapped.read_text())[0]["file"]), self.source.resolve())

    def test_remap_rejects_copies_that_match_nothing(self) -> None:
        """Fail clearly when a remap does not apply to any database entry."""
        _, database = self._copy_database({"directory": str(self.root), "file": "a.cpp", "arguments": ["cc"]})
        with self.assertRaisesRegex(ValueError, "matched no compilation database entry"):
            cpp.remap_databases([database], [(self.root / "elsewhere", self.root)], self.scratch)

    def test_repeated_path_options_accumulate(self) -> None:
        """Lint every path when ``--path`` is repeated or given several values."""
        other = self.root / "other.cpp"
        other.touch()
        for argv in (["--path", str(self.source), "--path", str(other)], ["--path", str(self.source), str(other)]):
            with self.subTest(argv=argv), mock.patch.object(cpp, "run", return_value=0) as run:
                self.assertEqual(lint.main(["--cpp-only", *argv]), 0)
                self.assertEqual(run.call_args.args[0], [self.source, other])

    def test_jobs_option_is_forwarded(self) -> None:
        """Forward ``--jobs`` to the clang-tidy runner as a keyword argument."""
        with mock.patch.object(cpp, "run", return_value=0) as run:
            self.assertEqual(lint.main(["--cpp-only", "--jobs", "3", "--path", str(self.source)]), 0)
        run.assert_called_once_with([self.source], [], "Release", fix=False, jobs=3, remaps=[])

    def test_jobs_option_rejects_non_positive_values(self) -> None:
        """Reject zero, negative, and non-integer ``--jobs`` values before linting."""
        for value in ("0", "-2", "many"):
            with (
                self.subTest(value=value),
                mock.patch.object(cpp, "run") as run,
                mock.patch("sys.stderr"),
                self.assertRaises(SystemExit),
            ):
                lint.main(["--cpp-only", "--jobs", value, "--path", str(self.source)])
            run.assert_not_called()

    def test_run_rejects_non_positive_jobs(self) -> None:
        """Reject a worker count below one when called directly."""
        with self.assertRaisesRegex(ValueError, "at least 1"):
            cpp.run([self.source], [self.database], "Release", jobs=0)

    def test_default_jobs_counts_available_cpus(self) -> None:
        """Size the default pool from the CPUs available to this process."""
        self.assertGreaterEqual(cpp.default_jobs(), 1)
        with mock.patch.object(cpp.os, "sched_getaffinity", return_value={0, 1, 2}, create=True):
            self.assertEqual(cpp.default_jobs(), 3)

    def test_undecodable_report_is_replaced(self) -> None:
        """Replace undecodable report bytes instead of aborting the run."""
        command = [sys.executable, "-c", "import sys; sys.stdout.buffer.write(b'bad \\xe9 byte\\n'); sys.exit(1)"]
        with mock.patch("builtins.print") as printed:
            self.assertEqual(cpp._check(self.source, command), 1)
        self.assertEqual(printed.call_args.args[0], f"clang-tidy: {self.source}\nbad \ufffd byte\n")

    def _add_sources(self, count: int) -> list[Path]:
        sources = [self.root / f"Unit{index}.cpp" for index in range(count)]
        entries = []
        for source in sources:
            source.write_text("int value = 0;\n")
            entries.append({"directory": str(self.root), "file": source.name, "arguments": ["clang++", source.name]})
        self.database.write_text(json.dumps(entries))
        return sources

    def _run_with_pool(
        self, sources: list[Path], failing: int | None = 1, **options: object
    ) -> tuple[int, mock.Mock, list[str]]:
        """Run with a recording thread pool and fake clang-tidy that fails only for ``sources[failing]``.

        Args:
            sources: Translation units in the fixture database.
            failing: Index of the unit whose fake clang-tidy run fails, or None for all passing.
            **options: Keyword arguments forwarded to ``run``.

        Returns:
            The run exit code, the thread pool spy, and the printed reports.
        """

        def tidy(command: list[str], **_: object) -> mock.Mock:
            if "--verify-config" in command:
                return mock.Mock(returncode=0)
            failed = failing is not None and command[1] == str(sources[failing].resolve())
            return mock.Mock(returncode=int(failed), stdout=f"report {Path(command[1]).name}\n")

        printed: list[str] = []
        with (
            mock.patch.object(cpp.shutil, "which", return_value="clang-tidy"),
            mock.patch.object(cpp.subprocess, "run", side_effect=tidy),
            mock.patch.object(cpp, "ThreadPoolExecutor", wraps=cpp.ThreadPoolExecutor) as pool,
            mock.patch("builtins.print", side_effect=lambda text, **_: printed.append(text)),
        ):
            code = cpp.run(sources, [self.database], "Release", **options)
        return code, pool, printed

    def test_translation_units_run_concurrently_with_buffered_reports(self) -> None:
        """Run units in a bounded pool and print each report whole."""
        sources = self._add_sources(4)
        code, pool, printed = self._run_with_pool(sources, jobs=3)
        self.assertEqual(code, 1)
        self.assertEqual(pool.call_args.kwargs["max_workers"], 3)
        # Each report is printed whole, headed by its own translation unit.
        self.assertCountEqual(
            printed, [f"clang-tidy: {source.resolve()}\nreport {source.name}\n" for source in sources]
        )

    def test_exit_code_reflects_any_failing_unit(self) -> None:
        """Fail when any unit fails, regardless of its position, and pass otherwise."""
        sources = self._add_sources(4)
        for failing, expected in ((None, 0), (0, 1), (3, 1)):
            with self.subTest(failing=failing):
                code, _, _ = self._run_with_pool(sources, failing=failing, jobs=2)
                self.assertEqual(code, expected)

    def test_default_jobs_use_available_cpus(self) -> None:
        """Use the available CPU count when no worker count is given."""
        sources = self._add_sources(2)
        with mock.patch.object(cpp, "default_jobs", return_value=7):
            _, pool, _ = self._run_with_pool(sources)
        self.assertEqual(pool.call_args.kwargs["max_workers"], 7)

    def test_fix_runs_serially(self) -> None:
        """Run fixes one unit at a time so shared headers are not edited concurrently."""
        sources = self._add_sources(2)
        code, pool, _ = self._run_with_pool(sources, fix=True, jobs=8)
        self.assertEqual(code, 1)
        self.assertEqual(pool.call_args.kwargs["max_workers"], 1)

    def test_premerge_forwards_cpp_and_database_options(self) -> None:
        with mock.patch.object(premerge.subprocess, "run", return_value=mock.Mock(returncode=0)) as run:
            self.assertEqual(
                premerge.check_lint_paths(
                    [self.source], "fixture", compile_commands=[self.database], configuration="Debug"
                ),
                0,
            )
        command = run.call_args.args[0]
        self.assertIn("--cpp", command)
        self.assertIn("--attribute-comments", command)
        self.assertEqual(command[command.index("--config") + 1], "Debug")
        self.assertEqual(command[command.index("--compile-commands") + 1], str(self.database))

    def test_premerge_includes_changed_headers(self) -> None:
        header = self.root / "Shared.hpp"
        header.touch()
        args = premerge.build_parser().parse_args(["--lint"])
        with (
            mock.patch.object(premerge, "is_source", return_value=True),
            mock.patch.object(premerge, "get_all_modified_files", return_value=([self.source, header], "develop")),
            mock.patch.object(premerge, "check_lint_paths", return_value=0) as run,
        ):
            self.assertEqual(premerge._run(args), 0)
        self.assertEqual(run.call_args.args[0], [self.source, header])

    def test_automatic_database_discovery_respects_configuration(self) -> None:
        library = self.root / "_build/isaacsim-libraries-debug/compile_commands.json"
        example = self.root / "_build/examples/demo/compile_commands.json"
        for path in (library, example):
            path.parent.mkdir(parents=True)
            path.write_text("[]")
        (example.parent / "CMakeCache.txt").write_text("CMAKE_BUILD_TYPE:STRING=Release\n")
        with mock.patch.object(cpp, "ROOT", self.root):
            self.assertEqual(cpp.database_paths([], "Debug"), [library])
            self.assertEqual(cpp.database_paths([], "Release"), [example])

    def test_changed_header_is_forwarded(self) -> None:
        header = self.root / "Shared.hpp"
        header.touch()
        with (
            mock.patch.object(lint, "get_uncommitted_files", return_value=[header]),
            mock.patch.object(cpp, "run", return_value=0) as run,
        ):
            self.assertEqual(lint.main(["--cpp-only", "--diff-only", "--path", str(self.root)]), 0)
        self.assertEqual(run.call_args.args[0], [header])


if __name__ == "__main__":
    unittest.main()
