# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise patch accounting against real Git diffs and collector JSON formats."""

from __future__ import annotations

import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from tools.github.ci import library_mr_coverage as mr_coverage

PYTHON = "source/libraries/isaacsim/common/demo/python/demo.py"
NATIVE = "source/libraries/isaacsim/common/demo/src/demo.cpp"


class MRCoverageTests(unittest.TestCase):
    """Use committed source snapshots so coverage identities and diff coordinates are meaningful."""

    def setUp(self) -> None:
        """Create an isolated repository without hooks or signing dependencies."""
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        # Minimal CI images may have no Git templates; exercise that layout everywhere.
        self.git("init", "--quiet", "--template=")
        self.git("config", "user.name", "Coverage Test")
        self.git("config", "user.email", "coverage@example.invalid")
        self.git("config", "commit.gpgsign", "false")
        self.git("config", "core.hooksPath", "/dev/null")
        exclude = self.root / ".git/info/exclude"
        exclude.parent.mkdir(parents=True, exist_ok=True)
        exclude.write_text("_build/\n", encoding="utf-8")
        self.output = self.root / "_build" / "ci" / "coverage"
        self.base = self.commit()

    def git(self, *args: str) -> str:
        """Run Git in the isolated fixture repository."""
        return mr_coverage.run_git(self.root, *args).strip()

    def write_source(self, name: str, text: str) -> None:
        """Write fixture source, including names with spaces or non-ASCII characters."""
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")

    def commit(self) -> str:
        """Commit only fixture inputs and return the immutable source identity."""
        self.git("add", "--all")
        self.git("commit", "--quiet", "--allow-empty", "-m", "Fixture")
        return self.git("rev-parse", "HEAD")

    def write_reports(self, python: dict | None = None, native: list | None = None, *, passed: bool = True) -> None:
        """Create the language report schemas consumed by the real aggregation command."""
        for filename, document in (
            ("summary.json", {"commit": self.git("rev-parse", "HEAD"), "tests_passed": passed}),
            ("python/coverage.json", {"files": python or {}}),
            ("native/coverage.json", {"gcovr/format_version": "0.14", "files": native or []}),
        ):
            destination = self.output / filename
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(json.dumps(document), encoding="utf-8")

    def environment(self) -> dict[str, str]:
        """Model GitLab's detached MR pipeline variables."""
        return {
            "CI_MERGE_REQUEST_IID": "42",
            "CI_MERGE_REQUEST_EVENT_TYPE": "detached",
            "CI_MERGE_REQUEST_DIFF_BASE_SHA": self.base,
            "CI_COMMIT_SHA": self.git("rev-parse", "HEAD"),
        }

    def test_declaration_only_headers_need_no_measurements(self) -> None:
        """Compiler reports may omit declarations, but must still account for inline code."""
        header = "source/libraries/isaacsim/common/demo/include/Demo.hpp"
        self.write_source(PYTHON, "value = 1\n")
        self.base = self.commit()
        self.write_source(PYTHON, "value = 2\n")
        declarations = (
            "#pragma once\n#include <memory>\nnamespace demo {\n"
            "namespace alias = ::other::namespace_;\n"
            "class DEMO_API View final : public Base {\n"
            "public: void step(int count = {}); virtual ~View();\n"
            'void define(const std::string& type = "Xform", const std::string& mode = "tree");\n'
            "private: bool closed = false; void* stage = nullptr; };\n}\n"
        )
        self.write_source(header, declarations)
        self.commit()
        self.write_reports({PYTHON: {"executed_lines": [1], "missing_lines": [], "excluded_lines": []}}, [])
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual(report["status"], "available")
        self.assertEqual(report["unmeasured_files"], [])
        for source in (
            "inline int value() { return 1; }",
            "struct View { int value() const { return 1; } };",
            "inline auto value = [] { return 1; }();",
            "inline int value = initialize();",
            'inline std::string value = "Xform";',
            "#define BODY return 1\ninline int value() { BODY; }",
            "struct View { View() : member{1} {} int member; };",
            "CARB_PLUGIN_IMPL(descriptor, View)\n",
            "namespace demo { DEFINE_GETTER(int, value) }",
        ):
            with self.subTest(source=source):
                self.assertFalse(mr_coverage.declaration_only_header(source))
        self.write_source(header, "inline int value() { return 1; }\n")
        self.commit()
        self.write_reports({PYTHON: {"executed_lines": [1], "missing_lines": [], "excluded_lines": []}}, [])
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual(report["unmeasured_files"], [header])

    def test_weighted_patch_uses_only_changed_executable_lines(self) -> None:
        """Combine hit counts, not language percentages, and ignore unchanged/excluded lines."""
        self.write_source(PYTHON, "unchanged = 1\nold = 2\n")
        self.base = self.commit()
        self.write_source(PYTHON, "unchanged = 1\nchanged = 3\nmissed = 4\n# comment\nkernel = 5\n")
        self.write_source(NATIVE, "int hit = 1;\nint missed = 2;\n// comment\nint excluded = 3;\nint hit_again = 4;\n")
        self.commit()
        self.write_reports(
            {PYTHON: {"executed_lines": [1, 2], "missing_lines": [3, 5], "excluded_lines": [5]}},
            [
                {
                    "file": NATIVE,
                    "lines": [
                        {"line_number": 1, "count": 4},
                        {"line_number": 2, "count": 0},
                        {"line_number": 3, "count": 0, "noncode": True},
                        {"line_number": 4, "count": 0, "gcovr/excluded": True},
                        {"line_number": 5, "count": 1},
                    ],
                }
            ],
        )
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual(report["status"], "available")
        self.assertEqual((report["covered"], report["total"], report["percent"]), (3, 5, 60))
        self.assertEqual(
            {entry["file"]: entry["uncovered_lines"] for entry in report["files"]}, {PYTHON: [3], NATIVE: [2]}
        )
        with contextlib.redirect_stdout(io.StringIO()) as log:
            mr_coverage.write_report(report, self.output)
        self.assertIn("MR COVERAGE: 60.00% (3/5", log.getvalue())
        self.assertNotIn("COMBINED LINE COVERAGE", log.getvalue())
        self.assertIn("mr_coverage_available Yes\n", (self.output / "mr-coverage.txt").read_text())
        self.assertIn("mr_coverage_percent 60.00\n", (self.output / "mr-coverage.txt").read_text())
        self.assertEqual(json.loads((self.output / "mr-coverage.json").read_text()), report)
        self.assertIn(PYTHON, (self.output / "mr-coverage.md").read_text())

    def test_renames_keep_only_modified_lines(self) -> None:
        """A rename alone adds no executable lines, even with unusual filenames."""
        self.write_source(PYTHON, "".join(f"value_{i} = {i}\n" for i in range(20)))
        self.base = self.commit()
        renamed = PYTHON.replace("demo.py", "renamed space é.py")
        (self.root / PYTHON).rename(self.root / renamed)
        head = self.commit()
        self.assertEqual(mr_coverage.changed_lines(self.root, self.base, head), {})
        self.write_source(renamed, (self.root / renamed).read_text().replace("value_5 = 5", "value_5 = 99"))
        head = self.commit()
        self.assertEqual(mr_coverage.changed_lines(self.root, self.base, head), {renamed: {6}})

    def test_deletions_and_out_of_scope_changes_are_not_denominator(self) -> None:
        """Tests, docs, tools, applications, deleted files and removed lines cannot inflate the result."""
        self.write_source(PYTHON, "keep = 1\nremove = 2\n")
        self.write_source(NATIVE, "int removed = 1;\n")
        self.base = self.commit()
        self.write_source(PYTHON, "keep = 1\n")
        (self.root / NATIVE).unlink()
        for name in (
            "source/libraries/isaacsim/common/demo/tests/python/test_demo.py",
            "source/libraries/testing/coverage/sitecustomize.py",
            "source/libraries/isaacsim/usd/ovstage/tools/generate_ovrtx_schema_names.py",
            "source/libraries/isaacsim/common/demo/tools/generator.cpp",
            "source/libraries/README.md",
            "source/applications/demo.py",
            "tools/demo.py",
        ):
            self.write_source(name, "new = 1\n")
        self.commit()
        self.write_reports({PYTHON: {"executed_lines": [1], "missing_lines": [], "excluded_lines": []}})
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual(report["status"], "not_applicable")
        self.assertIsNone(report["percent"])

    def test_moves_into_library_scope_count_all_executable_lines(self) -> None:
        """Treat code moved from tools or tests as newly introduced library code."""
        for index, (before, destination) in enumerate(
            (
                ("tools/helper.py", PYTHON),
                ("source/libraries/isaacsim/common/demo/tools/helper.py", PYTHON),
                ("source/libraries/isaacsim/common/demo/tests/python/helper.py", PYTHON),
                ("tools/helper.cpp", NATIVE),
                ("source/libraries/isaacsim/common/demo/tests/cpp/helper.cpp", NATIVE),
            )
        ):
            with self.subTest(before=before):
                destination = destination.replace("demo.", f"moved_{index}.")
                self.write_source(before, "".join(f"value_{i} = {i}\n" for i in range(20)))
                self.base = self.commit()
                (self.root / destination).parent.mkdir(parents=True, exist_ok=True)
                (self.root / before).rename(self.root / destination)
                head = self.commit()
                self.assertTrue(self.git("diff", "--name-status", "--find-renames", self.base, head).startswith("R100"))
                self.assertEqual(
                    mr_coverage.changed_lines(self.root, self.base, head), {destination: set(range(1, 21))}
                )
                if destination.endswith(".py"):
                    self.write_reports(
                        {
                            destination: {
                                "executed_lines": [1],
                                "missing_lines": list(range(2, 21)),
                                "excluded_lines": [],
                            }
                        }
                    )
                else:
                    self.write_reports(
                        native=[
                            {
                                "file": destination,
                                "lines": [{"line_number": i, "count": int(i == 1)} for i in range(1, 21)],
                            }
                        ]
                    )
                report = mr_coverage.build_report(self.root, self.output, self.environment())
                self.assertEqual(
                    (report["status"], report["covered"], report["total"], report["percent"]), ("available", 1, 20, 5)
                )

    def test_moves_out_of_library_scope_are_ignored(self) -> None:
        """Moving library code into an excluded directory contributes no changed library lines."""
        self.write_source(PYTHON, "value = 1\n")
        self.base = self.commit()
        destination = self.root / "tools/helper.py"
        destination.parent.mkdir(parents=True)
        (self.root / PYTHON).rename(destination)
        self.assertEqual(mr_coverage.changed_lines(self.root, self.base, self.commit()), {})

    def test_no_executable_changes_is_na_but_uncovered_code_is_zero(self) -> None:
        """Distinguish comments/docstrings from executable lines that no test reached."""
        self.write_source(PYTHON, '"""Documentation."""\n# comment\n')
        self.commit()
        self.write_reports({PYTHON: {"executed_lines": [], "missing_lines": [], "excluded_lines": []}})
        self.assertEqual(
            mr_coverage.build_report(self.root, self.output, self.environment())["status"], "not_applicable"
        )
        self.write_source(PYTHON, "uncovered = 1\n")
        self.commit()
        self.write_reports({PYTHON: {"executed_lines": [], "missing_lines": [1], "excluded_lines": []}})
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual((report["status"], report["percent"]), ("available", 0))

    def test_missing_file_failed_tests_and_stale_reports_do_not_publish_percentage(self) -> None:
        """Missing measurements and failed/stale runs must never look like complete coverage."""
        self.write_source(PYTHON, "hit = 1\n")
        self.write_source(NATIVE, "int unbuilt = 0;\n")
        self.commit()
        python = {PYTHON: {"executed_lines": [1], "missing_lines": [], "excluded_lines": []}}
        self.write_reports(python)
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual(report["unmeasured_files"], [NATIVE])
        self.assertEqual(report["status"], "unavailable")
        self.assertIsNone(report["percent"])
        with contextlib.redirect_stdout(io.StringIO()) as log:
            mr_coverage.write_report(report, self.output)
        self.assertIn(f"Changed source without coverage measurements: {json.dumps(NATIVE)}", log.getvalue())
        metrics = (self.output / "mr-coverage.txt").read_text()
        self.assertIn("mr_coverage_available No\n", metrics)
        self.assertNotIn("mr_coverage_percent", metrics)
        self.write_reports(python, [{"file": NATIVE, "lines": [{"line_number": 1, "count": 1}]}], passed=False)
        self.assertEqual(mr_coverage.build_report(self.root, self.output, self.environment())["status"], "partial")
        self.commit()
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertIn("different commit", report["reason"])
        self.assertIsNone(report["percent"])

    def test_missing_history_wrong_checkout_and_merged_results_are_explicit(self) -> None:
        """Unsupported contexts cannot silently compare against an unrelated commit."""
        for overrides, reason in (
            ({"CI_MERGE_REQUEST_DIFF_BASE_SHA": ""}, "DIFF_BASE_SHA is missing"),
            ({"CI_MERGE_REQUEST_DIFF_BASE_SHA": "f" * 40}, "Cannot calculate"),
            ({"CI_COMMIT_SHA": "e" * 40}, "checkout does not match"),
            ({"CI_MERGE_REQUEST_EVENT_TYPE": "merged_result"}, "source-line mapping"),
        ):
            with self.subTest(overrides=overrides):
                report = mr_coverage.build_report(self.root, self.output, self.environment() | overrides)
                self.assertEqual(report["status"], "unavailable")
                self.assertIn(reason, report["reason"])
                self.assertIsNone(report["percent"])

    def test_missing_or_malformed_reports_are_explicit(self) -> None:
        """Retain an explanatory artifact when input reports cannot be read."""
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual(report["status"], "unavailable")
        self.write_reports()
        (self.output / "python/coverage.json").write_text("{invalid")
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual(report["status"], "unavailable")
        self.assertIsNone(report["percent"])

    def test_local_comparison_uses_merge_base_and_cli_writes_artifacts(self) -> None:
        """A target branch that advanced separately must not contribute its changes to the mr_coverage."""
        self.git("branch", "target")
        self.write_source(PYTHON, "hit = 1\n")
        head = self.commit()
        self.git("checkout", "--quiet", "target")
        self.write_source(NATIVE, "int target_only = 1;\n")
        self.commit()
        self.git("checkout", "--quiet", "--detach", head)
        self.write_reports(
            {str(self.root / PYTHON): {"executed_lines": [1], "missing_lines": [], "excluded_lines": []}}
        )
        env = {key: value for key, value in os.environ.items() if not key.startswith("CI_")}
        process = subprocess.run(
            [sys.executable, mr_coverage.__file__, "--root", str(self.root), "--base", "target"],
            check=True,
            capture_output=True,
            text=True,
            env=env,
        )
        self.assertIn("MR COVERAGE: 100.00%", process.stdout)
        report = json.loads((self.output / "mr-coverage.json").read_text())
        self.assertEqual(report["base_commit"], self.base)
        self.assertEqual(report["total"], 1)

    def test_large_patch_has_no_api_file_limit(self) -> None:
        """Compute the full Git diff rather than relying on paginated/truncated MR API diffs."""
        files = {}
        for i in range(30):
            name = PYTHON.replace("demo.py", f"demo_{i}.py")
            self.write_source(name, "hit = 1\n")
            files[name] = {"executed_lines": [1], "missing_lines": [], "excluded_lines": []}
        self.commit()
        self.write_reports(files)
        report = mr_coverage.build_report(self.root, self.output, self.environment())
        self.assertEqual((report["covered"], report["total"]), (30, 30))

    def test_non_mr_pipeline_needs_no_reports_and_has_no_percentage(self) -> None:
        """Develop/scheduled runs leave the existing overall metric independent."""
        report = mr_coverage.build_report(self.root, self.output, {})
        self.assertEqual(report["status"], "not_applicable")
        with contextlib.redirect_stdout(io.StringIO()):
            mr_coverage.write_report(report, self.output)
        self.assertNotIn("mr_coverage_percent", (self.output / "mr-coverage.txt").read_text())


if __name__ == "__main__":
    unittest.main()
