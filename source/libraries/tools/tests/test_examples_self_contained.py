# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check example source ownership, import paths, and target dependency boundaries."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

from test_examples_runner import core

EXAMPLES_DIR = Path(__file__).resolve().parents[3] / "examples"
BENCHMARKS_DIR = EXAMPLES_DIR.parent / "benchmarks"
PATH_LOADING = re.compile(r"\bsys\.path\b|\bPYTHONPATH\b|\bspec_from_file_location\b|\baddsitedir\b")


class ExamplesSelfContainedTests(unittest.TestCase):
    """Keep examples independent of other examples and reject import-path workarounds."""

    def test_only_series_metadata_outside_example_folders(self) -> None:
        """Reject shared code or data outside the folders that hold ``isaacsim.toml``."""
        roots = [
            manifest.parent
            for directory in (EXAMPLES_DIR, BENCHMARKS_DIR)
            for manifest in directory.rglob("isaacsim.toml")
        ]
        stray = sorted(
            path.as_posix()
            for path in (*EXAMPLES_DIR.rglob("*"), *BENCHMARKS_DIR.rglob("*"))
            if path.is_file()
            and "__pycache__" not in path.parts
            and path.suffix != ".md"
            and path.name != "series.toml"
            and not any(path.is_relative_to(root) for root in roots)
        )
        self.assertEqual(stray, [], "Keep example code and data inside a target folder")

    def test_examples_do_not_depend_on_other_examples(self) -> None:
        """Reject direct and transitive example dependencies, while allowing application and tool targets."""
        examples, _ = core.manifest._load_collection(EXAMPLES_DIR)
        offenders = sorted(
            f"{example.id} -> {dependency.id}"
            for example in examples
            if example.root.is_relative_to(EXAMPLES_DIR)
            for dependency in core.manifest.expand_targets(examples, (example,))
            if dependency.id != example.id and dependency.root.is_relative_to(EXAMPLES_DIR)
        )
        self.assertEqual(
            offenders, [], "Examples must not depend on other examples; use library or application targets"
        )

    def test_examples_do_not_modify_import_paths(self) -> None:
        """Reject Python path edits and path-based module loading in example sources."""
        offenders = sorted(
            path.as_posix()
            for path in (*EXAMPLES_DIR.rglob("*.py"), *BENCHMARKS_DIR.rglob("*.py"))
            if PATH_LOADING.search(path.read_text(encoding="utf-8"))
        )
        self.assertEqual(offenders, [], "Use declared dependencies, not Python path edits or file-path module loading")


if __name__ == "__main__":
    unittest.main()
