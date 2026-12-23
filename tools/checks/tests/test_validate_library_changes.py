# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for standalone-library pre-merge validation."""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
import unittest
from contextlib import ExitStack
from pathlib import Path
from unittest import mock

CHECKS_DIR = Path(__file__).resolve().parents[1]
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import pre_merge_validate  # noqa: E402
import repo_helpers  # noqa: E402
import run_python_linting  # noqa: E402
import validate_library_changes as validator  # noqa: E402

CHANGELOG = """# Changelog

## [Unreleased]

### Added

## [1.0.0] - 2026-01-01

- Initial release.
"""


def _git(repo: Path, *args: str) -> str:
    """Run Git in a temporary test repository."""
    proc = subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True, text=True)
    return proc.stdout.strip()


def _init_repo(repo: Path) -> str:
    """Create a committed standalone-library fixture and return its commit."""
    module = repo / "source" / "libraries" / "isaacsim" / "demo" / "widget"
    module.mkdir(parents=True)
    (module / "CHANGELOG.md").write_text(CHANGELOG, encoding="utf-8")
    (module / "widget.py").write_text('"""Widget."""\n', encoding="utf-8")
    (repo / "source" / "libraries" / "VERSION").write_text("1.0.0\n", encoding="utf-8")
    _git(repo, "init")
    _git(repo, "config", "user.email", "test@example.com")
    _git(repo, "config", "user.name", "Test User")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "fixture")
    return _git(repo, "rev-parse", "HEAD")


class LibraryMetadataTests(unittest.TestCase):
    """Exercise metadata validation without changelog requirements."""

    def test_shipped_changes_do_not_require_changelog_edits(self) -> None:
        """Allow code, build, and shared-interface changes without changelog edits."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            base = _init_repo(repo)
            module = repo / "source/libraries/isaacsim/demo/widget"
            for source in (
                module / "widget.py",
                module / "CMakeLists.txt",
            ):
                with self.subTest(source=source):
                    source.parent.mkdir(parents=True, exist_ok=True)
                    source.write_text("# Updated shipped content.\n", encoding="utf-8")
                    self.assertEqual(validator.validate_library_changes([source], base, repo, check_version=False), 0)

    def test_existing_unreleased_entry_can_be_revised(self) -> None:
        """Allow consolidating an unreleased entry without adding a new bullet."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            _init_repo(repo)
            module = repo / "source/libraries/isaacsim/demo/widget"
            changelog = module / "CHANGELOG.md"
            current = CHANGELOG.replace(
                "### Added\n", "### Added\n\n- Add the widget API.\n\n### Fixed\n\n- Fix initial widget setup.\n"
            )
            changelog.write_text(current, encoding="utf-8")
            _git(repo, "add", ".")
            _git(repo, "commit", "-m", "record unreleased API")
            base = _git(repo, "rev-parse", "HEAD")
            source = module / "widget.py"
            source.write_text('"""Updated widget."""\n', encoding="utf-8")
            changelog.write_text(current.replace("\n### Fixed\n\n- Fix initial widget setup.\n", ""), encoding="utf-8")
            self.assertEqual(
                validator.validate_library_changes([source, changelog], base, repo, check_version=False), 0
            )

    def test_changelog_content_and_removal_are_not_validated(self) -> None:
        """Allow arbitrary changelog edits and removal without a formatting gate."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            base = _init_repo(repo)
            changelog = repo / "source/libraries/isaacsim/demo/widget/CHANGELOG.md"
            changelog.write_text("# History\n## [undated]\n", encoding="utf-8")
            self.assertEqual(validator.validate_library_changes([changelog], base, repo, check_version=False), 0)
            changelog.unlink()
            self.assertEqual(validator.validate_library_changes([changelog], base, repo, check_version=False), 0)

    def test_removed_module_does_not_require_removed_changelog(self) -> None:
        """Allow removing a complete module without retaining its changelog."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            base = _init_repo(repo)
            module = repo / "source" / "libraries" / "isaacsim" / "demo" / "widget"
            source = module / "widget.py"
            changelog = module / "CHANGELOG.md"
            source.unlink()
            changelog.unlink()
            module.rmdir()

            errors = validator.validate_library_changes([source, changelog], base, repo, check_version=False)
            self.assertEqual(errors, 0)

    def test_invalid_base_ref_fails_validation(self) -> None:
        """Reject an invalid comparison ref used for change discovery."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            _init_repo(repo)
            version = repo / "source" / "libraries" / "VERSION"
            errors = validator.validate_library_changes([version], "missing-base", repo, check_version=False)
            self.assertEqual(errors, 1)

    def test_version_check_failure_is_propagated(self) -> None:
        """Return a failure when shared library version metadata is inconsistent."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            _init_repo(repo)
            version = repo / "source" / "libraries" / "VERSION"
            with mock.patch.object(validator, "_run_version_check", return_value=1):
                errors = validator.validate_library_changes([version], None, repo)
            self.assertEqual(errors, 1)


class GitChangeDiscoveryTests(unittest.TestCase):
    """Exercise rename, deletion, and untracked-file discovery."""

    def test_git_ref_helpers_support_an_explicit_repository(self) -> None:
        """Resolve and inspect refs in a caller-provided repository."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            base = _init_repo(repo)
            changelog = Path("source/libraries/isaacsim/demo/widget/CHANGELOG.md")

            self.assertEqual(repo_helpers.get_merge_base(base, repo), base)
            self.assertEqual(repo_helpers.read_text_at_ref(base, changelog, repo), CHANGELOG)

    def test_branch_rename_reports_old_and_new_paths(self) -> None:
        """Treat a rename as a deletion plus addition for ownership checks."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            base = _init_repo(repo)
            source = repo / "source" / "libraries" / "isaacsim" / "demo" / "widget" / "widget.py"
            renamed = source.with_name("renamed.py")
            source.rename(renamed)
            _git(repo, "add", "-A")
            _git(repo, "commit", "-m", "rename")

            with mock.patch.object(repo_helpers, "REPO_ROOT", repo):
                changed = repo_helpers.get_branch_files(base)

            self.assertIn(source, changed)
            self.assertIn(renamed, changed)

    def test_all_modified_files_include_untracked_files(self) -> None:
        """Include new untracked files in the complete local change set."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            base = _init_repo(repo)
            untracked = repo / "source" / "libraries" / "new_file.py"
            untracked.write_text('"""New file."""\n', encoding="utf-8")

            with mock.patch.object(repo_helpers, "REPO_ROOT", repo):
                changed, resolved_base = repo_helpers.get_all_modified_files(base)

            self.assertEqual(resolved_base, base)
            self.assertIn(untracked, changed)


class OrchestrationTests(unittest.TestCase):
    """Exercise pre-merge check orchestration."""

    def test_default_validation_checks_library_metadata(self) -> None:
        """Validate library metadata by default on develop."""
        source = next(repo_helpers.LIBRARIES_DIR.rglob("*.py"))
        args = pre_merge_validate.build_parser().parse_args(["--skip-format", "--base-branch", "HEAD"])
        with (
            mock.patch.object(pre_merge_validate, "get_all_modified_files", return_value=([source], "HEAD")),
            mock.patch.object(pre_merge_validate, "check_lint_paths", return_value=0) as lint,
            mock.patch.object(pre_merge_validate, "validate_library_changes", return_value=0) as validate,
        ):
            result = pre_merge_validate._run(args)
        self.assertEqual(result, 0)
        lint.assert_called_once_with(
            [source],
            "libraries, examples, applications, benchmarks, CLI, and tools",
            fix=False,
            compile_commands=[],
            configuration="Release",
        )
        validate.assert_called_once_with([source], "HEAD")

    def test_catalog_changes_check_example_imports(self) -> None:
        """Check example imports against the library build only when catalog sources change."""
        args = pre_merge_validate.build_parser().parse_args(["--base-branch", "HEAD"])
        with tempfile.TemporaryDirectory() as directory, ExitStack() as stack:
            root = Path(directory)
            stack.enter_context(mock.patch.object(pre_merge_validate, "REPO_ROOT", root))
            stack.enter_context(mock.patch.object(pre_merge_validate, "validate_library_changes", return_value=0))
            check = stack.enter_context(mock.patch.object(pre_merge_validate.check_example_imports, "main"))
            check.return_value = 1
            files = stack.enter_context(mock.patch.object(pre_merge_validate, "get_all_modified_files"))
            examples = ([root / "source/examples/x/main.py"], "HEAD")
            files.return_value = examples
            self.assertEqual(pre_merge_validate._run(args), 0)
            (root / "_build/isaacsim-libraries-release/packages").mkdir(parents=True)
            files.return_value = ([root / "source/libraries/x.py"], "HEAD")
            self.assertEqual(pre_merge_validate._run(args), 0)
            check.assert_not_called()
            files.return_value = examples
            self.assertEqual(pre_merge_validate._run(args), 1)
        check.assert_called_once_with(["--build", str(root / "_build/isaacsim-libraries-release")])

    def test_deleted_only_change_skips_format_process(self) -> None:
        """Do not pass deleted paths to the repository formatter."""
        deleted = repo_helpers.LIBRARIES_DIR / "deleted.py"
        args = pre_merge_validate.build_parser().parse_args(["--format", "--base-branch", "HEAD"])
        with (
            mock.patch.object(pre_merge_validate, "get_all_modified_files", return_value=([deleted], "HEAD")),
            mock.patch.object(pre_merge_validate, "check_format_paths") as start_format,
        ):
            result = pre_merge_validate._run(args)

        self.assertEqual(result, 0)
        start_format.assert_not_called()

    def test_client_changes_are_not_sent_to_python_or_cpp_checks(self) -> None:
        """Route only Python and C/C++ files to the formatter and linters when client code also changed."""
        source = next(repo_helpers.LIBRARIES_DIR.rglob("*.py"))
        client = repo_helpers.REPO_ROOT / "source/libraries/isaacsim/application/client/renderer/api-contracts.ts"
        for changed, expected in (([client, source], [source]), ([client], None)):
            args = pre_merge_validate.build_parser().parse_args(["--base-branch", "HEAD"])
            with (
                self.subTest(changed=changed),
                mock.patch.object(pre_merge_validate, "get_all_modified_files", return_value=(changed, "HEAD")),
                mock.patch.object(pre_merge_validate, "check_format_paths", return_value=0) as start_format,
                mock.patch.object(pre_merge_validate, "check_lint_paths", return_value=0) as lint,
                mock.patch.object(pre_merge_validate, "validate_library_changes", return_value=0),
                mock.patch.object(pre_merge_validate, "log_info") as info,
            ):
                self.assertEqual(pre_merge_validate._run(args), 0)
            if expected is None:
                start_format.assert_not_called()
                lint.assert_not_called()
            else:
                self.assertEqual(start_format.call_args.args[0], expected)
                self.assertEqual(lint.call_args.args[0], expected)
            self.assertTrue(any("clients-check" in call.args[0] for call in info.call_args_list))


class LintTargetTests(unittest.TestCase):
    """Keep default and diff-only linting scoped to library consumers."""

    def test_missing_selected_tool_fails_instead_of_skipping(self) -> None:
        """A missing tool must not turn a lint check into a successful no-op."""
        parser = argparse.ArgumentParser()
        run_python_linting.add_arguments(parser)
        run = run_python_linting.run
        args = parser.parse_args(["--ruff", "--no-color"])
        with (
            mock.patch.object(run_python_linting, "discover_tools", return_value={"ruff": mock.Mock(available=False)}),
            mock.patch.object(run_python_linting, "print_tool_availability"),
        ):
            self.assertEqual(run(args), 1)

    def test_library_targets_and_explicit_paths(self) -> None:
        source = next(repo_helpers.LIBRARIES_DIR.rglob("*.py"))
        outside = Path(__file__).resolve()
        for arguments, expected in (
            # Default targets also include JavaScript tooling files, which the Python linter skips.
            ([], [path for path in run_python_linting.default_targets() if path.is_dir() or path.suffix == ".py"]),
            (["--diff-only"], sorted([source, outside])),
            (["--path", str(outside)], [outside]),
        ):
            with self.subTest(arguments=arguments), ExitStack() as stack:
                parser = argparse.ArgumentParser()
                run_python_linting.add_arguments(parser)
                run = run_python_linting.run
                args = parser.parse_args(["--ruff", "--no-color", *arguments])
                stack.enter_context(
                    mock.patch.object(
                        run_python_linting, "discover_tools", return_value={"ruff": mock.Mock(available=True)}
                    )
                )
                stack.enter_context(mock.patch.object(run_python_linting, "print_tool_availability"))
                stack.enter_context(mock.patch.object(run_python_linting, "print_summary"))
                stack.enter_context(
                    mock.patch.object(run_python_linting, "get_uncommitted_files", return_value={source, outside})
                )
                check = stack.enter_context(
                    mock.patch.object(
                        run_python_linting,
                        "run_tools_on_directory",
                        return_value=mock.Mock(skipped=False, has_errors=False, total_errors=0),
                    )
                )
                self.assertEqual(run(args), 0)
                linted = [call.kwargs["target"] for call in check.call_args_list]
                self.assertEqual(linted, expected)
                if not arguments:
                    self.assertIn(repo_helpers.REPO_ROOT / "source/applications", linted)
                    self.assertNotIn(repo_helpers.REPO_ROOT / "tools/build-clients.mjs", linted)


class SourceSelectionRegressionTests(unittest.TestCase):
    """Check source ownership and failure behavior at the command boundary."""

    def test_tools_are_checked_but_legacy_and_bootstrap_paths_are_not(self) -> None:
        """Apply the same maintained-source scope to formatting and linting."""
        tool = CHECKS_DIR / "repo_helpers.py"
        paths = [
            tool,
            repo_helpers.REPO_ROOT / "other/demo/example.py",
            repo_helpers.REPO_ROOT / "other/demo.py",
            repo_helpers.REPO_ROOT / "tools/packman/bootstrap.py",
        ]
        args = pre_merge_validate.build_parser().parse_args(["--lint", "--format"])
        with (
            mock.patch.object(pre_merge_validate, "get_all_modified_files", return_value=(paths, "HEAD")),
            mock.patch.object(Path, "is_file", return_value=True),
            mock.patch.object(pre_merge_validate, "check_format_paths", return_value=0) as formatting,
            mock.patch.object(pre_merge_validate, "check_lint_paths", return_value=0) as lint,
        ):
            self.assertEqual(pre_merge_validate._run(args), 0)
        self.assertEqual(formatting.call_args.args[0], [tool])
        self.assertEqual(lint.call_args.args[0], [tool])

    def test_modified_applies_to_all_checks(self) -> None:
        """Use only local changes for formatting, lint, and metadata selection."""
        tool = CHECKS_DIR / "repo_helpers.py"
        args = pre_merge_validate.build_parser().parse_args(["--modified"])
        with (
            mock.patch.object(pre_merge_validate, "get_all_modified_files") as branch,
            mock.patch.object(pre_merge_validate, "get_uncommitted_files", return_value={tool}),
            mock.patch.object(pre_merge_validate, "check_format_paths", return_value=0) as formatting,
            mock.patch.object(pre_merge_validate, "check_lint_paths", return_value=0) as lint,
            mock.patch.object(pre_merge_validate, "validate_library_changes", return_value=0) as metadata,
        ):
            self.assertEqual(pre_merge_validate._run(args), 0)
        branch.assert_not_called()
        formatting.assert_called_once_with([tool], fix=False)
        self.assertEqual(lint.call_args.args[0], [tool])
        metadata.assert_called_once_with([tool], None)

    def test_invalid_base_fails_format_only(self) -> None:
        """A failed comparison must not report a successful empty format check."""
        args = pre_merge_validate.build_parser().parse_args(["--format", "--base-branch", "missing"])
        with mock.patch.object(pre_merge_validate, "get_all_modified_files", side_effect=ValueError("missing ref")):
            self.assertEqual(pre_merge_validate._run(args), 1)

    def test_missing_formatter_fails(self) -> None:
        """Require the formatter to exist when formatting is requested."""
        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.object(pre_merge_validate, "REPO_ROOT", Path(directory)),
        ):
            self.assertEqual(pre_merge_validate.check_format_paths([Path("demo.py")]), 1)

    def test_format_check_verifies_and_fix_rewrites(self) -> None:
        """Pass --verify only when checking, so fix mode lets the formatter rewrite files."""
        source = CHECKS_DIR / "repo_helpers.py"
        with mock.patch.object(pre_merge_validate.subprocess, "run", return_value=mock.Mock(returncode=0)) as run:
            self.assertEqual(pre_merge_validate.check_format_paths([source]), 0)
            self.assertEqual(pre_merge_validate.check_format_paths([source], fix=True), 0)
        verify, fix = (call.args[0] for call in run.call_args_list)
        self.assertEqual(verify[-2:], ["--verify", str(source)])
        self.assertEqual(fix[-1], str(source))
        self.assertNotIn("--verify", fix)

    def test_git_paths_preserve_special_characters_and_invalid_refs_fail(self) -> None:
        """Read quoted and whitespace-containing names without loss."""
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory)
            base = _init_repo(repo)
            source = repo / ' spaces " and é.py'
            source.write_text("pass\n", encoding="utf-8")
            with mock.patch.object(repo_helpers, "REPO_ROOT", repo):
                self.assertIn(source, repo_helpers.get_uncommitted_files())
                _git(repo, "add", "-A")
                _git(repo, "commit", "-m", "source")
                self.assertIn(source, repo_helpers.get_branch_files(base))
                with self.assertRaises(ValueError):
                    repo_helpers.get_branch_files("missing-ref")


if __name__ == "__main__":
    unittest.main()
