# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Report MR coverage from existing Python/native reports without running tests."""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
from pathlib import Path

__all__ = [
    "build_report",
    "changed_lines",
    "main",
    "read_measurements",
    "resolve_commit",
    "run_git",
    "source_language",
    "write_report",
]

ROOT = Path(__file__).resolve().parents[3]
COVERAGE_DIRECTORY = Path("_build") / "ci" / "coverage"
NATIVE_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".inl", ".ipp", ".tpp"}
HEADER_SUFFIXES = {".h", ".hh", ".hpp", ".hxx"}


# A function-like macro invocation, which can expand to definitions; export macros are never invoked.
_MACRO_CALL = re.compile(r"\b[A-Z][A-Z0-9_]*\s*\(")
# A namespace or class/struct/union/enum head, with an optional export macro, `final`, and base list.
_SCOPE_HEAD = re.compile(
    r"(?:^|\s)(?:namespace|class|struct|union|enum(?:\s+class)?)\s+(?:[A-Z][A-Z0-9_]*\s+)?[\w:]+"
    r"(?:\s+final)?(?:\s*:[\w:,\s]+)?\s*$"
)


def declaration_only_header(source: str) -> bool:
    """Recognize headers containing only declarations, conservatively.

    Gcov omits headers with no executable lines. Accept namespace/type scopes and
    declarations, but leave function bodies, initializer lists, macros with bodies,
    and nontrivial initializers subject to the missing-measurement check.

    Args:
        source: Header text at the reviewed commit.

    Returns:
        True only for declaration-only syntax recognized here.
    """
    source = re.sub(r"/\*.*?\*/|//[^\n]*", "", source, flags=re.DOTALL)
    source = re.sub(
        r"^\s*#\s*(?:include|pragma|if|ifdef|ifndef|elif|else|endif)\b[^\n]*", "", source, flags=re.MULTILINE
    )
    source = re.sub(r"^\s*#\s*define\s+\w+\s*$", "", source, flags=re.MULTILINE)
    # String-literal default arguments do not define executable code in a header.
    source = re.sub(r'=\s*"(?:[^"\\\n]|\\.)*"(?=\s*[,\)])', "= nullptr", source)
    if "#" in source or '"' in source or "'" in source or _MACRO_CALL.search(source):
        return False
    source = re.sub(r"\b(?:namespace|using)\s+\w+\s*=\s*[\w:<> ,]+;", "", source)
    source = re.sub(r"=\s*\{\s*\}(?=\s*[,\)])", "", source)
    # Default arguments and scalar member defaults do not introduce a body.
    for initializer in re.findall(r"=\s*([^,;)]+)", source):
        if not re.fullmatch(r"(?:nullptr|true|false|default|delete|std::nullopt|-?\d+)", initializer.strip()):
            return False
    scopes = 0
    fragment = ""
    for token in re.split(r"([{};])", source):
        if token == "{":
            # Reject every brace except namespace and class/struct/enum definitions.
            if not _SCOPE_HEAD.search(fragment):
                return False
            scopes += 1
            fragment = ""
        elif token == "}":
            scopes -= 1
            if scopes < 0:
                return False
            fragment = ""
        elif token == ";":
            fragment = ""
        else:
            fragment += token
    return scopes == 0


def run_git(root: Path, *arguments: str) -> str:
    """Run a Git command in the given checkout and return its standard output.

    Args:
        root: Working directory for Git.
        *arguments: Git subcommand and arguments, passed without shell interpretation.

    Returns:
        Standard output decoded as UTF-8, preserving undecodable filename bytes with surrogate escapes.

    Raises:
        OSError: If Git cannot start or the working directory is inaccessible.
        subprocess.CalledProcessError: If Git exits unsuccessfully; stderr is retained on the exception.

    Example:

    .. code-block:: python

        print(run_git(Path.cwd(), "rev-parse", "HEAD").strip())
    """
    result = subprocess.run(["git", *arguments], cwd=root, capture_output=True, check=True)
    return result.stdout.decode("utf-8", errors="surrogateescape")


def resolve_commit(root: Path, revision: str) -> str:
    """Resolve a revision to a commit before using it in diff arguments.

    Args:
        root: Repository checkout containing the revision.
        revision: Git revision naming a commit, such as a branch, tag, or SHA.

    Returns:
        Full commit object ID without trailing whitespace.

    Raises:
        OSError: If Git cannot start in the checkout.
        subprocess.CalledProcessError: If the revision cannot be resolved to a commit.

    Example:

    .. code-block:: python

        print(resolve_commit(Path.cwd(), "HEAD"))
    """
    return run_git(root, "rev-parse", "--verify", "--end-of-options", f"{revision}^{{commit}}").strip()


def source_language(filename: str) -> str | None:
    """Identify the coverage language for a source path within the library scope.

    Args:
        filename: Repository-relative source filename.

    Returns:
        ``python`` or ``native`` for eligible library sources, or None for excluded paths.
        Tests, tooling, applications, and unsupported file suffixes are excluded.

    Example:

    .. code-block:: python

        print(source_language("source/libraries/isaacsim/common/demo/python/demo.py"))
        # python
    """
    path = Path(filename)
    if path.parts[:2] != ("source", "libraries") or len(path.parts) < 4:
        return None
    if path.parts[2] not in {"isaacsim", "isaacsim_deprecated"} or {"tests", "testing", "tools"}.intersection(
        path.parts
    ):
        return None
    if path.suffix == ".py":
        return "python"
    if path.parts[2] == "isaacsim" and path.suffix in NATIVE_SUFFIXES:
        return "native"
    return None


def changed_lines(root: Path, base: str, head: str) -> dict[str, set[int]]:
    """Find added or modified library lines between two source snapshots.

    Same-scope renames contribute only edited lines. Moves from excluded paths into the library
    scope contribute every destination line. Deleted files and moves outside the scope are omitted.

    Args:
        root: Repository checkout containing both commits.
        base: Resolved base commit ID.
        head: Resolved tested commit ID.

    Returns:
        Destination filenames mapped to sets of one-based line numbers at the tested commit.
        These include non-executable lines; intersect them with coverage measurements before counting.

    Raises:
        OSError: If Git cannot start in the checkout.
        subprocess.CalledProcessError: If either snapshot or a source blob cannot be read.

    Example:

    .. code-block:: python

        root = Path.cwd()
        print(changed_lines(root, resolve_commit(root, "HEAD~1"), resolve_commit(root, "HEAD")))
    """
    arguments = ("--no-ext-diff", "--no-textconv", "--no-color")
    names = iter(
        run_git(root, "diff", *arguments, "--name-status", "-z", "--find-renames", base, head, "--").split("\0")
    )
    changed = {}
    for status in names:
        if not status:
            continue
        before = after = next(names)
        if status.startswith(("R", "C")):
            after = next(names)
        before_language = source_language(before)
        after_language = source_language(after)
        if status == "D" or not after_language:
            continue
        if status == "A" or (status.startswith(("R", "C")) and not before_language):
            lines = set(range(1, len(run_git(root, "show", f"{head}:{after}").splitlines()) + 1))
        else:
            diff = run_git(root, "diff", *arguments, "--unified=0", f"{base}:{before}", f"{head}:{after}", "--")
            lines = set()
            for match in re.finditer(r"^@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@", diff, re.MULTILINE):
                start = int(match[1])
                lines.update(range(start, start + int(match[2] or "1")))
        if lines:
            changed[after] = lines
    return changed


def read_measurements(root: Path, output: Path) -> dict[str, tuple[set[int], set[int]]]:
    """Read executable and covered line sets from the existing Python and native reports.

    Args:
        root: Absolute repository root used to normalize source filenames.
        output: Report directory containing ``python/coverage.json`` and ``native/coverage.json``.

    Returns:
        Repository-relative filenames mapped to pairs of executable and covered line sets.
        Line numbers are one-based. Excluded sources and non-code or excluded lines are omitted.

    Raises:
        OSError: If either report cannot be read.
        ValueError: If report JSON is invalid or a source filename is outside the checkout.
        KeyError: If a required report field is missing.

    Example:

    .. code-block:: python

        root = Path.cwd()
        print(sorted(read_measurements(root, root / "_build" / "ci" / "coverage")))
    """
    measurements = {}

    def store(filename: str, executable: set[int], covered: set[int]) -> None:
        """Merge measurements under a normalized repository filename.

        Args:
            filename: Absolute or repository-relative report filename.
            executable: Executable line numbers after exclusions.
            covered: Executed line numbers after exclusions.

        Raises:
            ValueError: If the filename is outside the checkout.
        """
        path = Path(filename)
        if path.is_absolute():
            path = path.relative_to(root)
        if ".." in path.parts:
            raise ValueError(f"Coverage filename escapes the checkout: {filename}")
        name = path.as_posix()
        if source_language(name):
            previous_executable, previous_covered = measurements.get(name, (set(), set()))
            measurements[name] = (previous_executable | executable, previous_covered | covered)

    python = json.loads((output / "python/coverage.json").read_text(encoding="utf-8"))
    for filename, entry in python["files"].items():
        excluded = set(entry["excluded_lines"])
        covered = set(entry["executed_lines"]) - excluded
        store(filename, (covered | set(entry["missing_lines"])) - excluded, covered)
    native = json.loads((output / "native/coverage.json").read_text(encoding="utf-8"))
    for entry in native["files"]:
        lines = [line for line in entry["lines"] if not line.get("gcovr/excluded") and not line.get("noncode")]
        store(
            entry["file"],
            {line["line_number"] for line in lines},
            {line["line_number"] for line in lines if line["count"] > 0},
        )
    return measurements


def build_report(root: Path, output: Path, env: dict[str, str], base: str | None = None) -> dict:
    """Intersect the MR diff with coverage for exactly the tested commit.

    Args:
        root: Repository checkout at the tested commit.
        output: Directory containing the existing summary and language reports.
        env: CI environment; detached MR pipelines supply the diff base SHA.
        base: Optional local comparison ref, resolved to its merge base with HEAD.

    Returns:
        Counts and provenance, or an explicit reason why a percentage is unavailable.
        A missing report, failed test, or unmeasured source never becomes a passing percentage.

    Example:

    .. code-block:: python

        root = Path.cwd()
        report = build_report(root, root / "_build" / "ci" / "coverage", {}, base="develop")
        print(report["status"], report["percent"])
    """  # noqa: DOC501
    report = {
        "schema_version": 1,
        "status": "not_applicable",
        "reason": "Not an MR pipeline; use --base for a local comparison.",
        "base_commit": None,
        "commit": None,
        "covered": 0,
        "total": 0,
        "percent": None,
        "files": [],
        "unmeasured_files": [],
    }
    if base is None and not env.get("CI_MERGE_REQUEST_IID"):
        return report
    report.update(status="unavailable", reason="")
    try:
        head = resolve_commit(root, "HEAD")
        report["commit"] = head
        if env.get("CI_COMMIT_SHA", head) != head:
            raise ValueError("The checkout does not match the pipeline commit.")
        if env.get("CI_MERGE_REQUEST_EVENT_TYPE", "detached") != "detached":
            raise ValueError(
                "Merged-result and merge-train pipelines need source-line mapping; MR coverage is unavailable."
            )
        if base is not None:
            base = run_git(root, "merge-base", resolve_commit(root, base), head).strip()
        else:
            base = env.get("CI_MERGE_REQUEST_DIFF_BASE_SHA")
            if not base:
                raise ValueError("CI_MERGE_REQUEST_DIFF_BASE_SHA is missing.")
            base = resolve_commit(root, base)
        report["base_commit"] = base
        run_git(root, "merge-base", "--is-ancestor", base, head)
        summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
        if summary["commit"] != head:
            raise ValueError("Coverage reports belong to a different commit; regenerate them at HEAD.")
        measurements = read_measurements(root, output)
        for filename, changed in sorted(changed_lines(root, base, head).items()):
            if filename not in measurements:
                if Path(filename).suffix in HEADER_SUFFIXES and declaration_only_header(
                    run_git(root, "show", f"{head}:{filename}")
                ):
                    continue
                report["unmeasured_files"].append(filename)
                continue
            executable, covered = measurements[filename]
            total = changed & executable
            hits = total & covered
            if total:
                report["files"].append(
                    {
                        "file": filename,
                        "language": source_language(filename),
                        "covered": len(hits),
                        "total": len(total),
                        "uncovered_lines": sorted(total - hits),
                    }
                )
                report["covered"] += len(hits)
                report["total"] += len(total)
        if report["unmeasured_files"]:
            report["reason"] = "Some changed library source files have no coverage measurements; counts are incomplete."
        elif not summary["tests_passed"]:
            report.update(status="partial", reason="Tests did not all pass; measured counts may be incomplete.")
        elif not report["total"]:
            report.update(status="not_applicable", reason="No changed executable library lines were measured.")
        else:
            report.update(status="available", percent=round(100 * report["covered"] / report["total"], 2))
    except (OSError, subprocess.CalledProcessError, ValueError, KeyError) as error:
        report["reason"] = f"Cannot calculate MR coverage: {error}"
    return report


def write_report(report: dict, output: Path) -> None:
    """Write MR coverage artifacts and print a summary without changing total coverage.

    Create the output directory as needed and replace ``mr-coverage.json``, ``mr-coverage.txt``, and
    ``mr-coverage.md``. Unavailable percentages are omitted from the metrics file.

    Args:
        report: Result from :func:`build_report`.
        output: Destination directory for the JSON, GitLab metrics, and Markdown reports.

    Raises:
        OSError: If the directory or report files cannot be written.
        KeyError: If a required report field is missing.

    Example:

    .. code-block:: python

        root = Path.cwd()
        output = root / "_build" / "ci" / "coverage"
        write_report(build_report(root, output, {}, base="develop"), output)
    """
    output.mkdir(parents=True, exist_ok=True)
    available = report["status"] == "available"
    result = (
        f"{report['percent']:.2f}% ({report['covered']}/{report['total']} changed executable lines covered)"
        if available
        else f"N/A — {report['reason']}"
    )
    print(f"MR COVERAGE: {result}")
    for filename in report["unmeasured_files"]:
        print(f"Changed source without coverage measurements: {json.dumps(filename)}")
    (output / "mr-coverage.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    metrics = [f"mr_coverage_available {'Yes' if available else 'No'}"]
    if available:
        metrics.extend(
            [
                f"mr_coverage_percent {report['percent']:.2f}",
                f"mr_covered_lines {report['covered']}",
                f"mr_executable_lines {report['total']}",
            ]
        )
    (output / "mr-coverage.txt").write_text("\n".join([*metrics, "# EOF", ""]), encoding="utf-8")
    lines = [
        "# MR Coverage",
        "",
        result,
        "",
        "Covered added/modified executable library lines / measured added/modified executable library lines.",
        "Python and C/C++ counts are combined. Tests, tools, applications, documentation, and removed lines are excluded.",
        "Native coverage only describes compiled code; unbuilt code and uninstantiated templates can be absent.",
        "This is informational, with no merge-blocking threshold. It is separate from overall library coverage.",
        "",
        f"Status: {report['status']}",
        f"Base: `{report['base_commit']}`; tested commit: `{report['commit']}`",
    ]
    if report["files"]:
        lines += ["", "| File | Covered / changed executable lines | Uncovered lines |", "| --- | --- | --- |"]
        for entry in report["files"]:
            filename = entry["file"].replace("|", "\\|").replace("`", "&#96;").replace("\n", "&#10;")
            missing = ", ".join(map(str, entry["uncovered_lines"])) or "—"
            lines.append(f"| {filename} | {entry['covered']} / {entry['total']} | {missing} |")
    if report["unmeasured_files"]:
        lines += ["", "Changed sources without measurements (no percentage published):", ""]
        lines += [f"- {json.dumps(filename)}" for filename in report["unmeasured_files"]]
    (output / "mr-coverage.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    """Parse command-line arguments and generate informational MR coverage artifacts.

    Accept ``--root``, ``--coverage-dir``, and an optional ``--base`` comparison ref through ``sys.argv``.
    Without an explicit base, use the GitLab MR environment to select the comparison.

    Returns:
        Zero after writing the artifacts, including when coverage is unavailable or not applicable.

    Raises:
        OSError: If report artifacts cannot be written.
        SystemExit: If command-line parsing exits for help or invalid arguments.

    Example:

    .. code-block:: python

        raise SystemExit(main())
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--coverage-dir", type=Path, help="Defaults to <root>/_build/ci/coverage")
    parser.add_argument("--base", help="Local comparison ref; use its merge base with HEAD")
    args = parser.parse_args()
    root = args.root.resolve()
    output = args.coverage_dir or root / COVERAGE_DIRECTORY
    write_report(build_report(root, output, os.environ, args.base), output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
