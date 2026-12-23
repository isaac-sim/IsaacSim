# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run clang-tidy with real library and example compilation commands."""

from __future__ import annotations

import json
import os
import re
import shlex
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from source_scope import is_excluded_path

ROOT = Path(__file__).resolve().parents[2]
SOURCES = {".c", ".cc", ".cpp", ".cxx"}
HEADERS = {".h", ".hh", ".hpp", ".hxx", ".inl", ".tpp"}
CPP_SUFFIXES = SOURCES | HEADERS
# Tests patch this flag; patching os.name makes pathlib build Windows paths on Python 3.11.
_IS_WINDOWS = os.name == "nt"

# Sources that no Linux library build compiles, mapped to a compiled source whose command they borrow.
BORROWED_COMMANDS = {
    # Windows replaces EglHeadless.c with this file in the same OpenGL renderer target, which has the SDL3 headers on
    # every platform.
    "source/libraries/isaacsim/rendering/lite/gl/src/details/gl/SdlHeadless.c": (
        "source/libraries/isaacsim/rendering/lite/gl/src/details/gl/EglHeadless.c"
    ),
    # Coverage builds compile this file with -std=c++17 and only the C++ standard library.
    "source/libraries/testing/coverage/GcovExit.cpp": "source/libraries/isaacsim/common/string/src/String.cpp",
}


def database_paths(explicit: list[Path], configuration: str) -> list[Path]:
    """Locate explicit databases or the standard library and example outputs.

    Args:
        explicit: Database files or build directories supplied by the caller.
        configuration: Build configuration to discover automatically.

    Returns:
        Existing compilation database paths.

    Raises:
        ValueError: An explicitly requested database is missing.
    """
    if explicit:
        paths = [path / "compile_commands.json" if path.is_dir() else path for path in explicit]
        for path in paths:
            if not path.is_file():
                raise ValueError(f"Compilation database not found: {path}")
        return paths
    library = ROOT / "_build" / f"isaacsim-libraries-{configuration.lower()}" / "compile_commands.json"
    paths = [library] if library.is_file() else []
    for path in sorted((ROOT / "_build" / "examples").glob("*/compile_commands.json")):
        cache = path.parent / "CMakeCache.txt"
        if cache.is_file() and f"CMAKE_BUILD_TYPE:STRING={configuration}" in cache.read_text():
            paths.append(path)
    return paths


def remap_databases(databases: list[Path], remaps: list[tuple[Path, Path]], scratch: Path) -> list[Path]:
    """Point databases built from copied sources back at the original sources.

    The examples test builds byte-identical copies of ``source/examples``. Rewriting the copy's
    prefix in each entry makes clang-tidy check, filter, and report the checkout's files instead.

    Args:
        databases: Compilation databases to rewrite.
        remaps: ``(copy, original)`` directory pairs.
        scratch: Private directory for the rewritten databases; it must outlive the clang-tidy runs.

    Returns:
        Rewritten database paths, in the same order.

    Raises:
        ValueError: On Windows, where commands are not POSIX-quoted, if a database does not contain a
            JSON array, or if a copy matches no entry.
    """
    if _IS_WINDOWS:
        raise ValueError("--remap-source is not supported on Windows")
    # Match a copy by its spelled and its resolved path; the longest prefix wins, so remaps are order-independent.
    absolute_prefixes = {
        (spelling.as_posix() + "/", original.resolve().as_posix() + "/", copy)
        for copy, original in remaps
        for spelling in (copy.absolute(), copy.resolve())
    }
    matched: set[Path] = set()

    def prefixes_for(directory: Path) -> list[tuple[str, str, Path]]:
        # Arguments relative to the entry directory reach the copy through "..", so match that spelling too.
        relative = set()
        for spelling, original_prefix, copy in absolute_prefixes:
            prefix = Path(os.path.relpath(spelling, directory)).as_posix()
            if any(part != ".." for part in prefix.split("/")):
                relative.add((prefix + "/", original_prefix, copy))
        return sorted(absolute_prefixes | relative, key=lambda prefix: len(prefix[0]), reverse=True)

    def rewrite(text: str, prefixes: list[tuple[str, str, Path]]) -> str:
        for copy_prefix, original_prefix, copy in prefixes:
            if copy_prefix in text:
                matched.add(copy)
                return text.replace(copy_prefix, original_prefix)
        return text

    rewritten = []
    for index, database in enumerate(databases):
        entries = json.loads(database.read_text())
        if not isinstance(entries, list):
            raise ValueError(f"Compilation database must contain a JSON array: {database}")
        for entry in entries:
            # The rewritten database lives elsewhere, so relative directories must become absolute.
            directory = database.parent.resolve() / entry["directory"]
            entry["directory"] = directory.as_posix()
            prefixes = prefixes_for(directory)
            entry["file"] = rewrite(Path(os.path.normpath(directory / entry["file"])).as_posix(), prefixes)
            arguments = entry.pop("arguments", None) or shlex.split(entry.pop("command", ""))
            entry["arguments"] = [rewrite(argument, prefixes) for argument in arguments]
        path = scratch / f"remapped-{index}" / "compile_commands.json"
        path.parent.mkdir(parents=True)
        path.write_text(json.dumps(entries, indent=2) + "\n")
        rewritten.append(path)
    unmatched = sorted({copy for _, _, copy in absolute_prefixes} - matched)
    if unmatched:
        raise ValueError("--remap-source matched no compilation database entry: " + ", ".join(map(str, unmatched)))
    return rewritten


def select_commands(paths: list[Path], databases: list[Path], *, scratch: Path) -> list[tuple[Path, Path]]:
    """Select translation units and reject explicit sources absent from the databases.

    A selected source listed in ``BORROWED_COMMANDS`` that no database compiles is checked with its
    reference source's command, written to a database under ``scratch``.

    Args:
        paths: Requested sources, headers, or source directories.
        databases: Compilation databases to search.
        scratch: Private directory for borrowed databases; it must outlive the clang-tidy runs.

    Returns:
        Source and database pairs to pass to clang-tidy.

    Raises:
        ValueError: A database is stale, does not cover the requested sources, or a selected
            ``BORROWED_COMMANDS`` path no longer exists.
    """
    sources = {path.resolve() for path in paths if path.suffix in SOURCES and path.is_file()}
    headers = {path.resolve() for path in paths if path.suffix in HEADERS and path.is_file()}
    directories = [path.resolve() for path in paths if path.is_dir()]
    selected: set[tuple[Path, Path]] = set()
    found = set()
    compiled: dict[Path, tuple[dict, Path, Path]] = {}
    owned = [ROOT / "source/libraries", ROOT / "source/examples"]
    for database in databases:
        entries = json.loads(database.read_text())
        if not isinstance(entries, list):
            raise ValueError(f"Compilation database must contain a JSON array: {database}")
        for entry in entries:
            directory = Path(entry["directory"])
            if not directory.is_absolute():
                directory = database.parent / directory
            source = (directory / entry["file"]).resolve()
            if source.suffix not in SOURCES or _excluded(source):
                continue
            compiled.setdefault(source, (entry, directory, database.resolve()))
            in_scope = any(root in source.parents for root in directories)
            # Headers are analyzed in translation units, never using guessed flags.
            header_scope = headers and any(root in source.parents for root in owned + [h.parent for h in headers])
            if source in sources or in_scope or header_scope:
                if not source.is_file() or not directory.is_dir():
                    raise ValueError(f"Stale compilation database {database}: rebuild {source}")
                if not entry.get("command") and not entry.get("arguments"):
                    raise ValueError(f"Missing compilation command for {source} in {database}")
                found.add(source)
                selected.add((source, database.resolve()))
    borrowed = _borrow_commands(sources, directories, compiled, scratch)
    selected.update(borrowed)
    found.update(source for source, _ in borrowed)
    missing = sources - found
    if _IS_WINDOWS:
        # Borrowed commands describe Linux builds, so these sources are checked only on Linux.
        linux_only = {(ROOT / name).resolve() for name in BORROWED_COMMANDS} & missing
        for source in sorted(linux_only):
            print(f"Skipping {source}: no Windows build compiles it; it is checked on Linux.")
        missing -= linux_only
    if missing:
        raise ValueError("No compilation command for: " + ", ".join(str(path) for path in sorted(missing)))
    if not selected:
        raise ValueError(
            "No C/C++ translation units match the selection. Configure/build the selected libraries or examples first."
        )
    return sorted(selected)


def _excluded(source: Path) -> bool:
    """Return whether a compiled repository source lies in a directory that linting excludes.

    Args:
        source: Resolved path of a translation unit.

    Returns:
        True for a source under ``source/`` with an excluded directory in its path, such as vendored code that a library
        compiles with its own targets.
    """
    return source.is_relative_to(ROOT / "source") and is_excluded_path(source, ROOT)


def _borrow_commands(
    sources: set[Path],
    directories: list[Path],
    compiled: dict[Path, tuple[dict, Path, Path]],
    scratch: Path,
) -> set[tuple[Path, Path]]:
    """Check selected sources that no build compiles with their reference source's command.

    Args:
        sources: Explicitly requested sources.
        directories: Requested source directories.
        compiled: Compilation entry, entry directory, and database for each compiled source.
        scratch: Private directory for the borrowed databases.

    Returns:
        Source and borrowed database pairs to pass to clang-tidy.

    Raises:
        ValueError: A selected ``BORROWED_COMMANDS`` source or its reference no longer exists.
    """
    if _IS_WINDOWS:
        return set()
    borrowed: dict[Path, list[dict]] = {}
    for name, reference_name in BORROWED_COMMANDS.items():
        source, reference = (ROOT / name).resolve(), (ROOT / reference_name).resolve()
        if not (source in sources or any(root in source.parents for root in directories)):
            continue
        for path in (source, reference):
            if not path.is_file():
                raise ValueError(f"Update BORROWED_COMMANDS in {Path(__file__).name}: {path} does not exist")
        if source in compiled or reference not in compiled:
            continue
        entry, directory, database = compiled[reference]
        if not entry.get("command") and not entry.get("arguments"):
            raise ValueError(f"Missing compilation command for {reference} in {database}")
        arguments = entry.get("arguments") or shlex.split(entry["command"])
        arguments = [
            str(source) if (directory / argument).resolve() == reference else argument for argument in arguments
        ]
        borrowed.setdefault(database, []).append(
            {"directory": str(directory), "file": str(source), "arguments": arguments}
        )
    selected: set[tuple[Path, Path]] = set()
    for index, (_database, entries) in enumerate(sorted(borrowed.items())):
        path = scratch / str(index) / "compile_commands.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(entries, indent=2) + "\n")
        selected.update((Path(entry["file"]), path) for entry in entries)
    return selected


def default_jobs() -> int:
    """Count the CPUs available to this process.

    Returns:
        Usable CPUs, honoring affinity limits where the platform reports them.
    """
    if hasattr(os, "sched_getaffinity"):
        return max(1, len(os.sched_getaffinity(0)))
    return os.cpu_count() or 1


def _check(source: Path, command: list[str]) -> int:
    """Run clang-tidy on one translation unit and print its whole report at once.

    Args:
        source: Translation unit being checked.
        command: clang-tidy command line.

    Returns:
        The clang-tidy exit code.
    """
    # Buffer the report so concurrent translation units do not interleave. Diagnostics quote
    # source lines, so undecodable bytes are replaced rather than aborting the run.
    result = subprocess.run(
        command,
        cwd=ROOT,
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        encoding="utf-8",
        errors="replace",
    )
    print(f"clang-tidy: {source}\n{result.stdout}", end="", flush=True)
    return result.returncode


def run(
    paths: list[Path],
    databases: list[Path],
    configuration: str,
    *,
    fix: bool = False,
    jobs: int | None = None,
    remaps: list[tuple[Path, Path]] | None = None,
) -> int:
    """Run configured clang-tidy checks and fail on diagnostics or missing build inputs.

    Args:
        paths: Requested sources, headers, or source directories.
        databases: Explicit databases, or an empty list for automatic discovery.
        configuration: Build configuration used for automatic discovery.
        fix: Apply fixes offered by clang-tidy. Fixing always runs one translation unit at a time.
        jobs: Maximum concurrent clang-tidy processes, or None to use every available CPU.
        remaps: ``(copy, original)`` directory pairs for databases that compile copied sources.

    Returns:
        Zero on success, or one for diagnostics or invalid build inputs.

    Raises:
        ValueError: ``jobs`` is less than one.
    """
    if jobs is not None and jobs < 1:
        raise ValueError(f"jobs must be at least 1, got {jobs}")
    # Borrowed databases stay private to this run and outlive every clang-tidy process.
    with tempfile.TemporaryDirectory(prefix="clang-tidy-borrowed-") as scratch:
        return _run(paths, databases, configuration, fix=fix, jobs=jobs, scratch=Path(scratch), remaps=remaps or [])


def _run(
    paths: list[Path],
    databases: list[Path],
    configuration: str,
    *,
    fix: bool,
    jobs: int | None,
    scratch: Path,
    remaps: list[tuple[Path, Path]],
) -> int:
    """Select translation units and run clang-tidy on them.

    Args:
        paths: Requested sources, headers, or source directories.
        databases: Explicit databases, or an empty list for automatic discovery.
        configuration: Build configuration used for automatic discovery.
        fix: Apply fixes offered by clang-tidy.
        jobs: Maximum concurrent clang-tidy processes, or None to use every available CPU.
        scratch: Private directory for borrowed and remapped databases.
        remaps: ``(copy, original)`` directory pairs for databases that compile copied sources.

    Returns:
        Zero on success, or one for diagnostics or invalid build inputs.
    """
    try:
        database_files = database_paths(databases, configuration)
        if remaps:
            database_files = remap_databases(database_files, remaps, scratch)
        selected = select_commands(paths, database_files, scratch=scratch)
    except (ValueError, KeyError, OSError, TypeError) as error:
        print(
            f"C++ lint: {error}\nGenerate library commands with ./build.sh libraries -r --generate; "
            "build CMake examples with Ninja. Use --compile-commands PATH for other builds."
        )
        return 1
    executable = shutil.which("clang-tidy")
    if executable is None:
        print("clang-tidy is missing; run through lint_code.sh or lint_code.bat.")
        return 1
    config = ROOT / ".clang-tidy"
    if subprocess.run([executable, f"--config-file={config}", "--verify-config"], check=False).returncode:
        return 1
    headers = [path.resolve() for path in paths if path.suffix in HEADERS and path.is_file()]
    directories = [path.resolve() for path in paths if path.is_dir()]
    filters = [re.escape(path.as_posix()) + "/" for path in directories]
    filters.extend(re.escape(path.as_posix()) + "$" for path in headers)
    # An explicit source also checks headers in its library/example tree.
    if not filters:
        filters = [
            re.escape((ROOT / "source/libraries").as_posix()) + "/",
            re.escape((ROOT / "source/examples").as_posix()) + "/",
        ]
    header_filter = "^(" + "|".join(filters) + ")"
    if headers:
        print(f"Checking {len(headers)} header(s) through {len(selected)} configured translation units.")
    sources: list[Path] = []
    commands: list[list[str]] = []
    for source, database in selected:
        command = [
            executable,
            str(source),
            "-p",
            str(database.parent),
            f"--config-file={config}",
            f"--header-filter={header_filter}",
            "--warnings-as-errors=*",
        ]
        if headers and not directories:
            # A header change requires broad parsing, but diagnostics and fixes
            # should remain scoped to the explicitly selected files.
            command.append("--line-filter=" + json.dumps([{"name": path.resolve().as_posix()} for path in paths]))
        if fix:
            command.append("--fix")
        sources.append(source)
        commands.append(command)

    # Concurrent fixes could race on shared headers.
    workers = 1 if fix else (jobs or default_jobs())
    with ThreadPoolExecutor(max_workers=workers) as pool:
        codes = list(pool.map(_check, sources, commands))
    return int(any(codes))
