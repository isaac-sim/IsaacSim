# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Compile the inline C and C++ examples of the library documentation, one program per page.

A reader who copies a page's C or C++ blocks in order gets one program; ``page_code.build_program`` builds it.
``check`` validates the pages and ``cpp_doc_examples.toml`` without a compiler. ``compile`` also builds every
program against an installed developer environment and links it with the library the page documents, so wrong
includes, names, signatures, cross-block redeclarations and missing exports fail. Programs are not run.

Each program carries ``#line`` directives, so compiler and linker diagnostics name the page and its line. Blocks
that an ``include`` inserts are compiled in place; a block the extractor cannot read fails the check. Blocks that
``literalinclude`` a file are left to the file's owner, which builds it (``tests-examples`` for examples). A page's
configured ``targets`` must each be needed: ``compile`` also builds the program without each one, and fails if
that build succeeds.
"""

from __future__ import annotations

import argparse
import fnmatch
import importlib.util
import os
import re
import shutil
import subprocess
import sys
import tomllib
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath
from types import ModuleType
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from tools.isaacsim_libraries.docs.page_code import Block


def _load_page_code() -> ModuleType:
    """Import the page extractor beside this file, whether this file runs as a script or a module.

    Returns:
        The ``page_code`` module.

    Raises:
        ImportError: The extractor cannot be loaded.
    """
    path = Path(__file__).resolve().with_name("page_code.py")
    spec = importlib.util.spec_from_file_location("isaacsim_docs_page_code", path)
    if spec is None or spec.loader is None:
        raise ImportError(f"Cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


page_code = _load_page_code()

REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
CONFIG = Path(__file__).resolve().with_name("cpp_doc_examples.toml")
LANGUAGES = ("cpp", "c")
INLINE_KINDS = frozenset({"code-block", "code", "sourcecode", "fence"})
PAGE_SUFFIXES = frozenset({".rst", ".md"})
CONFIG_KEYS = frozenset(
    {
        "targets",
        "targets_reason",
        "preamble",
        "preamble_reason",
        "file_scope",
        "exclude",
        "skip",
        "milestone",
        "standalone",
    }
)
SELECTION_KEYS = frozenset({"match", "reason"})
SKIP_ALLOWED = (
    # Formatting and comment-layout pages: placeholder names, no library API.
    "docs/isaacsim_libraries/development/coding-standards/",
)
"""The only pages, or directories of pages, that ``skip`` may name."""
EXCLUDE_ALL_ALLOWED = (
    # The value codec example is in-tree only; the developer environment does not install its header.
    "source/libraries/isaacsim/protocol/ovsim/docs/api_cpp.rst",
)
"""Pages whose ``exclude`` entries may remove every block. Each block is still matched one by one, so a block
added later is compiled."""
GENERATED_INCLUDES = (
    "docs/isaacsim_libraries/_library_inventory.txt",
    "docs/isaacsim_libraries/_system_requirements.txt",
    "docs/isaacsim_libraries/benchmarks/_catalog.txt",
    "docs/isaacsim_libraries/tutorials/_index.txt",
    "docs/isaacsim_libraries/tutorials/_examples/*.txt",
)
"""Fragments that ``isaacsim_libraries.py`` writes during the docs build, as tables and lists without code.

They are not in the source tree, so a page's ``include`` of one is the only include that may not resolve.
"""
OWNER_MARKER = ".cpp-doc-examples-build-root"
"""File that marks a ``--build-root`` this command created, so it never replaces another directory."""
_TARGET = re.compile(r"^(isaacsim::[a-z0-9_]+(-[a-z0-9_]+)*|CUDA::\w+)$")
# Packages that provide the non-Isaac Sim targets a page may link.
EXTERNAL_PACKAGES = {"CUDA": "CUDAToolkit"}
_NATIVE_MODULE = re.compile(r"^\s*isaacsim_add_(header_)?module\(", re.MULTILINE)
_LINK_ERROR = re.compile(r"undefined reference|unresolved external|error LNK|ld returned")
_EXPORT = re.compile(r"add_library\((isaacsim::[\w-]+) ")
_DEFINE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*=")
_INCLUDE_NOT_FOUND = "include not found: "
# Debug information lets the linker cite the page line of an undefined reference; GNU ld 2.42 names the generated
# source instead of the #line file when the line table is DWARF 5. Narrowing and discarded [[nodiscard]] results
# are errors because a reader's compiler may reject or warn on them.
_COMPILE_OPTIONS = (
    "$<$<COMPILE_LANG_AND_ID:C,GNU,Clang,AppleClang>:-gdwarf-4;-Werror=unused-result>",
    "$<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>:-gdwarf-4;-Werror=narrowing;-Werror=unused-result>",
    "$<$<COMPILE_LANG_AND_ID:CXX,MSVC>:/we4834>",
)
# The library build links with --gc-sections, which would drop an uncalled file_scope helper together with its
# unresolved references; keep every definition a page shows in the link check.
_LINK_OPTIONS = (
    "$<$<LINK_LANG_AND_ID:CXX,GNU,Clang>:LINKER:--no-gc-sections>",
    "$<$<LINK_LANG_AND_ID:C,GNU,Clang>:LINKER:--no-gc-sections>",
)


@dataclass
class Program:
    """One page's program in one language."""

    page: str
    language: str
    name: str
    source: str = ""
    targets: list[str] = field(default_factory=list)
    extra_targets: list[str] = field(default_factory=list)
    """The targets to probe for redundancy on the whole page."""
    variant: str = ""
    """Additional build to report separately from the complete page."""


@dataclass
class Executable:
    """One executable of a generated project: a program linked with a set of targets."""

    name: str
    program: Program
    targets: list[str]
    dropped: str = ""
    """The configured target this executable leaves out, to show that the program needs it."""


def _in_scope(relative: PurePosixPath) -> bool:
    """Return whether a repository path is a documentation page this check covers."""
    if relative.suffix not in PAGE_SUFFIXES or "snippets" in relative.parts:
        return False
    if relative.parts[:2] == ("docs", "isaacsim_libraries"):
        return True
    return relative.parts[:2] == ("source", "libraries") and "docs" in relative.parts[2:-1]


def _relative(path: Path, root: Path) -> str:
    """Return ``path`` relative to ``root`` in POSIX form when it is inside it, else as given."""
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:
        return path.as_posix()


def _generated(block: Block, root: Path, document: Path) -> bool:
    """Return whether ``block`` reports an include of a fragment the docs build generates."""
    if block.kind != "include" or not block.error.startswith(_INCLUDE_NOT_FOUND):
        return False
    target = page_code._resolve_include(document, block.error.removeprefix(_INCLUDE_NOT_FOUND))
    return any(fnmatch.fnmatchcase(_relative(target, root), pattern) for pattern in GENERATED_INCLUDES)


def discover(root: Path = REPOSITORY_ROOT) -> dict[str, list[Block]]:
    """Return the inline C and C++ blocks of every page in scope, keyed by repository-relative page path.

    Blocks that an ``include`` inserts are part of the page, as the reader sees them. Blocks the extractor could
    not read are returned with ``error`` set when they may hold C or C++: their language is C or C++ or unknown,
    such as an include that does not resolve. Only includes of :data:`GENERATED_INCLUDES` are left out.

    Args:
        root: Repository root.

    Returns:
        Pages with at least one such block, in path order.
    """
    pages = {}
    candidates = {
        path
        for suffix in PAGE_SUFFIXES
        for pattern in (f"source/libraries/**/docs/**/*{suffix}", f"docs/isaacsim_libraries/**/*{suffix}")
        for path in root.glob(pattern)
    }
    for path in sorted(candidates):
        relative = PurePosixPath(path.relative_to(root).as_posix())
        if not path.is_file() or not _in_scope(relative):
            continue
        blocks = [
            block
            for block in page_code.parse_page(path)
            if (block.kind in INLINE_KINDS or block.kind == "include")
            and (block.language in LANGUAGES or (block.error and not block.language))
            and not _generated(block, root, path)
        ]
        if blocks:
            pages[str(relative)] = blocks
    return pages


def module_target(page: str, root: Path = REPOSITORY_ROOT) -> str | None:
    """Return the CMake target of the module whose ``docs`` directory holds ``page``, if it is a module.

    Args:
        page: Repository-relative page path.
        root: Repository root.

    Returns:
        ``isaacsim::<group>-<module>`` for ``source/libraries/isaacsim/<group>/<module>/docs/...``, or None when the
        directory declares no native module (``isaacsim_add_module`` or ``isaacsim_add_header_module``).
    """
    parts = PurePosixPath(page).parts
    if parts[:3] != ("source", "libraries", "isaacsim") or "docs" not in parts[3:-1]:
        return None
    module = parts[3 : parts.index("docs", 3)]
    cmake = root.joinpath(*parts[: parts.index("docs", 3)], "CMakeLists.txt")
    if not module or not cmake.exists() or not _NATIVE_MODULE.search(page_code._read_text(cmake)):
        return None
    return "isaacsim::" + "-".join(module)


def _selection(page: str, key: str, entries: object, blocks: list[Block], errors: list[str]) -> dict[int, str]:
    """Resolve block selectors to indices and reasons, reporting stale or invalid entries."""
    if not isinstance(entries, list):
        errors.append(f"{page}: {key} must be a list of {{match, reason}} tables")
        return {}
    chosen = {}
    for entry in entries:
        if (
            not isinstance(entry, dict)
            or set(entry) != SELECTION_KEYS
            or not all(isinstance(entry[name], str) and entry[name].strip() for name in SELECTION_KEYS)
        ):
            errors.append(f"{page}: each {key} entry needs a non-empty match and reason, and nothing else: {entry}")
            continue
        hits = [index for index, block in enumerate(blocks) if entry["match"] in block.text]
        if len(hits) != 1:
            lines = ", ".join(str(blocks[index].line) for index in hits) or "none"
            errors.append(f"{page}: {key} match {entry['match']!r} must hit exactly one block (hits: {lines})")
            continue
        if hits[0] in chosen:
            errors.append(f"{page}: duplicate {key} selection at line {blocks[hits[0]].line}")
        chosen[hits[0]] = entry["reason"]
    return chosen


def plan(
    root: Path = REPOSITORY_ROOT, config: dict[str, dict] | None = None, *, inventory: list[str] | None = None
) -> tuple[list[Program], dict[str, str], list[str]]:
    """Build every page's program and validate the configuration.

    Args:
        root: Repository root.
        config: Parsed ``cpp_doc_examples.toml``; read from disk when not given.
        inventory: Optional list to append dispositions for blocks on pages with extra builds.

    Returns:
        The programs, the skipped pages with their reasons, and the errors. Any error fails the check.
    """
    if config is None:
        try:
            config = tomllib.loads(page_code._read_text(CONFIG))
        except tomllib.TOMLDecodeError as error:
            return [], {}, [f"{CONFIG}: {error}"]
    discovered = discover(root)
    errors, programs, skipped, names = [], [], {}, set()
    pages = {}
    for page, found in discovered.items():
        for block in found:
            if block.error:
                errors.append(f"{page}: {_relative(block.page, root)}:{block.line}: {block.error}")
        if blocks := [block for block in found if not block.error]:
            pages[page] = blocks
    for page in config:
        if page not in pages:
            errors.append(f"{page}: configured, but not a page in scope with inline C or C++ blocks")
    for page, blocks in pages.items():
        settings = config.get(page, {})
        if not isinstance(settings, dict):
            errors.append(f"{page}: expected a table of page settings")
            continue
        unknown = sorted(set(settings) - CONFIG_KEYS)
        if unknown:
            errors.append(f"{page}: unknown keys {unknown}")
        for key in ("targets", "preamble"):
            reason = settings.get(f"{key}_reason")
            if key in settings and (not isinstance(reason, str) or not reason.strip()):
                errors.append(f"{page}: {key} needs a non-empty {key}_reason")
            if f"{key}_reason" in settings and key not in settings:
                errors.append(f"{page}: {key}_reason without {key}")
        if "skip" in settings:
            if not page.startswith(SKIP_ALLOWED):
                errors.append(f"{page}: skip is only for the pages in SKIP_ALLOWED; compile the page instead")
            elif not isinstance(settings["skip"], str) or not settings["skip"].strip():
                errors.append(f"{page}: skip needs a reason")
            elif len(settings) > 1:
                errors.append(f"{page}: a skipped page takes no other keys")
            else:
                skipped[page] = settings["skip"]
            continue
        file_scope = _selection(page, "file_scope", settings.get("file_scope", []), blocks, errors)
        exclude = _selection(page, "exclude", settings.get("exclude", []), blocks, errors)
        milestones = _selection(page, "milestone", settings.get("milestone", []), blocks, errors)
        standalone = _selection(page, "standalone", settings.get("standalone", []), blocks, errors)
        if milestones.keys() & standalone.keys() or exclude.keys() & (milestones.keys() | standalone.keys()):
            errors.append(f"{page}: milestone, standalone and exclude must select distinct blocks")
        if file_scope.keys() & exclude.keys():
            errors.append(f"{page}: a block is both file_scope and exclude")
        targets = settings.get("targets", [])
        if not isinstance(targets, list) or not all(isinstance(t, str) and _TARGET.match(t) for t in targets):
            errors.append(f"{page}: targets must be a list of isaacsim::<name> or CUDA::<name> targets")
            targets = []
        own = module_target(page, root)
        if own is None and not targets:
            errors.append(f"{page}: not in a module's docs directory; name its targets, or skip it with a reason")
        if own in targets:
            errors.append(f"{page}: targets names {own}, which the page links already")
        preamble = settings.get("preamble", "")
        if not isinstance(preamble, str):
            errors.append(f"{page}: preamble must be a string")
            continue
        if preamble and len({block.language for block in blocks}) > 1:
            errors.append(f"{page}: a preamble is C or C++, so it cannot serve a page with blocks in both")
        excluded = {id(blocks[i]) for i in exclude}
        stem = "-".join(PurePosixPath(page).with_suffix("").parts[2:]).replace("isaacsim-", "", 1)
        for language in LANGUAGES:
            selected = [block for block in blocks if block.language == language]
            if not selected:
                continue
            if all(id(block) in excluded for block in selected):
                if page in EXCLUDE_ALL_ALLOWED:
                    skipped[page] = f"every {language} block is excluded: " + "; ".join(
                        entry["reason"] for entry in settings["exclude"]
                    )
                    continue
                errors.append(f"{page}: exclude removes every {language} block, so nothing would be compiled")
                continue
            index = {id(block): number for number, block in enumerate(selected)}
            variants: list[tuple[str, int | None]] = [("", None)]
            for number, block in enumerate(blocks):
                if id(block) not in index:
                    continue
                mode, reason = "whole page", "no separate build requested"
                if number in milestones:
                    mode, reason = "milestone", milestones[number]
                elif number in standalone:
                    mode, reason = "standalone", standalone[number]
                elif number in exclude:
                    mode, reason = "excluded", exclude[number]
                if number in milestones or number in standalone:
                    variants.append((mode, index[id(block)]))
                if inventory is not None and (milestones or standalone):
                    inventory.append(f"{_relative(block.page, root)}:{block.line}: {mode} ({reason})")

            for mode, through in variants:
                variant = f"{mode}-{through + 1}" if through is not None else ""
                name = re.sub(r"[^A-Za-z0-9_-]", "_", f"{stem}-{language}")
                if variant:
                    name += f"--{variant}"
                while name in names:
                    name += "_"
                names.add(name)
                program = Program(
                    page,
                    language,
                    name,
                    targets=sorted({*([own] if own else []), *targets}),
                    extra_targets=[] if variant else sorted(set(targets) - {own}),
                    variant=variant,
                )
                # Distinguish diagnostics for different builds of the same page, including included fragments.
                source_blocks = selected
                if variant:
                    source_blocks = [b._replace(page=b.page.with_name(f"{b.page.name} [{name}]")) for b in selected]
                omitted = {index[id(blocks[i])] for i in exclude if id(blocks[i]) in index}
                if mode == "standalone":
                    omitted = {i for i in range(len(selected)) if i != through}
                try:
                    program.source = page_code.build_program(
                        source_blocks,
                        language,
                        preamble="" if mode == "standalone" else preamble,
                        file_scope={index[id(blocks[i])] for i in file_scope if id(blocks[i]) in index},
                        exclude=omitted,
                        through=through,
                        line_directives=True,
                        root=root,
                        preamble_name=f"{page} [preamble]",
                    )
                except ValueError as error:
                    errors.append(f"{page} {variant}: {error}")
                    continue
                if not page_code.defines_main(program.source):
                    # A file-scope-only program still needs an entry point to link.
                    program.source += "\nint main()\n{\n    return 0;\n}\n"
                programs.append(program)
    return programs, skipped, errors


def _exports(developer_environment: Path) -> dict[str, str]:
    """Map each exported ``isaacsim::`` target to the CMake package that exports it."""
    exports: dict[str, str] = {}
    for targets_file in sorted((developer_environment / "lib" / "cmake").glob("*/*Targets.cmake")):
        for target in _EXPORT.findall(page_code._read_text(targets_file)):
            exports[target] = targets_file.parent.name
    return exports


def _write_project(directory: Path, executables: list[Executable], exports: dict[str, str]) -> None:
    """Write one source per executable and a CMake project that builds each with its targets."""
    packages = sorted(
        {
            EXTERNAL_PACKAGES.get(target.split("::")[0]) or exports[target]
            for executable in executables
            for target in executable.targets
        }
    )
    lines = [
        "cmake_minimum_required(VERSION 3.24)",
        "project(isaacsim_doc_examples LANGUAGES C CXX)",
        'set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")',
        "foreach(configuration DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)",
        '    set("CMAKE_RUNTIME_OUTPUT_DIRECTORY_${configuration}" "${CMAKE_BINARY_DIR}/bin")',
        "endforeach()",
        "add_compile_options(" + " ".join(f'"{option}"' for option in _COMPILE_OPTIONS) + ")",
        "add_link_options(" + " ".join(f'"{option}"' for option in _LINK_OPTIONS) + ")",
        *(
            (
                f"find_package({package} REQUIRED)"
                if package in EXTERNAL_PACKAGES.values()
                else f"find_package({package} CONFIG REQUIRED)"
            )
            for package in packages
        ),
    ]
    for executable in executables:
        name, program = executable.name, executable.program
        source = f"{name}.{program.language}"
        (directory / source).write_text(program.source, encoding="utf-8")
        standard = "cxx_std_17" if program.language == "cpp" else "c_std_11"
        lines += [
            f"add_executable({name} {source})",
            f"target_compile_features({name} PRIVATE {standard})",
            f"set_target_properties({name} PROPERTIES CXX_EXTENSIONS OFF C_EXTENSIONS OFF)",
            f"target_link_libraries({name} PRIVATE {' '.join(executable.targets)})",
        ]
    (directory / "CMakeLists.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _prepare_build_root(build_root: Path) -> str | None:
    """Empty a build root this command owns, or create one; return why it cannot, if it cannot.

    A directory is owned when it holds :data:`OWNER_MARKER`. A symbolic link or another non-empty directory is
    refused, so a wrong ``--build-root`` never deletes another tree.
    """
    if build_root.is_symlink():
        return f"--build-root {build_root} is a symbolic link; pass the directory it names"
    if build_root.exists():
        if not build_root.is_dir():
            return f"--build-root {build_root} is not a directory"
        if any(build_root.iterdir()):
            if not (build_root / OWNER_MARKER).is_file():
                return f"--build-root {build_root} is not empty and was not created by this command; remove it"
            shutil.rmtree(build_root)
    build_root.mkdir(parents=True, exist_ok=True)
    (build_root / OWNER_MARKER).write_text("Created by cpp_doc_examples.py compile; replaced on each run.\n")
    return None


def _citations(output: str, program: Program) -> list[str]:
    """Return the build output lines that name ``program``'s page, or report a link error of its executable."""
    # Variant labels also identify diagnostics from included fragments with their own source paths.
    if program.variant:
        page = re.compile(rf" \[{re.escape(program.name)}\]:\d+")
    else:
        page = re.compile(rf"(^|[\s/\\]){re.escape(program.page)}:\d+")
    name = re.compile(rf"(?<![\w-]){re.escape(program.name)}(?![\w-])")
    return [
        line for line in output.splitlines() if page.search(line) or (name.search(line) and _LINK_ERROR.search(line))
    ]


def _build_project(
    arguments: argparse.Namespace, directory: Path, executables: list[Executable], exports: dict[str, str]
) -> tuple[str | None, str]:
    """Configure and build one generated project; return the configure failure, if any, and the build output."""
    source_dir, binary_dir = directory / "src", directory / "build"
    source_dir.mkdir(parents=True)
    _write_project(source_dir, executables, exports)
    prefix_path = ";".join(str(path) for path in [arguments.developer_environment.resolve(), *arguments.prefix_path])
    configure = [str(arguments.cmake), "-S", str(source_dir), "-B", str(binary_dir), "-G", arguments.generator]
    if arguments.generator_platform:
        configure += ["-A", arguments.generator_platform]
    if arguments.generator_toolset:
        configure += ["-T", arguments.generator_toolset]
    if arguments.make_program:
        configure.append(f"-DCMAKE_MAKE_PROGRAM={arguments.make_program}")
    configure += [f"-D{define}" for define in arguments.define]
    configure += [f"-DCMAKE_BUILD_TYPE={arguments.config}", f"-DCMAKE_PREFIX_PATH={prefix_path}"]
    result = subprocess.run(configure, capture_output=True, text=True, check=False)
    if result.returncode:
        return f"configuring {directory.name} failed:\n{result.stdout}{result.stderr}", ""
    build = [str(arguments.cmake), "--build", str(binary_dir), "--config", arguments.config]
    build += ["--parallel", str(arguments.jobs)]
    keep_going = {"Ninja": ["-k", "0"], "Ninja Multi-Config": ["-k", "0"], "Unix Makefiles": ["-k"]}
    if arguments.generator in keep_going:
        build += ["--", *keep_going[arguments.generator]]
    result = subprocess.run(build, capture_output=True, text=True, check=False)
    output = result.stdout + result.stderr
    (directory / "build.log").write_text(output, encoding="utf-8")
    return None, output


def _built(directory: Path, name: str) -> bool:
    return (directory / "build" / "bin" / f"{name}{'.exe' if os.name == 'nt' else ''}").is_file()


def _compile(arguments: argparse.Namespace, programs: list[Program]) -> list[str]:
    """Build every program, then each without each configured target; return one message per failure."""
    developer_environment = arguments.developer_environment.resolve()
    exports = _exports(developer_environment)
    failures = [
        f"{program.page}: target {target} is not exported by {developer_environment}"
        for program in programs
        for target in program.targets
        if target not in exports and target.split("::")[0] not in EXTERNAL_PACKAGES
    ]
    if failures:
        return failures
    build_root = Path(os.path.abspath(arguments.build_root))
    refusal = _prepare_build_root(build_root)
    if refusal:
        return [refusal]
    executables = [Executable(program.name, program, program.targets) for program in programs]
    refusal, output = _build_project(arguments, build_root / "programs", executables, exports)
    if refusal:
        return [refusal]
    failures = []
    for program in programs:
        label = f"{program.language} {program.variant}".strip()
        if _built(build_root / "programs", program.name):
            print(f"PASS {program.page} ({label})")
            continue
        cited = _citations(output, program)
        failures.append("\n".join([f"FAIL {program.page} ({label})", *(f"  {c}" for c in cited)]))
    if failures:
        print(output)
        return failures
    variants = [
        Executable(
            f"{program.name}--without--{target.replace('::', '-')}",
            program,
            sorted(set(program.targets) - {target}),
            dropped=target,
        )
        for program in programs
        for target in program.extra_targets
    ]
    if not variants:
        return []
    refusal, output = _build_project(arguments, build_root / "targets", variants, exports)
    if refusal:
        return [refusal]
    return [
        f"{variant.program.page}: the {variant.program.language} program builds without its targets entry "
        f"{variant.dropped}; remove the entry"
        for variant in variants
        if _built(build_root / "targets", variant.name)
    ]


def _default_jobs() -> int:
    """Return the CTest build budget (``CMAKE_BUILD_PARALLEL_LEVEL``) when set to a positive number, else the CPUs."""
    value = os.environ.get("CMAKE_BUILD_PARALLEL_LEVEL", "")
    return int(value) if value.isdigit() and int(value) > 0 else os.cpu_count() or 1


def _main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check", help="validate pages and configuration without compiling")
    build = commands.add_parser("compile", help="validate, then compile and link every page's program")
    build.add_argument("--developer-environment", type=Path, required=True, help="installed library prefix")
    build.add_argument("--prefix-path", type=Path, action="append", default=[], help="external package prefix")
    build.add_argument(
        "--build-root", type=Path, required=True, help="new or empty directory, or one this command created"
    )
    build.add_argument("--cmake", type=Path, default=Path("cmake"))
    build.add_argument("--generator", default="Ninja")
    build.add_argument("--generator-platform", default="")
    build.add_argument("--generator-toolset", default="")
    build.add_argument("--make-program", default="")
    build.add_argument("--config", default="Release")
    build.add_argument(
        "--jobs", type=int, default=_default_jobs(), help="parallel build jobs; default CMAKE_BUILD_PARALLEL_LEVEL"
    )
    build.add_argument(
        "--define",
        action="append",
        default=[],
        metavar="NAME=VALUE",
        help="CMake cache entry for the examples project, such as the compilers and flags of the library build",
    )
    arguments = parser.parse_args(argv)
    if arguments.command == "compile":
        for define in arguments.define:
            if not _DEFINE.match(define):
                parser.error(f"--define needs NAME=VALUE: {define!r}")

    inventory = []
    programs, skipped, errors = plan(inventory=inventory)
    for entry in inventory:
        print(entry)
    for page, reason in skipped.items():
        print(f"SKIP {page}: {reason}")
    if errors:
        print("\n".join(["cpp_doc_examples.toml or a page is invalid:", *errors]), file=sys.stderr)
        return 1
    if arguments.command == "check":
        print(f"{len(programs)} programs from {len({p.page for p in programs})} pages")
        return 0
    failures = _compile(arguments, programs)
    if failures:
        print("\n\n".join(failures), file=sys.stderr)
        print(f"{len(failures)} documentation checks failed", file=sys.stderr)
        return 1
    print(f"{len(programs)} documentation programs compiled and linked")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(_main())
    except (OSError, ValueError, RuntimeError) as error:
        print(f"cpp_doc_examples: {error}", file=sys.stderr)
        raise SystemExit(1) from None
