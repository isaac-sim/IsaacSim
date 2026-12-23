# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep every library profiling annotation importable without the optional collector."""

from __future__ import annotations

import ast
import importlib.util
import inspect
import re
import sys
import unittest
from pathlib import Path
from types import ModuleType
from unittest import mock

LIBRARIES = Path(__file__).resolve().parents[2] / "isaacsim"
PROFILING_PATH = LIBRARIES / "common" / "profiling" / "python" / "__init__.py"
PACKAGE = "isaacsim.common.profiling"
IMPORT = f"from {PACKAGE} import ovpc"


COLLECTOR = "ovperf_collector"
# Only the profiling module, which wraps the collector for Python and loads it at runtime for native code, and the
# benchmarking package may use the collector directly; tests may too.
COLLECTOR_OWNERS = (LIBRARIES / "common" / "profiling", LIBRARIES / "performance")
# Collector headers, the SDK region macros, C API calls and C++ types. The wrapper header already includes the SDK, so
# the macros and calls must be caught without an include. OVPC_INSTRUMENT_* and OVPC_ENABLE_INSTRUMENTATION are allowed.
NATIVE_COLLECTOR_USE = re.compile(
    rf'#\s*include\s*[<"]{COLLECTOR}[/\\]'
    r"|\bOVPC_(?:CATEGORY|REGION|REGION_BEGIN|REGION_END|FUNCTION|FUNCTION_BEGIN)\s*\("
    r"|\bovpc_\w+\s*\(|\bovpc\s*::|\bnamespace\s+ovpc\b"
)
# CMake-configured templates such as ``Foo.cpp.in`` are checked by their inner suffix.
NATIVE_SUFFIXES = {
    ".c",
    ".cc",
    ".cpp",
    ".cu",
    ".cuh",
    ".h",
    ".hpp",
    ".inl",
    ".mm",
    ".tpp",
    ".ipp",
    ".cxx",
    ".hh",
    ".hxx",
}
# Calls whose string argument names a module to import.
IMPORT_CALLS = {"import_module", "__import__", "find_spec"}


def _names_collector(module: str) -> bool:
    """Return whether an absolute module path is the collector or one of its submodules."""
    return module == COLLECTOR or module.startswith(f"{COLLECTOR}.")


def _direct_collector_uses(tree: ast.Module) -> list[ast.stmt | ast.expr]:
    """Return every import of ``ovperf_collector``, including through ``import_module``, ``__import__`` or ``find_spec``."""
    uses: list[ast.stmt | ast.expr] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            if any(_names_collector(alias.name) for alias in node.names):
                uses.append(node)
        elif isinstance(node, ast.ImportFrom):
            if node.level == 0 and _names_collector(node.module or ""):
                uses.append(node)
        elif isinstance(node, ast.Call):
            function = node.func
            name = function.attr if isinstance(function, ast.Attribute) else getattr(function, "id", None)
            arguments = node.args[:1] or [keyword.value for keyword in node.keywords if keyword.arg == "name"]
            argument = arguments[0] if arguments else None
            if (
                name in IMPORT_CALLS
                and isinstance(argument, ast.Constant)
                and isinstance(argument.value, str)
                and _names_collector(argument.value)
            ):
                uses.append(node)
    return uses


def _may_use_collector(path: Path) -> bool:
    """Return whether ``path`` is allowed to use the collector directly."""
    return any(owner in path.parents for owner in COLLECTOR_OWNERS) or bool(
        {"test", "tests"} & set(path.relative_to(LIBRARIES).parts)
    )


def _load_disabled_profiling() -> ModuleType:
    """Load the profiling package as it behaves when ``ovperf_collector`` is not installed."""
    spec = importlib.util.spec_from_file_location("isaacsim_test_disabled_profiling", PROFILING_PATH)
    assert spec is not None and spec.loader is not None
    profiling = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, {"ovperf_collector": None}):
        spec.loader.exec_module(profiling)
    return profiling


def _names_package(module: str) -> bool:
    """Return whether an absolute module path is the profiling package or one of its submodules."""
    return module == PACKAGE or module.startswith(f"{PACKAGE}.")


def _profiling_references(tree: ast.Module, in_common: bool) -> list[ast.stmt | ast.expr]:
    """Return every import, attribute chain or module-name string that reaches ``isaacsim.common.profiling``."""
    references: list[ast.stmt | ast.expr] = []
    # Names imports bind to ``isaacsim`` and ``isaacsim.common``, such as ``i`` in ``import isaacsim as i`` or ``c``
    # in ``import isaacsim.common as c``. Bindings are file-wide, so a same-named local in another scope is also
    # flagged; that errs toward rejecting code, never toward missing a reference.
    root_names = {"isaacsim"}
    parent_names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            root_names.update(alias.asname for alias in node.names if alias.name == "isaacsim" and alias.asname)
            parent_names.update(
                alias.asname for alias in node.names if alias.name == "isaacsim.common" and alias.asname
            )
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module == "isaacsim":
            parent_names.update(alias.asname or alias.name for alias in node.names if alias.name == "common")
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            if any(_names_package(alias.name) for alias in node.names):
                references.append(node)
        elif isinstance(node, ast.ImportFrom):
            module = node.module or ""
            names = {alias.name for alias in node.names}
            if node.level == 0:
                from_parent = module == "isaacsim.common" and bool(names & {"profiling", "*"})
                if _names_package(module) or from_parent:
                    references.append(node)
            elif in_common and ("profiling" in module.split(".") or "profiling" in names):
                references.append(node)
        elif isinstance(node, ast.Attribute) and node.attr == "profiling":
            # ``isaacsim.common.profiling`` or ``common.profiling`` after importing a parent package.
            if isinstance(node.value, ast.Name) and node.value.id in parent_names:
                references.append(node)
            elif (
                isinstance(node.value, ast.Attribute)
                and node.value.attr == "common"
                and isinstance(node.value.value, ast.Name)
                and node.value.value.id in root_names
            ):
                references.append(node)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) and _names_package(node.value):
            # ``importlib.import_module("isaacsim.common.profiling")``.
            references.append(node)
    return references


def _is_canonical_import(node: ast.stmt | ast.expr) -> bool:
    """Return whether ``node`` is exactly ``from isaacsim.common.profiling import ovpc``."""
    return (
        isinstance(node, ast.ImportFrom)
        and node.level == 0
        and node.module == PACKAGE
        and [(alias.name, alias.asname) for alias in node.names] == [("ovpc", None)]
    )


def _ovpc_attribute_chain(node: ast.Attribute) -> list[str] | None:
    """Return ``["profile"]`` for ``ovpc.profile`` and ``["InstrumentationMode", "NVTX"]`` for nested access."""
    chain = [node.attr]
    value = node.value
    while isinstance(value, ast.Attribute):
        chain.insert(0, value.attr)
        value = value.value
    return chain if isinstance(value, ast.Name) and value.id == "ovpc" else None


class OptionalProfilingTests(unittest.TestCase):
    """Check library call sites against the collector-free ``ovpc`` surface."""

    def test_library_annotations_use_only_the_collector_free_surface(self) -> None:
        """Every ``ovpc`` use must resolve and bind on the stand-in a default wheel install gets."""
        ovpc = _load_disabled_profiling().ovpc
        self.assertNotIsInstance(ovpc, type(sys))
        signature = inspect.signature(ovpc.profile)
        sources = []
        for path in sorted(LIBRARIES.rglob("*.py")):
            text = path.read_text(encoding="utf-8")
            # The profiling package and its own tests import it differently on purpose.
            if PROFILING_PATH.parents[1] in path.parents or "profiling" not in text:
                continue
            tree = ast.parse(text, filename=str(path))
            references = _profiling_references(tree, LIBRARIES / "common" in path.parents)
            for reference in references:
                with self.subTest(location=f"{path.relative_to(LIBRARIES)}:{reference.lineno}", check="import"):
                    # Other spellings would hide call sites from the checks below.
                    self.assertTrue(_is_canonical_import(reference), f"use exactly {IMPORT!r}")
            if references:
                sources.append((path, tree))
        self.assertTrue(sources, f"No library imports {IMPORT!r}")

        for path, tree in sources:
            calls = {id(node.func) for node in ast.walk(tree) if isinstance(node, ast.Call)}
            outermost = {
                id(child)
                for node in ast.walk(tree)
                if isinstance(node, ast.Attribute)
                for child in ast.iter_child_nodes(node)
                if isinstance(child, ast.Attribute)
            }
            for node in ast.walk(tree):
                if not isinstance(node, ast.Attribute) or id(node) in outermost:
                    continue
                chain = _ovpc_attribute_chain(node)
                if chain is None:
                    continue
                location = f"{path.relative_to(LIBRARIES)}:{node.lineno}"
                with self.subTest(location=location, attribute=".".join(chain)):
                    # The stand-in only supports the called form, ``@ovpc.profile(name=..., ...)``.
                    if chain == ["profile"]:
                        self.assertTrue(id(node) in calls, f"{location}: ovpc.profile must be called with arguments")
                    target = ovpc
                    for attribute in chain:
                        self.assertTrue(hasattr(target, attribute), f"{location}: ovpc.{'.'.join(chain)}")
                        target = getattr(target, attribute)

            for node in ast.walk(tree):
                if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
                    continue
                if _ovpc_attribute_chain(node.func) != ["profile"]:
                    continue
                location = f"{path.relative_to(LIBRARIES)}:{node.lineno}"
                with self.subTest(location=location, call="ovpc.profile"):
                    keywords = {keyword.arg: keyword.value for keyword in node.keywords if keyword.arg is not None}
                    self.assertFalse(
                        any(isinstance(argument, ast.Starred) for argument in node.args)
                        or len(keywords) != len(node.keywords),
                        f"{location}: unpacked arguments cannot be checked",
                    )
                    try:
                        signature.bind(*node.args, **keywords)
                    except TypeError as error:
                        self.fail(f"{location}: {error}")

    def test_libraries_do_not_use_the_collector_directly(self) -> None:
        """Library code reaches the collector only through the wrapper, so a default install loads without it."""
        checked = 0
        for path in sorted(LIBRARIES.rglob("*")):
            # Skip build outputs and caches left in the source tree.
            if any(
                part.startswith(".") or part in {"__pycache__", "dist"} for part in path.relative_to(LIBRARIES).parts
            ):
                continue
            if not path.is_file() or _may_use_collector(path):
                continue
            suffix = Path(path.stem).suffix if path.suffix == ".in" else path.suffix
            if path.suffix == ".py":
                text = path.read_text(encoding="utf-8")
                if COLLECTOR not in text:
                    continue
                lines = [use.lineno for use in _direct_collector_uses(ast.parse(text, filename=str(path)))]
                hint = IMPORT
            elif suffix in NATIVE_SUFFIXES:
                text = path.read_text(encoding="utf-8", errors="replace")
                lines = [text.count("\n", 0, match.start()) + 1 for match in NATIVE_COLLECTOR_USE.finditer(text)]
                hint = "isaacsim/common/profiling/Profiling.hpp and ISAACSIM_PROFILE_* macros"
            else:
                continue
            checked += 1
            for line in lines:
                with self.subTest(location=f"{path.relative_to(LIBRARIES)}:{line}"):
                    self.fail(f"use {hint} instead of {COLLECTOR} directly")
        self.assertTrue(checked, "No library source was scanned")

    def test_direct_collector_detection_covers_every_spelling(self) -> None:
        """Direct collector imports and native uses are flagged; the wrapper and unrelated names are not."""
        python_cases = [
            ("import ovperf_collector as ovpc", 1),
            ("import ovperf_collector.regions", 1),
            ("from ovperf_collector import profile", 1),
            ("importlib.import_module('ovperf_collector')", 1),
            ("__import__('ovperf_collector')", 1),
            ("importlib.import_module(name='ovperf_collector')", 1),
            ("importlib.util.find_spec('ovperf_collector')", 1),
            ("library = 'ovperf_collector.dll'", 0),
            (IMPORT, 0),
            ("import ovperf_collector_extras", 0),
            ("from .ovperf_collector import profile", 0),
        ]
        for source, count in python_cases:
            with self.subTest(source=source):
                self.assertEqual(len(_direct_collector_uses(ast.parse(source))), count)
        native_cases = [
            ("#include <ovperf_collector/regions.hpp>", 1),
            ('#  include "ovperf_collector/ovperf_regions.h"', 1),
            ('OVPC_CATEGORY(s_kCategory, "x");', 1),
            ('OVPC_REGION (s_kCategory, OVPC_INSTRUMENT_NVTX, "x");', 1),
            ('OVPC_REGION_BEGIN(region, category, OVPC_INSTRUMENT_NVTX, "x");', 1),
            ("OVPC_REGION_END(region);", 1),
            ("ovpc_payload_f64(1.0);", 1),
            ("#include <ovperf_collector\\regions.hpp>", 1),
            ("#if OVPC_VERSION_MAJOR > 0", 0),
            ("OVPC_FUNCTION(category, OVPC_INSTRUMENT_NVTX);", 1),
            ("OVPC_FUNCTION_BEGIN(region, category, OVPC_INSTRUMENT_NVTX);", 1),
            ('ovpc_region_begin_into(&region, category, "x", modes, 0, 0);', 1),
            ('const ::ovpc::Category category("x");', 1),
            ('ovpc :: Region region("x");', 1),
            ("using namespace ovpc;", 1),
            ("#if OVPC_ENABLE_INSTRUMENTATION", 0),
            ("const uint32_t modes = OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD;", 0),
            ("#include <isaacsim/common/profiling/Profiling.hpp>", 0),
            ('ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "x");', 0),
            ('const char* name = "libovperf_collector.so.0";', 0),
        ]
        for source, count in native_cases:
            with self.subTest(source=source):
                self.assertEqual(len(NATIVE_COLLECTOR_USE.findall(source)), count)
        self.assertTrue(_may_use_collector(LIBRARIES / "common" / "profiling" / "python" / "__init__.py"))
        self.assertTrue(_may_use_collector(LIBRARIES / "simulation" / "tests" / "python" / "test_x.py"))
        self.assertFalse(_may_use_collector(LIBRARIES / "simulation" / "python" / "impl" / "frame_clock.py"))
        self.assertTrue(_may_use_collector(LIBRARIES / "common" / "profiling" / "src" / "Profiling.cpp"))
        self.assertFalse(_may_use_collector(LIBRARIES / "common" / "system" / "src" / "SharedLibrary.cpp"))

    def test_reference_detection_covers_every_spelling(self) -> None:
        """Non-canonical spellings are flagged and unrelated ``profiling`` names are not."""
        cases = [
            # (source, inside isaacsim/common, expected reference count, canonical)
            (IMPORT, False, 1, True),
            ("from isaacsim.common.profiling import ovpc as profiler", False, 1, False),
            ("from isaacsim.common.profiling import ovpc, other", False, 1, False),
            ("from isaacsim.common import profiling", False, 1, False),
            ("from isaacsim.common import *", False, 1, False),
            ("import isaacsim.common.profiling", False, 1, False),
            ("import isaacsim.common\nisaacsim.common.profiling.ovpc", False, 1, False),
            ("from isaacsim import common\ncommon.profiling.ovpc", False, 1, False),
            ("import isaacsim.common as parent\nparent.profiling.ovpc", False, 1, False),
            ("from isaacsim import common as parent\nparent.profiling.ovpc", False, 1, False),
            ("importlib.import_module('isaacsim.common.profiling')", False, 1, False),
            ("from . import profiling", True, 1, False),
            ("from ..profiling import ovpc", True, 1, False),
            ("from . import profiling", False, 0, None),
            ("from torch.profiling import record", False, 0, None),
            ("from mypkg.myprofiling import record", False, 0, None),
            ("import isaacsim.common.profiling_utils", False, 0, None),
            ("from isaacsim.common import profiling_utils", False, 0, None),
            ("from .profiling_utils import record", True, 0, None),
            ("import isaacsim as root\nroot.common.profiling.ovpc", False, 1, False),
            ("common = load()\ncommon.profiling.enabled", False, 0, None),
            ("self.common.profiling.enabled", False, 0, None),
        ]
        for source, in_common, count, canonical in cases:
            with self.subTest(source=source, in_common=in_common):
                references = _profiling_references(ast.parse(source), in_common)
                self.assertEqual(len(references), count)
                if canonical is not None:
                    self.assertTrue(all(_is_canonical_import(reference) == canonical for reference in references))


if __name__ == "__main__":
    unittest.main()
