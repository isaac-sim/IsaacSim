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

"""Keep the SysID package layering from regressing.

Inner packages may only depend inward. ``contracts``, ``ingest``, and ``calibration``
must also stay free of Kit and USD imports so they can be reused outside Isaac Sim.
"""

from __future__ import annotations

import ast
import json
import subprocess
import sys
from pathlib import Path, PurePosixPath

import isaacsim.robot_setup.sysid as sysid_package
import omni.kit.test

_PACKAGE = "isaacsim.robot_setup.sysid"
_TOP_LEVEL = "<top-level>"

# Sibling packages each package may import. ``host`` and top-level modules may import anything.
_ALLOWED_DEPENDENCIES = {
    "contracts": set(),
    "ingest": {"contracts"},
    "calibration": {"contracts", "ingest"},
    "usd": {"contracts", "calibration"},
    "runtimes": {"contracts", "calibration", "ingest", "usd", _TOP_LEVEL},
}
_HOST_FREE_PACKAGES = {"contracts", "ingest", "calibration"}
_HOST_LIBRARIES = {"carb", "omni", "pxr"}


def _package_root() -> Path:
    return Path(sysid_package.__file__).parent


def _imported_modules(source: str, relative: PurePosixPath) -> set[str]:
    """Return modules a source file imports, relative to the SysID package when internal.

    ``from X import name`` also records ``X.name``, because ``name`` may be a submodule.

    Args:
        source: Python source text.
        relative: Path of the file relative to the SysID package directory.

    Returns:
        Internal modules as ``sysid:<dotted path>`` and external modules by their top-level name.
    """
    package_parts = list(relative.parent.parts)
    modules: set[str] = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Import):
            names = [alias.name for alias in node.names]
            internal_base = None
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                parts = package_parts[: len(package_parts) - (node.level - 1)]
                internal_base = ".".join(parts + ([node.module] if node.module else []))
            elif node.module == _PACKAGE or (node.module or "").startswith(_PACKAGE + "."):
                internal_base = (node.module or "")[len(_PACKAGE) + 1 :]
            else:
                internal_base = None
            names = [node.module or ""] if internal_base is None else []
            if internal_base is not None:
                if internal_base:
                    modules.add("sysid:" + internal_base)
                for alias in node.names:
                    if alias.name != "*":
                        modules.add("sysid:" + ".".join(filter(None, (internal_base, alias.name))))
        else:
            continue
        for name in names:
            if name == _PACKAGE or name.startswith(_PACKAGE + "."):
                if name != _PACKAGE:
                    modules.add("sysid:" + name[len(_PACKAGE) + 1 :])
            elif name:
                modules.add(name.split(".")[0])
    return modules


def _target_package(module: str, root: Path) -> str:
    """Return the SysID package (or top level) that an internal dotted module belongs to.

    Args:
        module: Dotted path relative to the SysID package.
        root: SysID package directory.

    Returns:
        Package directory name, or the top-level marker for top-level modules.
    """
    first = module.split(".")[0]
    return first if (root / first).is_dir() else _TOP_LEVEL


def _file_violations(source: str, relative: PurePosixPath, root: Path) -> set[tuple[str, str]]:
    package = relative.parts[0]
    found: set[tuple[str, str]] = set()
    if package not in _ALLOWED_DEPENDENCIES:
        return found
    for module in _imported_modules(source, relative):
        if module.startswith("sysid:"):
            target = _target_package(module[len("sysid:") :], root)
            if target != package and target not in _ALLOWED_DEPENDENCIES[package]:
                found.add((relative.as_posix(), target))
        elif package in _HOST_FREE_PACKAGES and module in _HOST_LIBRARIES:
            found.add((relative.as_posix(), module))
    return found


def _violations() -> set[tuple[str, str]]:
    root = _package_root()
    found: set[tuple[str, str]] = set()
    for path in sorted(root.rglob("*.py")):
        relative = PurePosixPath(path.relative_to(root).as_posix())
        found |= _file_violations(path.read_text(encoding="utf-8"), relative, root)
    return found


class PackageBoundaryTests(omni.kit.test.AsyncTestCase):
    """Package imports follow the documented layering."""

    async def test_no_boundary_violations(self) -> None:
        """Inner packages import only inward and stay free of Kit and USD."""
        self.assertEqual(sorted(_violations()), [], "imports cross a package boundary; see Overview.md 'Architecture'")

    async def test_scanner_classifies_each_import_form(self) -> None:
        """The scanner resolves package-root, absolute, and submodule-name imports to their package."""
        root = _package_root()
        runtime_file = PurePosixPath("runtimes/example.py")
        calibration_file = PurePosixPath("calibration/example.py")
        cases = {
            (runtime_file, "from .. import host\n"): {("runtimes/example.py", "host")},
            (runtime_file, "from isaacsim.robot_setup.sysid import host\n"): {("runtimes/example.py", "host")},
            (runtime_file, "from ..host import session\n"): {("runtimes/example.py", "host")},
            (runtime_file, "from .. import errors\n"): set(),
            (runtime_file, "from . import kit_services\n"): set(),
            (calibration_file, "from .. import usd\n"): {("calibration/example.py", "usd")},
            (calibration_file, "import carb\n"): {("calibration/example.py", "carb")},
            (calibration_file, "from ..contracts import parameter_types\n"): set(),
        }
        for (relative, source), expected in cases.items():
            with self.subTest(file=str(relative), source=source.strip()):
                self.assertEqual(_file_violations(source, relative, root), expected)

    async def test_evaluator_imports_first_in_fresh_process(self) -> None:
        """Importing rollout evaluation must not require the optimizer package to load first."""
        executable = Path(sys.prefix) / ("python.exe" if sys.platform == "win32" else "bin/python3")
        # Kit's fast importer keeps extension roots outside sys.path. Pass their
        # filesystem roots, not loaded modules, to the fresh interpreter.
        roots = [
            str(Path(path).parent)
            for name, module in tuple(sys.modules.items())
            if "." not in name
            for path in getattr(module, "__path__", ())
        ]
        code = (
            "import sys; sys.dont_write_bytecode = True; sys.path[:] = "
            + json.dumps([str(Path(sysid_package.__file__).parents[3]), *roots, *sys.path])
            + "; "
            "import isaacsim.robot_setup.sysid.calibration.rollout_evaluator; "
            "assert 'isaacsim.robot_setup.sysid.calibration.optimizers' not in sys.modules"
        )
        result = subprocess.run([str(executable), "-I", "-c", code], capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    async def test_kit_logging_is_installed(self) -> None:
        """Host-independent code logs to Carbonite inside Kit, looked up at call time so tests can patch it."""
        from unittest.mock import patch

        from ..contracts import log

        with patch("carb.log_warn") as carb_warn, patch("carb.log_info") as carb_info:
            log.log_warn("warning text")
            log.log_info("info text")
        carb_warn.assert_called_once_with("warning text")
        carb_info.assert_called_once_with("info text")

    async def test_importing_the_package_installs_kit_yielding(self) -> None:
        """Optimizer loops yield to Kit by default, and clearing an override restores that."""
        from ..contracts import scheduling
        from ..runtimes import kit_services as runtime

        self.assertIs(scheduling._default_yield, runtime._update_kit_app)
        calls = []

        async def _override() -> None:
            calls.append(True)

        scheduling.set_yield_hook(_override)
        try:
            await scheduling.yield_control()
        finally:
            scheduling.set_yield_hook(None)
        self.assertEqual(calls, [True])
        self.assertIsNone(scheduling._yield_hook)

    async def test_kit_hooks_are_skipped_outside_kit(self) -> None:
        """Without Carbonite the asyncio and logging defaults stay installed."""
        from unittest.mock import patch

        from ..contracts import log, scheduling
        from ..runtimes import kit_services

        saved = (scheduling._default_yield, log._log_info, log._log_warn)
        sentinel_yield, sentinel_info, sentinel_warn = object(), object(), object()
        try:
            scheduling._default_yield, log._log_info, log._log_warn = sentinel_yield, sentinel_info, sentinel_warn
            with patch.object(kit_services.importlib.util, "find_spec", return_value=None):
                self.assertFalse(kit_services.install_kit_hooks())
            self.assertIs(scheduling._default_yield, sentinel_yield)
            self.assertIs(log._log_info, sentinel_info)
            self.assertIs(log._log_warn, sentinel_warn)
            self.assertTrue(kit_services.install_kit_hooks())
            self.assertIs(scheduling._default_yield, kit_services._update_kit_app)
        finally:
            scheduling._default_yield, log._log_info, log._log_warn = saved

    async def test_calibration_and_usd_split(self) -> None:
        """Calibration no longer reads or writes the stage; the USD adapters do."""
        root = _package_root()
        for name in ("parameter_space.py", "analytical_presolve.py", "analysis.py"):
            with self.subTest(module=name):
                path = root / "calibration" / name
                modules = _imported_modules(path.read_text(encoding="utf-8"), PurePosixPath("calibration", name))
                self.assertFalse({m for m in modules if m.startswith(("sysid:usd", "sysid:host"))})
                self.assertFalse(modules & _HOST_LIBRARIES)
