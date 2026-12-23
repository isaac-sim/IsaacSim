# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test OpenUSD DLL search-path registration without a Windows host."""

from __future__ import annotations

import importlib.util
import os
import runpy
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

LIBRARIES_ROOT = Path(__file__).resolve().parents[2]
RUNTIME_PATH = LIBRARIES_ROOT / "isaacsim/usd/openusd/python/impl/__init__.py"
SYSTEM_PATH = LIBRARIES_ROOT / "isaacsim/common/system/python/impl/shared_library.py"


def _load_system_module() -> types.ModuleType:
    """Load the shared-library helpers the bootstrap imports from source, since no wheel is installed here."""
    spec = importlib.util.spec_from_file_location("isaacsim.common.system", SYSTEM_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class OpenUsdRuntimeTests(unittest.TestCase):
    """Exercise the Windows runtime bootstrap with real temporary directories."""

    def test_registers_search_path_entries_and_retains_handles(self) -> None:
        """Accept the DLL directory followed by PATH, including stale entries."""
        system = _load_system_module()
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            usd_directory = root / "usd_exchange.libs"
            other_directory = root / "other"
            usd_directory.mkdir()
            other_directory.mkdir()
            search_path = f"{usd_directory};;{root / 'missing'};{other_directory}"
            with (
                mock.patch.dict(
                    sys.modules,
                    {"pxr": types.SimpleNamespace(__path__=[str(root / "pxr")]), "isaacsim.common.system": system},
                ),
                mock.patch.object(sys, "platform", "win32"),
                mock.patch.dict(os.environ, {"PXR_USD_WINDOWS_DLL_PATH": search_path}),
                mock.patch.object(os, "add_dll_directory", create=True) as add_directory,
            ):
                handles = [object(), object()]
                add_directory.side_effect = handles
                runpy.run_path(str(RUNTIME_PATH))
            self.assertEqual(
                add_directory.call_args_list,
                [mock.call(usd_directory.resolve()), mock.call(other_directory.resolve())],
            )
            self.assertEqual(system._dll_directory_handles, handles)

    def test_uses_wheel_directory_without_search_path_override(self) -> None:
        """Find the wheel runtime when pxr does not set a DLL search path."""
        system = _load_system_module()
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            usd_directory = root / "usd_exchange.libs"
            usd_directory.mkdir()
            environment = dict(os.environ)
            environment.pop("PXR_USD_WINDOWS_DLL_PATH", None)
            with (
                mock.patch.dict(
                    sys.modules,
                    {"pxr": types.SimpleNamespace(__path__=[str(root / "pxr")]), "isaacsim.common.system": system},
                ),
                mock.patch.object(sys, "platform", "win32"),
                mock.patch.dict(os.environ, environment, clear=True),
                mock.patch.object(os, "add_dll_directory", create=True) as add_directory,
            ):
                runpy.run_path(str(RUNTIME_PATH))
            add_directory.assert_called_once_with(usd_directory.resolve())

    def test_skips_unavailable_search_path_entries(self) -> None:
        """An inaccessible or removed PATH directory must not prevent USD imports."""
        system = _load_system_module()
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            directories = [root / name for name in ("denied", "usd_exchange.libs", "removed", "other")]
            for directory in directories:
                directory.mkdir()
            with (
                mock.patch.dict(
                    sys.modules,
                    {"pxr": types.SimpleNamespace(__path__=[str(root / "pxr")]), "isaacsim.common.system": system},
                ),
                mock.patch.object(sys, "platform", "win32"),
                mock.patch.dict(os.environ, {"PXR_USD_WINDOWS_DLL_PATH": ";".join(map(str, directories))}),
                mock.patch.object(os, "add_dll_directory", create=True) as add_directory,
            ):
                handles = [object(), object()]
                add_directory.side_effect = [
                    PermissionError("Access denied"),
                    handles[0],
                    FileNotFoundError(),
                    handles[1],
                ]
                with self.assertWarnsRegex(RuntimeWarning, "Access denied"):
                    runpy.run_path(str(RUNTIME_PATH))
                self.assertEqual(
                    os.environ["PXR_USD_WINDOWS_DLL_PATH"],
                    ";".join(str(directories[index].resolve()) for index in (1, 3)),
                )
            self.assertEqual(
                add_directory.call_args_list, [mock.call(directory.resolve()) for directory in directories]
            )
            self.assertEqual(system._dll_directory_handles, handles)

    def test_rejects_search_path_without_accessible_directories(self) -> None:
        """Report a missing runtime search path when no directory can be registered."""
        system = _load_system_module()
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            with (
                mock.patch.dict(
                    sys.modules,
                    {"pxr": types.SimpleNamespace(__path__=[str(root / "pxr")]), "isaacsim.common.system": system},
                ),
                mock.patch.object(sys, "platform", "win32"),
                mock.patch.dict(os.environ, {"PXR_USD_WINDOWS_DLL_PATH": str(root)}),
                mock.patch.object(os, "add_dll_directory", side_effect=PermissionError("Access denied"), create=True),
            ):
                with self.assertRaisesRegex(RuntimeError, "Unable to find OpenUSD DLL directories"):
                    runpy.run_path(str(RUNTIME_PATH))
