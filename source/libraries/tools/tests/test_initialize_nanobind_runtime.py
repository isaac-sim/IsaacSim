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

"""Tests for nanobind package runtime initialization."""

from __future__ import annotations

import importlib.util
import runpy
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

RUNTIME_INITIALIZER_PATH = Path(__file__).parents[2] / "cmake" / "initialize_nanobind_runtime.py"
RUNTIME_INITIALIZER_SPEC = importlib.util.spec_from_file_location(
    "initialize_nanobind_runtime",
    RUNTIME_INITIALIZER_PATH,
)
if RUNTIME_INITIALIZER_SPEC is None or RUNTIME_INITIALIZER_SPEC.loader is None:
    raise RuntimeError(f"Unable to load {RUNTIME_INITIALIZER_PATH}")
RUNTIME_INITIALIZER = importlib.util.module_from_spec(RUNTIME_INITIALIZER_SPEC)
RUNTIME_INITIALIZER_SPEC.loader.exec_module(RUNTIME_INITIALIZER)


class NanobindRuntimeInitializationTests(unittest.TestCase):
    """Test binding-local DLL directory registration."""

    def test_load_linux_collector_from_its_own_import_root(self) -> None:
        """Resolve native dependencies when the collector wheel has a separate import root."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            collector_directory = Path(temporary_directory) / "ovperf_collector"
            spec = importlib.util.spec_from_file_location("ovperf_collector", collector_directory / "__init__.py")
            RUNTIME_INITIALIZER._COLLECTOR_RUNTIME_HANDLES.clear()
            with (
                mock.patch.object(RUNTIME_INITIALIZER.sys, "platform", "linux"),
                mock.patch.object(RUNTIME_INITIALIZER.importlib.util, "find_spec", return_value=spec),
                mock.patch.object(RUNTIME_INITIALIZER.ctypes, "CDLL") as load_library,
            ):
                RUNTIME_INITIALIZER._load_collector_runtime()

            load_library.assert_called_once_with(str(collector_directory / "libovperf_collector.so.0"))
            self.assertEqual(RUNTIME_INITIALIZER._COLLECTOR_RUNTIME_HANDLES, [load_library.return_value])

    def test_load_windows_collector_from_its_own_import_root(self) -> None:
        """Preload the wheel DLL, rather than only registering its search directory."""
        with tempfile.TemporaryDirectory() as directory:
            collector = Path(directory) / "ovperf_collector"
            collector.mkdir()
            spec = importlib.util.spec_from_file_location("ovperf_collector", collector / "__init__.py")
            RUNTIME_INITIALIZER._COLLECTOR_RUNTIME_HANDLES.clear()
            with (
                mock.patch.object(RUNTIME_INITIALIZER.sys, "platform", "win32"),
                mock.patch.object(RUNTIME_INITIALIZER.importlib.util, "find_spec", return_value=spec),
                mock.patch.object(RUNTIME_INITIALIZER.ctypes, "CDLL") as load_library,
            ):
                RUNTIME_INITIALIZER._load_collector_runtime()
            load_library.assert_called_once_with(str(collector / "ovperf_collector.dll"))
            self.assertEqual(RUNTIME_INITIALIZER._COLLECTOR_RUNTIME_HANDLES, [load_library.return_value])

    def test_absent_collector_does_not_load_a_library(self) -> None:
        """Keep native bindings importable without the optional collector."""
        for platform in ("linux", "win32", "darwin"):
            with (
                self.subTest(platform=platform),
                mock.patch.object(RUNTIME_INITIALIZER.sys, "platform", platform),
                mock.patch.object(RUNTIME_INITIALIZER.importlib.util, "find_spec", return_value=None),
                mock.patch.object(RUNTIME_INITIALIZER.ctypes, "CDLL") as load_library,
            ):
                RUNTIME_INITIALIZER._load_collector_runtime()
                load_library.assert_not_called()

    def test_unloadable_optional_collector_does_not_block_bindings(self) -> None:
        """Preserve base-library imports if an installed collector cannot be loaded."""
        spec = importlib.util.spec_from_file_location("ovperf_collector", "/fixture/ovperf_collector/__init__.py")
        for platform in ("linux", "win32"):
            with (
                self.subTest(platform=platform),
                mock.patch.object(RUNTIME_INITIALIZER.sys, "platform", platform),
                mock.patch.object(RUNTIME_INITIALIZER.importlib.util, "find_spec", return_value=spec),
                mock.patch.object(RUNTIME_INITIALIZER.ctypes, "CDLL", side_effect=OSError("Unavailable")),
            ):
                RUNTIME_INITIALIZER._COLLECTOR_RUNTIME_HANDLES.clear()
                RUNTIME_INITIALIZER._load_collector_runtime()
                self.assertEqual(RUNTIME_INITIALIZER._COLLECTOR_RUNTIME_HANDLES, [])

    def test_windows_package_initializer_preloads_without_importing_python_collector(self) -> None:
        """Run the installed initializer with the collector on a separate import root."""
        with tempfile.TemporaryDirectory() as directory:
            collector = Path(directory) / "separate-site" / "ovperf_collector"
            collector.mkdir(parents=True)
            spec = importlib.util.spec_from_file_location("ovperf_collector", collector / "__init__.py")
            handle = object()
            events = []

            def load(path: str) -> object:
                events.append(("load", path))
                return handle

            def register(path: Path) -> object:
                events.append(("directory", path))
                return object()

            with (
                mock.patch.object(sys, "platform", "win32"),
                mock.patch.dict(sys.modules, {"ovperf_collector": None}),
                mock.patch.object(importlib.util, "find_spec", return_value=spec),
                mock.patch.object(RUNTIME_INITIALIZER.os, "add_dll_directory", side_effect=register, create=True),
                mock.patch.object(RUNTIME_INITIALIZER.ctypes, "CDLL", side_effect=load),
            ):
                namespace = runpy.run_path(str(RUNTIME_INITIALIZER_PATH))

            self.assertEqual(namespace["_COLLECTOR_RUNTIME_HANDLES"], [handle])
            self.assertEqual(events[0], ("directory", collector.resolve()))
            self.assertEqual(events[-1], ("load", str(collector / "ovperf_collector.dll")))

    def test_register_windows_dll_directories_keeps_existing_directory_handles(self) -> None:
        """Register binding-local and sibling runtime directories."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            binding_directory = Path(temporary_directory) / "module" / "bindings"
            (binding_directory / "plugins" / "bin" / "deps").mkdir(parents=True)
            (binding_directory.parent / "plugins").mkdir()
            handles = [object(), object(), object(), object()]
            RUNTIME_INITIALIZER._DLL_DIRECTORY_HANDLES.clear()

            with (
                mock.patch.object(RUNTIME_INITIALIZER.sys, "platform", "win32"),
                mock.patch.object(RUNTIME_INITIALIZER.importlib.util, "find_spec", return_value=None),
                mock.patch.object(
                    RUNTIME_INITIALIZER.os,
                    "add_dll_directory",
                    side_effect=handles,
                    create=True,
                ) as add_dll_directory,
            ):
                RUNTIME_INITIALIZER._register_windows_dll_directories(binding_directory)

        self.assertEqual(
            [call.args[0] for call in add_dll_directory.call_args_list],
            [
                binding_directory.resolve(),
                (binding_directory / "plugins").resolve(),
                (binding_directory.parent / "plugins").resolve(),
                (binding_directory / "plugins" / "bin" / "deps").resolve(),
            ],
        )
        self.assertEqual(RUNTIME_INITIALIZER._DLL_DIRECTORY_HANDLES, handles)

    def test_register_windows_collector_runtime_without_importing_it(self) -> None:
        """Keep the collector wheel's DLL directory available to every native binding."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            collector_directory = Path(temporary_directory) / "ovperf_collector"
            collector_directory.mkdir()
            spec = importlib.util.spec_from_file_location("ovperf_collector", collector_directory / "__init__.py")
            handle = object()
            RUNTIME_INITIALIZER._DLL_DIRECTORY_HANDLES.clear()
            with (
                mock.patch.object(RUNTIME_INITIALIZER.sys, "platform", "win32"),
                mock.patch.object(RUNTIME_INITIALIZER.importlib.util, "find_spec", return_value=spec) as find_spec,
                mock.patch.object(
                    RUNTIME_INITIALIZER.os, "add_dll_directory", return_value=handle, create=True
                ) as add_dll_directory,
            ):
                RUNTIME_INITIALIZER._register_windows_dll_directories(Path(temporary_directory) / "absent-binding")

            find_spec.assert_called_once_with("ovperf_collector")
            add_dll_directory.assert_called_once_with(collector_directory.resolve())
            self.assertEqual(RUNTIME_INITIALIZER._DLL_DIRECTORY_HANDLES, [handle])

    def test_register_windows_dll_directories_skips_other_platforms(self) -> None:
        """Leave the DLL search path unchanged outside Windows."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            with (
                mock.patch.object(RUNTIME_INITIALIZER.sys, "platform", "linux"),
                mock.patch.object(RUNTIME_INITIALIZER.os, "add_dll_directory", create=True) as add_dll_directory,
            ):
                RUNTIME_INITIALIZER._register_windows_dll_directories(Path(temporary_directory))

        add_dll_directory.assert_not_called()


if __name__ == "__main__":
    unittest.main()
